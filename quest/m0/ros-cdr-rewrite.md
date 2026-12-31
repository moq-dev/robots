# [M] Rewrite ros_cdr float formatting, strict JSON reader, and XCDR2 decoding

## Goal

Rewrite the buggy float decimal formatter, ad-hoc JSON parser, and restricted XCDR2 path in `rattle/ros_cdr` (plus its Rust binding in `rs/moq-ros-rattle`) so CDR1 and XCDR2 frames transcode compactly, strictly, and within tight incremental memory/CPU bounds across Rust (`mir2rs`) and browser WASM (`snek js`).

Non-goals: mutable/parameter-list XCDR2 (requires DDS-XTypes member IDs in `ros_schema`), `ros_schema` parser/IDL/descriptor-decode changes (owned by `/quest/m0/ros-schema-parser-hardening.md`), or `ros_bridge` changes (owned by `/quest/m0/ros-bridge-safety-hardening.md`).

## Plan

Decided 2026-12-31 with the maintainer (`/quest-plan`):

- **Implement full XCDR2 (4-byte max align + collection and struct DHEADERs) in this quest.** ✅ While stock ROS 2 `rosidl` defaults to XCDR1 (`0x0001`, as in `tests/fixtures/ros_cdr/jazzy/official/captures.jsonl`), XCDR2-configured FastDDS/CycloneDDS/IDL peers emit `0x0006`–`0x0009` for multi-field and nested types; removing the current 1-field-scalar-only gate now prevents runtime decode failures against XCDR2 peers (rejected: deferring XCDR2 and staying CDR1-only).
- **Prune duplicate/misnamed `ros_cdr` exports and return `Result<..., CdrError>` from `moq-ros-rattle::CompiledSchema` now.** ✅ Cleans up the ABI before `m1/remote-cli` and `m2/js-ros-sdk` bind to it, replacing empty `String`/`Vec` error sentinels and dead `CdrError` with explicit typed errors (rejected: preserving sentinel empty returns and all 23 legacy exports).
- **Run in parallel with `m1` via `## Related` rather than blocking PR #8.** ✅ Keeps `m1/dds-rtps-bridge` unblocked while `m0` hardens the codec ahead of `m1/remote-cli` and `m2/js-ros-sdk` (rejected: adding `## Required` gates onto `m1`/`m2` now).

Implementation guidance:

1. **O(1) shortest-round-trip IEEE-754 float formatter (`rattle/ros_cdr/src/cdr.rt`):**
   - Replace `append_binary_decimal`, `decimal_mul`, and `MAX_FLOAT_WORK` (whose trailing-zero loop checks `digits[length - 1]` instead of `digits[0]`, bloating `1.25f64` to 54 chars and exhausting `MAX_FLOAT_WORK` on ~240 subnormals) with a proven, non-allocating O(1) shortest-round-trip decimal formatter (Ryū / Dragonbox) emitting <= 24 bytes per `f64` (`1.25`, `0.1`, `5e-324`; `null` for NaN/±Inf).
   - Prove output buffer bounds, loop termination, and panic-freedom in Rattle MIR.
2. **Order-independent strict RFC 8259 JSON reader (`rattle/ros_cdr/src/cdr.rt`):**
   - Replace `json_field`, `json_value_end`, and the two-pass array span `Vec<(usize, usize)>` in `encode_value`/`encode_message` with a bounded strict RFC 8259 JSON reader:
     - For JSON objects (`encode_message`), perform a single pass over the object's members, unescaping keys before matching schema fields, recording one `(start, end)` value span per field into a table bounded by `message.fields.len() <= MAX_FIELDS`, rejecting unknown/extra fields (`CdrError::UnknownField`, matching `ros_schema`'s `"additionalProperties": false`), duplicate keys, missing fields, trailing tokens/garbage, mismatched nested `{}`/`[]`, non-JSON numbers (`007`, `+1.0`, `.5`, `1.`), quoted strings for 8/16/32-bit integers, and embedded or non-canonical `=` padding in `parse_base64`, and then encode fields in canonical schema order so out-of-order JSON objects (e.g. `{"angular":...,"linear":...}`) encode identically.
     - For JSON arrays/sequences (`encode_value`), stream elements directly into CDR in a single pass (zero element-span `Vec` allocation; counting elements for sequences via a length placeholder patched in place or streaming fixed arrays directly) while checking `MAX_SEQUENCE`, `MAX_PAYLOAD_BYTES`, and `MAX_JSON_BYTES` incrementally (eliminating the ~134 MiB span `Vec` allocation and late cap checks in `encode_value` and `append_base64`).
3. **Wire CDR1 + XCDR2 correctness (`rattle/ros_cdr/src/cdr.rt`):**
   - Enforce `ty.string_capacity` (`string<=N`) and reject interior NUL bytes (`0x00`) on both decode and encode.
   - Accept both 5-byte (`0001000000`, CycloneDDS / exact 1-byte `structure_needs_at_least_one_member`) and 8-byte (`0001000000000000`, FastDDS 4-byte padded) root `std_msgs/msg/Empty` frames; honor `encapsulation_options` trailing padding bits cleanly and reject arbitrary trailing garbage beyond valid alignment padding.
   - Support multi-field, array, sequence, and nested structs in both plain XCDR2 (`0x0006`/`0x0007`, 4-byte max alignment, `@final` structs without struct DHEADER, and 4-byte collection DHEADERs before non-primitive arrays and sequences per DDS-XTypes 1.3) and delimited XCDR2 (`0x0008`/`0x0009`, 4-byte max alignment, 4-byte struct DHEADERs on root and nested `@appendable` structs, plus 4-byte collection DHEADERs before non-primitive arrays and sequences), removing the 1-field-scalar-only gate and failing closed on mutable/parameter-list frames or mixed per-struct extensibility not representable by the frame header.
   - Support `wchar` (16-bit CDR scalar) and fail closed with `CdrError::UnsupportedEncoding` on `wstring` and mutable/parameter-list frames.
   - Sort parsed references by canonical `type_name` inside `compile_schema_text` (matching `ros_schema::rihs01::hash_with_owned_references`) so callers may pass references in dependency order (such as `Header` before `Time`), then validate uniqueness, resolution, and acyclicity once at compile time via `pub ros_schema::rihs01::no_cycle_relation` (so this quest remains independently landable ahead of `ros-schema-parser-hardening`, and per-frame `descriptor::decode` stays O(bytes)).
4. **Export & Rust ABI cleanup (`rattle/ros_cdr/snek.toml`, `rattle/ros_cdr/src/main.rt`, `rs/moq-ros-rattle/src/lib.rs`):**
   - Prune duplicate and misnamed exports (such as `cdr_to_json_bytes_base64_with_references_text` taking hex and duplicate `json_to_cdr_bytes_base64_with_references_text`), and delete dead code (`width`, `align_read`, `json_key_matches`, and empty `json.rt`).
   - Surface `CdrError` across the codec boundary and change `moq-ros-rattle::CompiledSchema` methods (`new`, `decode`, `decode_base64`, `decode_metadata`, `encode`, `encode_base64`) to return `Result<..., CdrError>` instead of empty `String`/`Vec` sentinels.
5. **Proofs, allowances, tests, and CI paths:**
   - Tighten `rattle/ros_cdr/specs/Allows.antt` so pure non-allocating helpers (`header`, `aligned`, `take`, `read_u16/32/64`, `base64_char`, `base64_value`, JSON lexers, float formatter) stay under `no_more`, and update the stale proof-cache sentence in `rattle/ros_cdr/README.md`.
   - Strengthen `tests/ros_cdr.rs` and `tests/ros_cdr.mjs`: assert exact decoded JSON values (no `.contains(...)` or `!json.is_empty()` only) against every record in `tests/fixtures/ros_cdr/jazzy/official/captures.jsonl`, verify CDR → JSON → CDR round-trips, add real FastDDS/CycloneDDS XCDR2 (`0x0007` plain with non-primitive collection DHEADERs and `0x0009` delimited nested structs/collections) capture fixtures, out-of-order JSON object key tests (`{"angular":...,"linear":...}`), dependency-ordered `CompiledSchema::new` tests (`Header` before `Time`), subnormal float arrays, `string<=N` & interior-NUL rejection, 5-byte `Empty`, unknown/duplicate/trailing-garbage JSON rejection, embedded base64 padding rejection, OOM-injection sweeps, and Rust/WASM parity.
   - Update `[tests.ros_cdr]` in `quest.toml` to include `rattle/ros_schema/**`, `tests/fixtures/ros_cdr/**`, and `tests/fixtures/ros_schema/**` in `paths`.
   - Regenerate `rattle/ros_cdr/mir/` on Linux with `snek prove --write --affected ros_cdr` and publish with `snek upload`.

## Hosts

- linux - Rattle MIR proof regeneration (`snek prove --write --affected ros_cdr`) requires Linux x86-64 or ARM64

## Related

- [Harden ros_schema parser, IDL subset, JSON Schema, and descriptor decode](/quest/m0/ros-schema-parser-hardening.md) - strengthens the upstream `ros_schema` descriptor and AST invariants consumed by `ros_cdr`
- [Zero-ROS remote CLI (topic list, echo, pub, hz)](/quest/m1/remote-cli.md) - consumes `moq-ros-rattle::CompiledSchema` for live `topic echo` and `topic pub`
- [TypeScript and WASM SDK (@moq/ros)](/quest/m2/js-ros-sdk.md) - consumes the pruned `ros_cdr` WASM exports in browsers and Node/Bun

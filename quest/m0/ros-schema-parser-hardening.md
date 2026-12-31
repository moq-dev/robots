# [S] Harden ros_schema parser, IDL subset, JSON Schema, and descriptor decode

## Goal

Fix `.msg`/`.idl` parser edge cases, invalid JSON emission on leading-zero/zero bounds, JSON Schema bugs, unvalidated binary descriptor decoding, and overly permissive allocation allowances in `rattle/ros_schema` so malformed schemas or tampered descriptors always fail closed across Rust (`mir2rs`) and browser WASM (`snek js`).

Non-goals: changing `ros_cdr`'s codec or exports (owned by `/quest/m0/ros-cdr-rewrite.md`), or adding DDS-XTypes member IDs for mutable XCDR2.

## Plan

Decided 2026-12-31 with the maintainer (`/quest-plan`):

- **Scope as an independent parallel `m0` quest linked via `## Related`.** ✅ Hardens `ros_schema` without serializing behind `ros-cdr-rewrite` or gating `m1` (rejected: deferring schema hardening or adding `## Required` gates onto `m1`).

Implementation guidance:

1. **`.msg` parser & numeric bound hardening (`rattle/ros_schema/src/ast.rt`):**
   - Reject zero bounds (`[0]`, `[<=0]`, `string<=0`, `wstring<=0`) and leading-zero bounds (`005`) in `parse_type` (and/or format canonical parsed `usize` digits) so `rihs01::append_type` and `json_schema` can never emit invalid JSON such as `"capacity": 005` or `"minItems":05`.
   - Reject duplicate field names in `parse_msg` and enforce `MAX_TEXT_BYTES` on `field.name` and `field.default_value` during parsing so any parsed `Message` satisfies `descriptor::encode` bounds.
2. **IDL subset fixes (`rattle/ros_schema/src/ast.rt`):**
   - Add `char`, `wchar`, and `wstring` to the `sequence<...>` primitive match arm so `sequence<char>` / `sequence<wchar>` / `sequence<wstring>` no longer resolve silently as nested `<pkg>/msg/<primitive>` types.
   - Support bounded strings inside sequences (`sequence<string<N>>`, `sequence<string<N>, M>`).
   - Map IDL `char` to REP-2011 `FIELD_TYPE_CHAR` (`13`) distinct from `.msg` `char` (`FIELD_TYPE_UINT8 = 3`).
   - Support empty IDL structs (`struct Empty {};`), fix multi-annotation stripping (handling `@verbatim(...)` followed by `@key` and `)` inside quoted annotation text), validate the first segment of `normalize_idl_name` with `valid_identifier`, and handle leading `::` scope prefixes cleanly.
3. **JSON Schema & incremental output caps (`rattle/ros_schema/src/json_schema.rt`, `rihs01.rt`):**
   - Map `wchar` in `json_type` (currently falls through to `"object"`), emit `"maxLength"` for `string<=N` / `wstring<=N`, and require resolved, unique, acyclic references in `json_schema_with_references` (preventing duplicate `$defs` keys) with an incremental `MAX_HASH_BYTES` output cap.
   - Enforce `MAX_HASH_BYTES` incrementally while building `canonical_json` / `canonical_json_with_references` instead of only checking after full allocation in `hash*`.
4. **Descriptor validation & allowances (`rattle/ros_schema/src/descriptor.rt`, `rihs01.rt`, `specs/Allows.antt`):**
   - Split descriptor validation between compile-time and per-frame paths so `ros_cdr`'s frame hot path stays O(bytes):
     - Keep `descriptor::decode` O(bytes): check structural/local field invariants per field (normalized `type_name`, valid field names, consistent `type_id`/`name`/`shape`/`capacity`/`string_capacity`/`nested_type_name`, bounded counts) without running the O(N³) topological-rank graph pass on every frame.
     - Export `ros_schema::descriptor::validate` (and keep `rihs01::references_are_resolved` for strictly sorted RIHS01 inputs) and run full compile-time reference-graph validation (uniqueness, nested-type resolution, acyclicity via `no_cycle_relation`, and duplicate-field rejection) once in `descriptor::encode` and `descriptor::validate` **without requiring caller-sorted reference order** (accepting dependency-ordered inputs such as `std_msgs/msg/Header` before `builtin_interfaces/msg/Time` so existing `ros_cdr::compile_schema_text` callers work even if this quest lands before `ros-cdr-rewrite`).
   - Remove pure non-allocating helpers (`descriptor::take`, `descriptor::read_u16/32/64`, `descriptor::shape_tag`, `ast::idl_scalar_type`, `rihs01::node_name`, `rihs01::node_has_edge`, `rihs01::check_topo_ranks`, `json_schema::has_reference_name`) from `fallible_allocations` in `rattle/ros_schema/specs/Allows.antt`.
5. **Verification:**
   - Add Rust and WASM parity tests in `tests/ros_schema.rs` and `tests/ros_schema.mjs` covering zero/leading-zero bounds, duplicate field rejection, oversized field/default text rejection, IDL `sequence<char/wchar/wstring>`, `sequence<string<N>>`, IDL `char` (`type_id = 13`) vs `.msg` `char` (`type_id = 3`), empty IDL struct, multi-annotation IDL, `wchar` & `maxLength` in JSON Schema, duplicate/cyclic `$defs` rejection, dependency-ordered (`std_msgs/msg/Header` before `builtin_interfaces/msg/Time`) descriptor encode/decode, and tampered/cyclic descriptor rejection.
   - Regenerate `rattle/ros_schema/mir/` on Linux with `snek prove --write --affected ros_schema` and publish with `snek upload`.

## Hosts

- linux - Rattle MIR proof regeneration (`snek prove --write --affected ros_schema`) requires Linux x86-64 or ARM64

## Related

- [Rewrite ros_cdr float formatting, strict JSON reader, and XCDR2 decoding](/quest/m0/ros-cdr-rewrite.md) - consumes `ros_schema`'s validated descriptors and ASTs
- [TypeScript and WASM SDK (@moq/ros)](/quest/m2/js-ros-sdk.md) - consumes `ros_schema` WASM bindings for RIHS01 hashing and JSON Schema generation

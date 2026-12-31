# Proven ROS 2 CDR/XCDR codec

`ros_cdr` is the bounded, sans-IO codec for ROS 2 CDR and the plain or
delimited XCDR2 encapsulated payloads. It shares `ros_schema`'s parsed message model and emits the same
implementation to Rust and browser WASM through `snek`. Compile a schema once with
`compile_schema_text` and retain its bounded binary descriptor for repeated frame
conversion. Descriptor-based entry points never parse `.msg` text on the frame path.

The text bindings accept a hexadecimal encapsulated frame and return JSON or a
hexadecimal frame. The byte bindings are used by native Rust callers. Invalid
headers, truncation, malformed UTF-8/JSON, unsupported types, length bombs,
parameter-list/mutable encodings, and over-depth nesting fail closed with an
empty result. Mutable parameter-list decoding remains intentionally disabled
until `ros_schema` carries the DDS-XTypes member IDs needed to map reordered or
unknown members without guessing.
Exact float rendering consumes a proved per-frame work budget, so expensive
subnormal expansions fail closed while ordinary large arrays remain supported.

<!-- proven -->
| Claim | Evidence |
| --- | --- |
| Every exported codec path is total and panic-free. | **Proven** by Rattle MIR once the crate proof cache is generated. |
| Encapsulation, endian, alignment, sequence, string, and nesting bounds are checked before reads or allocations. | **Tested** by mutation/truncation and budget tests. |
| Supported plain CDR and scalar-root delimited XCDR2 frames honor their encapsulation and delimiter bounds. | **Tested** with little-endian and delimited-string fixtures. XCDR2 collection and nested roots, plus parameter-list/mutable frames, are rejected before payload decoding. |
| Rust and browser bindings share one codec implementation. | **Tested** through the `snek.toml` exports and the Rust/WASM parity test. |
| Compiled schema descriptors cross the Rust/WASM ABI and can be reused for CDR frames. | **Tested** by the native `CompiledSchema` wrapper, descriptor round-trip tests, and the browser parity test. |
| Official ROS 2 captures for the committed corpus decode successfully. | **Tested** across the Jazzy capture corpus for supported plain CDR messages. |
| CDR and JSON round-trip preserves supported finite scalar, string, array, and nested values. | **Tested** with generated encode/decode cases for a 300-element float array and nested Twist, including UTF-8 and surrogate-pair strings. |
| Byte sequences support numeric JSON, base64 JSON, and zero-copy metadata `{offset,length}` output. | **Tested** in native Rust and browser WASM parity cases. |
| 64-bit integers retain exact values in the JSON representation. | **Tested** with quoted JSON representations of the full signed and unsigned ranges. |
| NaN and infinity never produce invalid JSON. | **Tested** by IEEE NaN and infinity fixtures. JSON `null` encodes as NaN. |
<!-- /proven -->

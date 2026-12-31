# Proven ROS 2 CDR/XCDR codec

`ros_cdr` is the bounded, sans-IO codec for ROS 2 CDR and XCDR encapsulated
payloads. It shares `ros_schema`'s parsed message model and emits the same
implementation to Rust and browser WASM through `snek`.

The text bindings accept a hexadecimal encapsulated frame and return JSON or a
hexadecimal frame. The byte bindings are used by native Rust callers. Invalid
headers, truncation, malformed UTF-8/JSON, unsupported types, length bombs,
and over-depth nesting fail closed with an empty result.

<!-- proven -->
| Claim | Evidence |
| --- | --- |
| Every exported codec path is total and panic-free. | **Proven** by Rattle MIR once the crate proof cache is generated. |
| Encapsulation, endian, alignment, sequence, string, and nesting bounds are checked before reads or allocations. | **Tested** by mutation/truncation and budget tests. |
| Rust and browser bindings share one codec implementation. | **Tested** through the `snek.toml` exports and parity tests. |
| CDR and JSON round-trip preserves supported finite scalar, string, array, and nested values. | **Tested** with official ROS 2 captures and generated encode/decode cases. |
| NaN and infinity never produce invalid JSON. | **Tested** by IEEE special-value fixtures. |
<!-- /proven -->

# SHA-256

<!-- proven -->
| Claim | How we know |
|---|---|
| [`initial`, `compress` and `bytes`](src/lib.rt) return the values in [their specification](specs/Lib.antt) | **Proven** by Rattle, about their 64-bit MIR |
| [`sha256_borrowed`](src/lib.rt) stays within its fixed block, loop, and indexing bounds without heap allocation | **Proven** by Rattle's loop and bounds contracts; digest parity is covered by the Rust and WASM tests |
<!-- /proven -->

To process whole blocks, start with `initial()`, pass the state and a borrowed 64-byte block to `compress` for each block, then call `bytes` to serialize the state. Callers using these three functions supply the padding and the original message length themselves.

`sha256_borrowed` is the bounded, no-allocation entry point used by `ros_schema`.

Shared proven-crate dependency tracking is followed upstream in [snek issue #816](https://github.com/kixel-ai/snek/issues/816).

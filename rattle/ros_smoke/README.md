# ROS smoke crate

This crate sends a single unsigned 64-bit integer through the generated bindings.
It has no ROS or transport dependencies.

<!-- proven -->
| Claim | Evidence |
| --- | --- |
| Every input returns unchanged. | **Proven** on MIR by the [postcondition](src/main.rt) and [reflexivity proof](proofs/Lib.antt). |
| The function terminates without panics or heap operations. | **Proven** on MIR by `total`, `never_panics` and the [default allowance](specs/Allows.antt). |
| Generated Rust and WebAssembly preserve boundary values, including the unsigned high bit. | **Tested** in [Rust](../../tests/ros_smoke.rs), [Node](../../tests/ros_smoke.mjs) and [Bun](../../js/smoke/round-trip.test.ts). |
<!-- /proven -->

# ROS bridge core

`ros_bridge` is the sans-IO state machine shared by the Rust bridge and browser WASM bindings. It contains canonical path validation, lazy demand transitions, DDS QoS to MoQ track policy, bounded latched-writer accounting, and rank-fenced teleoperation leases with dead-man E-stop behavior.

All transitions are deterministic and accept caller-provided clocks. The bridge never performs network or filesystem I/O.

Topic names use a zero-allocation byte-stepping percent encoder and decoder. The current `mir2rs` and `snek js` boundary exports borrowed slices and scalar records, so a fallible `Vec<u8>` result is deliberately not exposed. `escape_byte_at` and `decode_escape` are the shared Rust/WASM contract, and parity tests cover every non-control byte value. The core therefore has no allocating path that can fail under OOM injection.

<!-- proven -->
| Claim | Evidence |
| --- | --- |
| Public state transitions terminate without panics. | **Proven** on MIR by `total`, `never_panics`, and the default `no_more` allowance. |
| Demand attach and detach decisions are derived from subscriber/reader edge counts. | **Tested** by generated Rust and WASM boundary tests. |
| Local-origin demand never subscribes upstream or advertises a mirrored publication, and remote-origin demand never attaches a local DDS subscription. | **Proven** by MIR postconditions and **tested** by Rust/WASM parity. |
| Accepted snapshot updates stay within writer, frame, and byte caps. | **Proven** by MIR postconditions and **tested** with oversized first-writer and replacement updates. |
| QoS classes preserve control priorities and latched reliability. | **Tested** by generated Rust and WASM policy tests. |
| Policy overrides preserve the latched-snapshot safety boundary, reliable forcing, and deny behavior. | **Proven** by MIR postconditions and **tested** by generated Rust/WASM policy tests. |
| Removing a writer is monotonically non-increasing in writer, frame, and byte counts. | **Proven** by MIR postconditions and **tested** by generated Rust/WASM snapshot tests. |
| Lease epoch, rank ceiling, optional epoch fences, E-stop clear gate, timeout fencing, and zero-twist ownership-loss signals are deterministic. | **Proven** by MIR postconditions and **tested** by generated Rust/WASM transition tests. |
| Dead-man and latched E-stop admission gates reject unsafe commands. | **Proven** by MIR postconditions and **tested** by randomized Rust/WASM transition sequences. |
| Transition helpers preserve lease target fields and accepted claims clamp rank to the verified ceiling. | **Proven** by MIR postconditions. |
| Path parsing recursion and all public state transitions remain bounded and panic-free. | **Proven** by MIR termination and panic-freedom checks, with safety behavior **tested** using Rust/WASM parity and randomized host-side sequences. |
| Topic escaping is reversible at the byte level without allocation. | **Proven** by bounded MIR byte-step functions and **tested** across all non-control byte values in generated Rust/WASM parity tests. |
<!-- /proven -->

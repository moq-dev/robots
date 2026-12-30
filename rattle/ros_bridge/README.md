# ROS bridge core

`ros_bridge` is the sans-IO state machine shared by the Rust bridge and browser WASM bindings. It contains canonical path validation, lazy demand transitions, DDS QoS to MoQ track policy, bounded latched-writer accounting, and rank-fenced teleoperation leases with dead-man E-stop behavior.

All transitions are deterministic and accept caller-provided clocks. The bridge never performs network or filesystem I/O.

<!-- proven -->
| Claim | Evidence |
| --- | --- |
| Public state transitions terminate without panics. | **Proven** on MIR by `total`, `never_panics`, and the default `no_more` allowance. |
| Demand attach and detach decisions are derived from subscriber/reader edge counts. | **Tested** by generated Rust and WASM boundary tests. |
| Accepted snapshot updates stay within writer, frame, and byte caps. | **Proven** by MIR postconditions and **tested** with oversized first-writer and replacement updates. |
| QoS classes preserve control priorities and latched reliability. | **Tested** by generated Rust and WASM policy tests. |
| Lease epoch, rank ceiling, E-stop clear gate, timeout fencing, and zero-twist ownership-loss signals are deterministic. | **Tested** by generated Rust and WASM transition tests. |
| Transition helpers preserve lease target fields and accepted claims clamp rank to the verified ceiling. | **Proven** by MIR postconditions. |
| Path parsing recursion and all public state transitions remain bounded and panic-free. | **Proven** by MIR termination and panic-freedom checks, with safety behavior **tested** using Rust/WASM parity and randomized host-side sequences. |
<!-- /proven -->

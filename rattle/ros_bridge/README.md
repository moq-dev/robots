# ROS bridge core

`ros_bridge` is the sans-IO state machine shared by the Rust bridge and browser WASM bindings. It contains canonical path validation, MRPC v1 framing, DDS QoS to MoQ track policy, bounded latched-writer accounting, and rank-fenced teleoperation leases with dead-man E-stop behavior.

All transitions are deterministic and accept caller-provided clocks. The bridge never performs network or filesystem I/O.

Path builders use bounded, single-pass percent encoding and fallible `String` allocation. Invalid names, prefixes, OOM, or paths over the wire bounds return an empty string. Empty prefixes emit paths directly at the relay root. Rust and WASM parity tests cover canonical topic escaping, root paths, invalid prefixes, command ranks, and lease transitions.
<!-- proven -->
| Claim | Evidence |
| --- | --- |
| Public state transitions terminate without panics. | **Proven** on MIR by `total`, `never_panics`, and the default `no_more` allowance. |
| Operator keys never equal the unowned sentinel. | **Proven** by a MIR postcondition. Standard 64-bit FNV-1a is **tested** against known vectors. |
| MRPC v1 carries at most 4 MiB plus the length word. | **Proven** by MIR postconditions on encoded and accepted lengths. Golden frames and malformed inputs are **tested** in Rust and WASM. |
| Accepted snapshot updates stay within writer, frame, and byte caps. | **Proven** by MIR postconditions and **tested** with oversized first-writer and replacement updates. |
| Accepted latched snapshots respect optional per-writer history depth in addition to aggregate caps. | **Proven** by MIR postconditions and **tested** at the generated Rust/WASM boundary. |
| QoS classes preserve control priorities and latched reliability. | **Tested** by generated Rust and WASM policy tests. |
| Policy overrides preserve the latched-snapshot safety boundary, datagram and reliable forcing, and deny behavior. | **Proven** by MIR postconditions and **tested** by generated Rust/WASM policy tests. |
| Removing a writer is monotonically non-increasing in writer, frame, and byte counts. | **Proven** by MIR postconditions and **tested** by generated Rust/WASM snapshot tests. |
| Lease epoch, rank ceiling, verified-rank dead-man fencing, optional epoch fences for claims, heartbeats and releases, mandatory current epoch for E-stop clears, timeout fencing, and zero-twist ownership-loss signals are deterministic. Callers retain the returned state whenever `state_changed` is true, including rejected timeout claims. | **Proven** by MIR postconditions and **tested** by generated Rust/WASM transition tests. |
| Dead-man and latched E-stop admission gates reject unsafe commands. | **Proven** by MIR postconditions and **tested** by randomized Rust/WASM transition sequences. |
| A heartbeat or release with the wrong epoch or grant leaves the state unchanged and emits no stop, even past expiry. Omitted grant IDs match only legacy claims. Motion requires the owning rank. | **Proven** by MIR postconditions and **tested** in Rust and WASM. |
| Transition helpers preserve lease target fields and accepted claims clamp rank to the verified ceiling. | **Proven** by MIR postconditions. |
| Path parsing and all public state transitions remain bounded and panic-free, and a path of the longest length fits a 128 KiB stack. | **Proven** by MIR termination and panic-freedom checks. Stack use is **tested** in unoptimized generated Rust. |
| Topic escaping and path construction are bounded and fail closed on invalid input or OOM. | **Proven** with fallible allocation allowances and **tested** by generated Rust/WASM parity tests. |
| Canonical publish, camera, command, and track paths share bounded single-pass String builders and reject non-canonical peer escapes. | **Tested** by generated Rust/WASM path parity tests. |
| An accepted path is non-empty, at most 4096 bytes and 32 segments, has no `.` or `..` segment, and has no raw or percent-encoded control character or DEL. | **Proven** by MIR postconditions on `check_path` and **tested** against a decoding oracle on random paths. |
| An accepted path is valid UTF-8 before and after percent-decoding, while the canonical `%2F` of a topic segment stays legal. | **Tested** against the standard library's decoder on random paths and every two-byte lead, and by Rust/WASM parity. |
| A caller's prefix also can't percent-encode `.`, `/` or `\`, in any path builder. | **Proven** by a MIR postcondition on the shared prefix check and **tested** in every builder by Rust/WASM parity. |
| `escape_topic` returns at most 4096 bytes, and `unescape_topic` at most the length of its input. | **Proven** by MIR postconditions. |
| `valid_canonical_hash` accepts only 71-byte canonical `RIHS01_` hashes and `schema_track_name` returns at most 78 bytes, navigation- and control-free, failing closed on invalid hashes or OOM. | The 71-byte input length of `valid_canonical_hash`, the 78-byte upper bound of `schema_track_name`, and navigation/control freedom on `check_path` are **proven** by MIR postconditions; `RIHS01_` lowercase-hex validation and OOM fail-closed behavior are **tested** by Rust/WASM parity and OOM tests. |
| An empty allowlist prefix matches no topic. | **Proven** by a MIR postcondition and **tested** by Rust/WASM parity. |
| Every lease transition keeps `last_heartbeat` monotonic. A regressed clock is refused by claims, heartbeats, timeouts, E-stop clears and command admission. | **Proven** by MIR postconditions and **tested** by randomized clocks and Rust/WASM parity. |
| A disconnect by the owner, an owner release matching the grant and optional epoch, or an E-stop by any operator, is accepted and emits a zero twist at any clock, clamped to the last heartbeat, unless the 64-bit epoch is exhausted. | **Proven** by MIR postconditions and **tested** by randomized clocks and Rust/WASM parity. |
| Snapshot updates conserve frames and bytes exactly. A replacement is rejected without a live writer, above the writer cap, or when it would underflow. | **Proven** by MIR postconditions and **tested** by Rust/WASM parity. |
<!-- /proven -->

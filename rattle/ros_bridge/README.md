# ROS bridge core

`ros_bridge` is the sans-IO state machine shared by the Rust bridge and browser WASM bindings. It contains canonical path validation, MRPC v1 framing, DDS QoS to MoQ track policy, bounded latched-writer accounting, and rank-fenced teleoperation leases with dead-man E-stop behavior.

All transitions are deterministic and accept caller-provided clocks. The bridge never performs network or filesystem I/O.

Path builders use bounded, single-pass percent encoding and fallible `String` allocation. Invalid names, prefixes, OOM, or paths over the wire bounds return an empty string. Empty prefixes emit paths directly at the relay root. Rust and WASM parity tests cover canonical topic escaping, root paths, invalid prefixes, command ranks, and lease transitions.

## Topic publish tracks v1

These codecs are available to both hosts. Robot and client IO still use the MRPC request.

A sender chooses a random 128-bit ID (32 lowercase hex digits) per process or Foxglove client. Under the robot prefix it announces `.ros/pub/<topic>/<operator>/<sender>` with one untimed track, `samples`. The robot announces `.ros/pub/.results/<operator>/<sender>` with one `results` track while that sender is live. Topic and operator use the existing canonical escaping. Operators starting with a dot are reserved. Use the announced operator for grants and the lease check. Never take it from a frame.

Every integer below is little endian and times are microseconds on the robot clock. The [golden frames](../../tests/fixtures/ros_publish/v1.tsv) use the Jazzy [String type description](../../tests/fixtures/ros_schema/jazzy/canonical/std_msgs_String.json) and [CDR capture](../../tests/fixtures/ros_cdr/jazzy/official/captures.jsonl).

* One sample per group. The group start is the number, counted by the sender one per message. The track has no timescale because MoQ starts a timed group at its timestamp, which would leave gaps between numbers. Continue numbering across topic reopens or choose a new sender ID. The frame contains version 1 (u8), raw RIHS01 digest (32 bytes), identity length (u16), robot broadcast identity (1–256 bytes, UTF-8 without NUL), lease epoch (u64), deadline (u64), and the remaining CDR including its four-byte encapsulation. The 4 MiB cap includes the header. The CDR codec checks the opaque payload against its schema.
* Each result frame starts with version 1 (u8), kind (u8), and robot timestamp (u64). Kind 0 is a clock with no more fields. Kind 1 (opening) and kind 2 (outcome) continue with topic byte length (u16), code (u8), then either the positive robot limit (u64) or inclusive first and last numbers (u64 each), then the unescaped topic bytes. Topics are absolute UTF-8 names up to 4096 bytes.
* Outcome codes in order from 1 through 12 are written, acknowledged, unacknowledged, skipped, not publishable, type mismatch, stale fence, E-stop, expired, deadline too far, duplicate and no reader. Opening uses 0 for ready or 5, 7, 8 or 12 for refusal. Report skipped for superseded or missing groups. Written means local middleware handoff and is final on Zenoh. On DDS, report acknowledgement by every reliable reader or unacknowledged after 5 s. Keep separate ordered range accumulators per topic for initial outcomes and later DDS confirmations. Flush the old range when requested, timestamping records at emission. Never overwrite a pending range on overlap. A late duplicate already covered by a written or skipped range keeps that original outcome. Code 7 covers a lease held by someone else, a robot restart and an old epoch. Read the lease snapshot and the announced robot identity to tell them apart. Code 11 can report a replay against a retained dispatch cursor in a fresh results stream.

Set MoQ `max_age` to the sender delay (zero means newest only) and subscribe live with the robot limit (default 5 s). MoQ applies the shorter age to superseded groups, measured from when the next one arrived at each hop. A deadline covers the newest group, which MoQ always retains. Measure the opening round trip and refuse to send if it exceeds the robot limit. Send a clock every 10 s while live. Use the newest timestamp plus 999/1000 of elapsed local time since receipt, rounded down. Add the smaller of the robot limit and sender delay plus opening round trip, using the robot limit for zero delay. The one-sided estimate tolerates up to 1000 ppm relative drift. Downlink latency can expire a sample early.

Call `admit_publish` under the same fence lock as enqueue. Supply the current lease snapshot, the operator key from discovery, the configured topic, type and digest, and the decoded header and slices from a single frame. Keep the last successfully enqueued number per operator, sender and topic across reopens. An absent cursor accepts number zero. Only advance on successful enqueue.

Bound the cursor table and refuse new senders when all slots are in use. Retire a departed sender's cursor once the robot limit has elapsed since its last successful enqueue. Use the largest applicable limit if it changed. A sender following the numbering rule created every earlier sample before that enqueue, so even its latest possible deadline has expired. A new robot broadcast identity invalidates all old cursors immediately.

<!-- proven -->
| Claim | Evidence |
| --- | --- |
| Public state transitions terminate without panics. | **Proven** on MIR by `total`, `never_panics`, and the default `no_more` allowance. |
| Operator keys never equal the unowned sentinel. | **Proven** by a MIR postcondition. Standard 64-bit FNV-1a is **tested** against known vectors. |
| Accepted publish samples fit 4 MiB with in-bounds identity and payload offsets. Result frames fit 4125 bytes with a topic suffix of at most 4096 bytes. | **Proven** on MIR. Golden values, malformed frames, truncations and paths are **tested** in Rust and WASM. |
| Dispatch returns the supplied group number strictly above any prior dispatch, with matching digest, identity, epoch and owner (or no owner), no E-stop, a publishable policy and a deadline in the open-closed robot window. | **Proven** on MIR for each transition. The host must commit successful enqueues. Motion exclusions and reordered streams are **tested**. |
| The estimated clock never leads when the robot has advanced by at least 999/1000 of local elapsed time since the stamp. The deadline stays within the robot limit under that assumption. | **Proven** on MIR and **tested** with randomized drift and round trips. |
| Each successful range update takes disjoint ordered ranges and either flushes the first unchanged or joins adjacent equal codes with exactly the original endpoints. | **Proven** on MIR and **tested** against an expanded sequence of numbers and codes. |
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
| An empty allowlist prefix matches no topic. | **Proven** by a MIR postcondition and **tested** by Rust/WASM parity. |
| Every lease transition keeps `last_heartbeat` monotonic. A regressed clock is refused by claims, heartbeats, timeouts, E-stop clears and command admission. | **Proven** by MIR postconditions and **tested** by randomized clocks and Rust/WASM parity. |
| A disconnect by the owner, an owner release matching the grant and optional epoch, or an E-stop by any operator, is accepted and emits a zero twist at any clock, clamped to the last heartbeat, unless the 64-bit epoch is exhausted. | **Proven** by MIR postconditions and **tested** by randomized clocks and Rust/WASM parity. |
| Snapshot updates conserve frames and bytes exactly. A replacement is rejected without a live writer, above the writer cap, or when it would underflow. | **Proven** by MIR postconditions and **tested** by Rust/WASM parity. |
<!-- /proven -->

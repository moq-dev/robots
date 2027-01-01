# [M] Demux ROS 2 action feedback with one long-lived subscription per action

## Goal

Replace per-goal action feedback subscribers in `moq-ros`'s `Dispatch` with one long-lived, bounded UUID-demuxed feedback subscription per listed action across both DDS and `rmw_zenoh` backends, so feedback published immediately upon goal acceptance is never lost to writer-reader discovery races while keeping idle MoQ/WAN traffic at zero and bounding per-goal memory and concurrency.

Non-goals: changing wire formats, `ros/catalog`, or `rattle/` crates; buffering feedback for unregistered or already-finished goal UUIDs; or modifying `moq-ros join`'s `LocalActionProxy` (`rs/moq-ros/src/rpc/proxy.rs`).

## Plan

Decided 2027-01-01 (`/quest-import` triage of `#53`):

- **Keep one long-lived local feedback subscription per listed action in `Dispatch` and demux samples to active goals by 16-byte goal UUID, sequenced after `/quest/m3/rmw-zenoh-adapter.md`.** ✅ Eliminates the volatile feedback discovery race completely (matching standard ROS 2 action clients), keeps idle WAN/MoQ traffic at zero (local loopback subscription only, preserving `VISION.md`'s zero-uplink north star), and covers both DDS and `rmw_zenoh` cleanly on top of PR `#61`'s `RpcGraph` refactor (rejected: awaiting `SubscriptionMatched` on a per-goal feedback reader, which only narrows the race because the action server's writer matches on its own schedule and adds per-goal discovery latency).

Implementation guidance:

1. **Thread `RpcGraph` into `Dispatch` and retain unchanged actions across catalog refreshes (`rs/moq-ros/src/rpc/dispatch.rs`, `rs/moq-ros/src/lib.rs:3829-3834`):**
   - Currently `Call::action` (`rs/moq-ros/src/rpc/dispatch.rs:402-430`) opens a fresh feedback reader per goal (`L426`) and only awaits readiness on `send_goal`, `get_result`, and `cancel_goal` (`L427-429`), while `Dispatch::replace` (`L77-109`, invoked on every `catalog_dirty` at `rs/moq-ros/src/lib.rs:3829-3834`) unconditionally replaces the entire `BTreeMap<String, Arc<Endpoint>>`.
   - Give `Dispatch` the `RpcGraph` handle so `Dispatch::replace` diffs incoming `CatalogAction` entries against existing ones:
     - When an action is unchanged (same name, goal/result/feedback types and RIHS01 hashes, and `ActionResultCodec` inputs), retain the existing `Arc<Endpoint>` so its live `FeedbackDemuxer` and in-flight goal registrations survive unrelated topic/service catalog churn undisturbed.
     - When a new action appears, create its `FeedbackDemuxer` immediately (before any goal is accepted).
     - When an action disappears or changes type/hash, call an explicit `demuxer.close()` on the removed `Endpoint` during `Dispatch::replace` (do **not** rely on `Drop` alone, because `Dispatch::handler` holds a cloned `Arc<Endpoint>` for the entire lifetime of any in-flight goal, up to `MAX_DDS_ACTION_WAIT`), so the old local DDS/Zenoh subscription and pump task tear down immediately without waiting on running goals. Any in-flight goal whose feedback receiver closes continues running to completion against its existing `get_result`/`cancel_goal` services without further feedback (matching current behavior across brief discovery flaps) rather than treating feedback-stream closure as an error or cancelling the goal.
2. **Implement a bounded, backend-agnostic `FeedbackDemuxer` (`rs/moq-ros/src/rpc/dispatch.rs`, `rs/moq-ros/src/rpc/mod.rs`):**
   - Factor a single-pass `parse_action_feedback(payload: &[u8]) -> Option<([u8; 16], Vec<u8>)>` helper alongside `action_feedback_for_uuid` (`rs/moq-ros/src/rpc/mod.rs:676`), rejecting frames larger than `MAX_RPC_FRAME_BYTES` or truncated before the 16-byte goal UUID.
   - Own one local feedback subscription per listed action:
     - `RpcGraph::Dds`: one volatile/reliable `Reader` on `rt<action>/_action/feedback`.
     - `RpcGraph::Zenoh`: one subscriber on `<action>/_action/feedback`.
   - Run a single pump task/thread per action that reads local feedback frames and routes them into a mutex-protected registry keyed by `[u8; 16]` goal UUID, stopping promptly when the demuxer is dropped or closed (closing all active receivers so waiters wake immediately instead of stalling until `MAX_DDS_ACTION_WAIT`):
     - **Zero idle buffering:** samples whose goal UUID is not currently registered (idle, unknown, duplicate late arrivals after completion/cancellation) are dropped immediately with zero retention.
     - **Bounded active goals:** cap registered goals per demuxer at `MAX_RPC_CONCURRENCY` (fail closed with `RpcStatusCode::Busy` if exceeded).
     - **Bounded per-goal and aggregate byte budget without head-of-line blocking:** bound retained feedback by **bytes** (not frame count alone, since `MAX_RPC_FRAME_BYTES` is 4 MiB at `rs/moq-ros-dds/src/rpc.rs:10` and 64 goals × 64 frames × 4 MiB would allow 16 GiB). Enforce a per-goal byte cap (e.g. `4 MiB`, sufficient for at least one max-size feedback frame) and a shared aggregate byte budget across all goals on the demuxer (e.g. `16 MiB`), alongside a per-goal frame cap (e.g. `64` frames). On overflow, evict the oldest queued frame(s) (first from the target goal, and if needed from the largest/oldest queued goal under the shared budget) without blocking the pump, so slow remote callers can never grow robot memory past the aggregate cap or stall feedback delivery to sibling goals.
   - In `Call::action`:
     - Register the generated 16-byte goal UUID with the action's `FeedbackDemuxer` **before** calling `self.write(&send.writer, goal)`.
     - Hold an RAII registration guard that unregisters the UUID on every exit path (normal result, goal rejection, cancellation, timeout, error, or drop).
     - Drain the goal's demuxed feedback receiver in the action loop instead of polling a per-goal DDS/Zenoh feedback reader.
3. **Remove the test peer workaround (`rs/moq-ros-dds/examples/ros_peer.rs:294-303`):**
   - Delete the `listeners > 0` wait loop in `rs/moq-ros-dds/examples/ros_peer.rs:294-303` so the action server publishes feedback immediately upon goal acceptance and the live action test actually exercises the race.
4. **Verification:**
   - Deterministic unit tests for `FeedbackDemuxer` and `Dispatch::replace` covering:
     - Immediate feedback emitted at goal acceptance (registered before `send_goal`) arrives in full (`1, 2, 3, 4`, no dropped first sample).
     - Multiple concurrent goals on the same action receive strictly their own feedback (zero cross-goal delivery).
     - Slow consumer backpressure hits both the per-goal and shared aggregate byte caps (tested with multi-megabyte feedback frames across many stalled goals) without exceeding the byte budget or blocking sibling goals.
     - Malformed/oversized frames, unregistered UUIDs, duplicate/out-of-order samples, and late feedback after completion or cancellation are handled cleanly without leaking entries or retaining memory.
     - Unrelated catalog churn in `Dispatch::replace` retains the live demuxer and active goal registrations, whereas action removal or type/hash change immediately closes the old subscription and pump via explicit `close()` even while an in-flight goal holds `Arc<Endpoint>`, and that in-flight goal still finishes via `get_result` without being erroneously cancelled.
   - Live DDS and Zenoh action integration tests (with `ros_peer.rs` publishing immediately without waiting for `listeners > 0`, plus action server restart re-matching the long-lived feedback subscription).
   - Run `nix develop --command just ci`.

## Required

- [Native rmw_zenoh local-graph adapter](/quest/m3/rmw-zenoh-adapter.md) - refactors `rs/moq-ros/src/rpc/dispatch.rs` around `RpcGraph` for DDS and `rmw_zenoh`

## Closes

- [#53](https://github.com/moq-dev/robots/issues/53)

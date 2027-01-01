# [M] Make RPC dispatch async, share join proxy discovery, and harden RPC CDR handling

## Goal

Eliminate `rpc/dispatch.rs`'s 2 ms `spawn_blocking` busy-polling loops (up to 64 OS threads spinning at 500 Hz for 10 minutes) while preserving mid-goal disconnect cancellation, eliminate `rpc/proxy.rs`'s O(N_endpoints × 10 Hz) per-endpoint `discovered_writers()` scans while keeping single-active join proxy election, replace hand-rolled CDR packing of metadata structs (`SendGoal_Response`, `CancelGoal_Response`, `GoalStatusArray`) with `CompiledSchema`, and fail closed on non-`CDR_LE` headers in `action_payload_with_uuid`.

Non-goals: removing single-active join proxy election or changing the `moq-socket` wire protocol, routing float-bearing action goals/feedback through JSON (which would turn `±inf` into `NaN`), or changing action feedback subscription lifecycle (tracked in `/quest/m3/action-feedback-demuxer.md`).

## Plan

Decided 2027-01-01 with the maintainer (`/quest-plan` audit):

- **Keep single-active join RPC proxying, fix its scaling with one shared participant discovery watcher, and convert `rpc/dispatch.rs` from `spawn_blocking` 2 ms polling to detached async RustDDS tasks.** ✅ Preserves multi-operator `join` conflict safety and disconnect-mid-goal `CancelGoal` delivery while eliminating 500 Hz thread spin and O(N) discovery scan storms (rejected: reverting PR `#38` to opt-in/fail-fast; awaiting dispatch inline inside `select!`, which would drop `CancelGoal` on socket loss).

Implementation guidance:

1. **Replace `spawn_blocking` + 2 ms `park_timeout` polling in `rs/moq-ros/src/rpc/dispatch.rs` with detached async tasks:**
   - Replace the blocking `std::thread::park_timeout(Duration::from_millis(2))` loops (`rs/moq-ros/src/rpc/dispatch.rs:158,198,244,407,593`) with async RustDDS `async_sample_stream()` / status-event streams driven directly on Tokio (matching how `proxy.rs` already reads DDS asynchronously).
   - **Preserve disconnect cancellation:** spawn the async RPC dispatch as a detached, permit-holding Tokio task (signaled via its cancellation channel/token rather than dropped inline inside `rs/moq-ros/src/rpc/socket.rs:690-694`'s `tokio::select!`) so when an operator disconnects mid-action (`lost(&mut demand)`), the detached task still completes sending `CancelGoal` to the ROS action server before releasing its concurrency permit. Add a disconnect-mid-goal regression test verifying `CancelGoal` still reaches the action server after abrupt socket drop.
2. **Share participant discovery in `rs/moq-ros/src/rpc/proxy.rs` and flush ACKs on action drain:**
   - Add one shared participant-level discovery monitor per `join` session that publishes snapshots of relevant discovered writers (and bridge origin markers) over a `tokio::sync::watch` channel, replacing every endpoint task's independent 100 ms `participant.discovered_writers()` poll (`rs/moq-ros/src/rpc/proxy.rs:603`).
   - Add a bounded `async_wait_for_acknowledgments()` flush to `serve_action` during `Draining`, matching `serve_service` (`proxy.rs:1309`), and ensure draining ends promptly once acknowledged rather than waiting up to `MAX_DDS_RPC_WAIT` (5 s) when no goals remain active.
3. **Replace hand-rolled metadata CDR packing and guard `action_payload_with_uuid`:**
   - Replace manual CDR packing/slicing of the non-float action control structs (`SendGoal_Response`, `CancelGoal_Response`, `GoalStatusArray`) in `rpc/proxy.rs` and `rpc/dispatch.rs` with `CompiledSchema`.
   - **Keep raw byte splicing** in `rpc/mod.rs:639` (`action_payload_with_uuid` / `strip_action_goal_id`) so caller action goals and feedback never round-trip through JSON (where `±inf` would become `NaN`), and explicitly validate and reject any encapsulation header other than `CDR_LE` (`[0x00, 0x01, _, _]`) with a clear error + unit test.
4. **Verification:**
   - Run `rs/moq-ros/src/rpc/proxy_test.rs`, `rs/moq-ros/src/rpc/test.rs`, `rs/moq-ros/tests/join.rs`, and `nix develop --command just ci`.
   - Verify concurrent action/service dispatch runs asynchronously without `spawn_blocking` 2 ms polling, disconnect-mid-goal still delivers `CancelGoal`, and multiple joined services share one discovery watcher.

## Related

- [Demultiplex action feedback through one long-lived reader per action](/quest/m3/action-feedback-demuxer.md) - also updates `rpc/dispatch.rs` action feedback handling
- [Delete dead moq-ros-dds mocks, split lib.rs, extract moq-ros-client, and feature-gate operator tools](/quest/m1/split-moq-ros-and-delete-mocks.md) - removes `rpc/codec.rs`'s unverified schema duplicate

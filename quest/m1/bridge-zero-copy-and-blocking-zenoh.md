# [M] Eliminate bridge payload copies, blocking Zenoh calls, and startup double-hashing

## Goal

Remove avoidable work from the live bridge in `rs/moq-ros`, `rs/moq-ros-dds`, and `rs/moq-ros-zenoh`: keep blocking Zenoh calls off Tokio workers, forward DDS topics zero-copy on `Bytes`, remove `load_schemas()` double-hashing, wake latched topics only when something changed, eliminate the JSON parse-then-reserialize on `topic echo`, and stop MCP `resources/subscribe` from draining full-bandwidth payloads.

Non-goals: the Zenoh `/cmd_vel` stop path, unchanged-lease publishes, and `Proxies::shutdown` spin (handled in `/quest/m1/bridge-control-plane-and-rpc-safety.md`), the `has_reader` polling loops and `StreamError::Skip` recovery (handled in `/quest/m1/join-typestate-and-media-bag-offload.md`), replacing RustDDS or `zenoh` with native Rattle sockets (handled in `/quest/m4/native-dds-and-zenoh-drivers.md`), or changing wire schemas.

## Plan

Decided 2027-01-02 with the maintainer (`/quest-plan` root causes and physics limits):

- **Fix zero-copy forwarding, blocking Zenoh calls, and startup double-hashing directly on the live Rust bridge rather than deferring them to `m4`.** ✅ Removes 20 MiB of redundant copies per 10 MiB `/map`, cuts `moq-ros up`/`join` cold-start time roughly in half (improving `bench/RESULTS.md` join time), and establishes the zero-copy non-blocking invariants that `m4`'s native drivers will inherit (rejected: leaving these crutches until `m4`'s upstream-gated cutover).

Implementation guidance:

1. **Isolate blocking Zenoh calls from Tokio worker threads in `rs/moq-ros-zenoh/`:**
   - Audit every `.wait()` call in `rs/moq-ros-zenoh/src/lib.rs` (`declare`, `subscribe`, `publisher`, `Reader::history`, `Publisher::matched`, `Publisher::write`) and `rs/moq-ros-zenoh/src/rpc.rs` (`server`, `Client::send`, `Request::reply`). Do **not** assume Zenoh 1.10.2's `.await` is non-blocking (its `IntoFuture` implementations can run `self.wait()` synchronously on the polling thread): verify Zenoh 1.10.2's `Resolvable` implementation and offload `CongestionControl::Block` writes and blocking declarations/queries onto dedicated blocking workers or `spawn_blocking` so a congested link can never starve Tokio workers. Reduce per-sample `Mutex<Discovery>` contention in `Inbox::push` (e.g., cache validated publisher GIDs or use lock-free/read-mostly lookup), and pass `Bytes` through `Reader` without an extra `.to_bytes().into_owned()` `Vec<u8>` copy when contiguous.
   - Decided 2027-01-02 (afk, `/quest-afk`): keep all surviving synchronous Zenoh `.wait()` calls (`Client::send` in `rs/moq-ros-zenoh/src/rpc.rs`) completely out of `FenceGate::dispatch`'s `Mutex` (`rs/moq-ros/src/rpc/dispatch.rs`, `rs/moq-ros/src/rpc/mod.rs`), performing only a bounded non-blocking handoff/enqueue under the fence. Limit the off-gate worker's pre-send fence recheck and E-stop/lease-change queue drop strictly to fenced mutations (`ServiceRequest` and `SendGoal`); `CancelGoal` and `GetResult` for an already-sent goal bypass the fence and must never be dropped on E-stop or lease change. Do **not** build a throwaway off-gate queue for `RpcKind::TopicPublish` (`Publisher::matched`/`Publisher::write`), which `/quest/m1/publish-track-robot.md` replaces and `/quest/m1/publish-track-clients.md` deletes before `v0.1.0` (closing `#117`).
2. **Zero-copy DDS forwarding (`rs/moq-ros-dds/src/dds.rs`, `bridge.rs`, `rs/moq-ros/src/lib.rs`):**
   - Change `RawCdrWriter` / `RawCdrAdapter` (`rs/moq-ros-dds/src/dds.rs`) and `graph::Writer::write` to accept `Bytes` and return `Ok(value.slice(4..))` zero-copy (matching `MediaFrameAdapter` in `media_writer.rs`), eliminating both `sample.to_vec()` (`lib.rs`) and `Bytes::copy_from_slice(body)` (`dds.rs`) — removing 20 MiB of extra allocations/copies per 10 MiB `/map`.
   - In `rs/moq-ros-dds/src/relay.rs` and `rattle/ros_catalog/src/motion.rt`, validate incoming `/cmd_vel` datagrams by length/header without allocating a temporary `CmdVelFrame` `Vec<u8>` copy (`rs/moq-ros-dds/src/bridge.rs` already validates `command.payload` in place via `ros_catalog::apply`).
   - In `run_up`, avoid waking idle latched topics every 250 ms when no writer changed, **while preserving `Reader::history`'s retry invariant on `rmw_zenoh`**: `rs/moq-ros-zenoh/src/lib.rs` skips starting a new history query while an earlier query is still in flight (`self.pending.upgrade().is_some()`), so wake the latched topic both when discovered writers change **and** when an in-flight `Reader::history` query finishes while `writers` is not yet a subset of `known` (or keep retrying until `writers.is_subset(&known)`). Add a deterministic two-writer `/tf_static` test where writer B appears while writer A's history query is still in flight, asserting B's latched transforms arrive.
3. **Eliminate startup double-hashing and unnecessary round-trips:**
   - In `load_schemas()` (`rs/moq-ros/src/lib.rs`), skip `schemas.scan_prefixes(...)` when `msg_paths` is empty so `moq-ros up` and `moq-ros join` stop cloning, re-parsing, and re-hashing the entire ROS AMENT schema tree a second time on every launch.
   - In `rs/moq-ros/src/cli/mod.rs` (`format_sample`), emit Rattle's already-valid compact JSON string directly when `--pretty` is false instead of parsing into `serde_json::Value` and re-serializing.
   - In `rs/moq-ros/src/mcp/resources.rs`, avoid downloading and discarding full-bandwidth camera/topic payloads solely to drive 500 ms dirty-flag `notifications/resources/updated` events (use track/catalog metadata or group-arrival notifications without pulling full frames where `moq-net` supports it; if `moq-net` lacks a header-only subscription mode, document the gap and file a concise upstream `moq-dev/moq` issue).
4. **Verification:**
   - Measure and report paired before/after numbers (≥ 5 alternating trials via `quest gate`): `load_schemas()` cold-start time, `/cmd_vel` bridge processing latency, 10 MiB `/map` `join` copy/memory & transfer latency, idle CPU with 30 latched topics, Tokio worker stall time while a Zenoh link is congested, and `FenceGate::dispatch` hold duration instrumented separately from Zenoh enqueue/drop wait duration.
   - Verify a stalled Zenoh Service/Action RPC (`Client::send`) preserves the `< 51 ms` E-stop bound without relaxing it (alongside `#103`'s zero-Twist stop invariant), verify queued fenced mutations (`ServiceRequest`, `SendGoal`) are dropped when E-stop or a lease change fires, and add a Zenoh test verifying that E-stop still delivers `CancelGoal` (and does not drop `GetResult`) for an already-accepted goal.
   - Run `nix develop --command just ci`.

## Required

- [Fix Zenoh proxy panics, separate E-stop control plane, drain shutdowns, and harden RPC dispatch](/quest/m1/bridge-control-plane-and-rpc-safety.md) - rewrites `motion.rs` and the Zenoh `/cmd_vel` writer this builds on
- [Unify join live/replay typestate and shared discovery, offload media work, and bound archive RAM](/quest/m1/join-typestate-and-media-bag-offload.md) - rewrites the same `lib.rs` forwarding loops around its discovery watcher

## Related

- [Replace RSC\x01 with flat-indexed RSC\x02 compiled schema handle and push ros_cdr to physics limits](/quest/m0/ros-cdr-flat-schema-and-codec-physics.md) - eliminates `ActionResultCodec`'s CDR→JSON→CDR round-trip inside proven `rattle/ros_cdr`
- [Delete dead moq-ros-dds mocks and fix concrete CLI and camera catalog bugs](/quest/m1/split-moq-ros-and-delete-mocks.md) - touches overlapping `lib.rs` / `cli/mod.rs` / `schema.rs` code
- [Re-run x86_64 transport benchmark post-#56 and add browser fan-out](/quest/m3/livekit-benchmark.md) - measures join and latched `/map` improvements in `bench/RESULTS.md`
- [Build native Rattle RTPS/DDS and rmw_zenoh I/O drivers](/quest/m4/native-dds-and-zenoh-drivers.md) - inherits zero-copy non-blocking transport invariants
- [Accept topic publish tracks on the robot and use them in topic pub](/quest/m1/publish-track-robot.md) - moves topic publishing off `FenceGate::dispatch` onto publish tracks
- [Move Foxglove and MCP to topic publish tracks and delete the TopicPublish request](/quest/m1/publish-track-clients.md) - deletes the blocking `RpcKind::TopicPublish` arm and closes `#117`
- [#117](https://github.com/moq-dev/robots/issues/117) - Service/Action `Client::send` counterpart to the `TopicPublish` fence stall closed by `/quest/m1/publish-track-clients.md`

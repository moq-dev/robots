# [M] Fix Zenoh proxy panics, separate E-stop control plane, drain shutdowns, and harden RPC dispatch

## Goal

Fix the verified runtime crash, teleop E-stop safety, shutdown-flush, and RPC resource-exhaustion defects in `moq-ros up` and `rpc/`: eliminate the guaranteed `tokio::select!` panics in `zenoh_service`/`zenoh_action`, isolate reliable lease/E-stop commands from `/cmd_vel` datagrams via a prioritized control channel and per-command-path latest-wins slots, flush MoQ leases and Zenoh zero-`Twist`s cleanly on shutdown (with fail-closed `FenceGate` even when `owner == 0` and high Zenoh priority + reliable bounded stop delivery for `/cmd_vel`), make `FeedbackDemuxer` lazy and self-healing, cap `.ros/cmd/**` route tasks, and prune departed local topics.

Non-goals: changing wire formats (handled in `/quest/m0/rattle-lease-grant-and-sha256-keys.md`), hardening the `TopicPublish` request arm that `/quest/m1/publish-track-clients.md` deletes before `v0.1.0`, refactoring `join` live/replay typestate (handled in `/quest/m1/join-typestate-and-media-bag-offload.md`) or `bag/export` (handled in `/quest/m4/mcap-export-and-dump-throughput.md`), or duplicating `moq-tokio`'s reconnect loop (handled in `/quest/m3/relay-restart-resilience.md`).

## Plan

Decided 2027-01-02 with the maintainer (`/quest-plan` post-audit):

- **Fix all robot-side control-plane, Zenoh proxy panic, shutdown-flush, and RPC resource-bound bugs in one focused `m1` quest gating `v0.1.0` (`m2/first-release-setup.md`).** ✅ Eliminates real panics on Zenoh teardown, closes `Estop` head-of-line blocking behind 50 Hz `cmd_vel` floods and Zenoh congestion (`#103`), prevents unleased operators from overwriting the lease holder's `cmd_vel` setpoints, ensures revoked leases and zero `Twist`s actually reach operators/Zenoh before process exit, and prevents long-running robots from crashing at 4096 ephemeral topics or spawning unbounded `.ros/cmd/**` tasks (rejected: shipping `v0.1.0` with known Zenoh panics, `Estop` HOL blocking, and un-flushed shutdowns).

Implementation guidance:

1. **Fix guaranteed Zenoh `tokio::select!` panics & shutdown busy-spin (`rs/moq-ros/src/rpc/proxy.rs`):**
   - In `zenoh_service` (`proxy.rs:1642-1684`) and `zenoh_action` (`proxy.rs:1686-1725`), replace refutable `Some(q) = stream.next()` arms with irrefutable `q = stream.next()` / `None => break` handling so closing a Zenoh queryable exits cleanly instead of panicking with `"all branches are disabled and there is no else branch"`.
   - Replace `Proxies::shutdown`'s 100% CPU `while !task.is_finished() { tokio::task::yield_now().await; }` busy-spin (`proxy.rs:124-130`) with awaiting `JoinSet`/completion handles.
2. **Prioritize E-stop/lease control over `/cmd_vel`, isolate per-operator `cmd_vel` slots, and harden Zenoh `/cmd_vel` stop delivery (`rs/moq-ros/src/{lib,motion}.rs`, `rs/moq-ros-zenoh/src/lib.rs`):**
   - Replace the single shared `command_tx: mpsc::channel(64)` (`lib.rs:3593`) with: (a) a bounded reliable control channel for `lease` commands polled first via `biased;` in `run_up`, and (b) **one latest-wins slot per command path** (bounded by `MAX_COMMAND_PATHS`, or admission against the active lease before replacing a shared slot) so an unleased operator flooding `cmd_vel` datagrams can neither backpressure `Estop` nor overwrite the active lease holder's velocity setpoints.
   - Give `/cmd_vel` a higher Zenoh `Priority` (`RealTime` / `InteractiveHigh`) in `rs/moq-ros-zenoh/src/lib.rs` so bulk sensor data on a congested Zenoh link does not sit ahead of a stop (`#103`). **Forbid plain `CongestionControl::Drop` for zero `Twist` stops** (in `zenoh-transport 1.10.2`, `Drop` silently returns `Ok` when the pipeline drops a message, which would falsely clear `unsent_stop`); keep `CongestionControl::Block` on a **dedicated blocking motion-writer thread** so a congested link never stalls the bridge event loop, coalesce moving `Twist`s latest-wins there, let a zero `Twist` from an E-stop or lease expiry preempt them, and surface non-delivery as an error so `unsent_stop` stays armed until the stop is queued or shutdown retries it. Add a deterministic test that stalls a local Zenoh link and asserts that lease snapshots and RPC fences keep flowing and that the local `/cmd_vel` subscriber receives the zero `Twist`.
   - Split read-only `Motion::apply_twist()` from `Motion::transition()` (`motion.rs`) so 50 Hz Twists do not lock `FenceGate`, iterate `active_actions`, or serialize/publish unchanged `ros/lease` snapshots, and drop the redundant unconditional `tokio::task::yield_now().await` in `run_up`.
   - Cap active `.ros/cmd/**` routes in `run_up` (e.g., `MAX_COMMAND_PATHS = 256`), bound post-withdrawal `drain.await` with a short timeout (e.g., 2 s) so dead clients without FIN don't leak tasks, and refresh `tracks = broadcast.tracks()` on same-identity handover in `consume_cmd_vel_track`.
3. **Make `run_up` shutdown fail-closed & flushed on both DDS and Zenoh (`rs/moq-ros/src/{lib,motion,graph}.rs`, `rs/moq-ros/src/rpc/{mod,dispatch,socket}.rs`):**
   - Add an explicit `closed: bool` bit to `FenceGate` tripped synchronously at shutdown start so `Call::fenced()` (`dispatch.rs:369-380`) and `register_action()` reject new mutations immediately even when `lease.owner == 0`; also select on `control.shutdown.cancelled()` in `ServiceRequest` so stalled service calls don't block shutdown for 5 s.
   - In `Motion::shutdown()` (`motion.rs:120-129`), always publish the lease transition when `result.accepted || self.unsent_stop` (so a prior failed `stop()` never suppresses publishing the lease revocation/E-stop), finish `self.leases`, and in `run_up` (`lib.rs:4114`) call `connection.drain(ACK_TIMEOUT).await` before dropping `connection`.
   - Add `Graph::close().await` (calling `session.close().await` on Zenoh with a bounded timeout) so the final zero `Twist` flushes out of Zenoh's TCP buffer before exit.
4. **Harden RPC `Dispatch`, `FeedbackDemuxer`, `socket.rs`, and `run_up` topic lifecycle:**
   - Make `FeedbackDemuxer` (`dispatch.rs:124-144, 696-810`) open lazily on the first `ActionGoal` (zero idle local feedback traffic), self-heal automatically if `!is_live()`, and ensure DDS reader depth/budget accommodates concurrent goals without silent 4-sample burst drops.
   - In `Call::service` (`dispatch.rs:338-360`), filter out own-participant prefix on match events before selecting `in_band_header(writer)`; in `dispatch.rs:621-624`, preserve the original `run` error when cleanup `cancel_goal` also fails.
   - Keep `rpc/socket.rs`'s single-group-per-direction wire contract intact (`moq-net 0.22.6` already bounds each open group at 32 MiB by trimming oldest frames from the front, so do **not** split feedback across multiple groups or add a cumulative per-goal byte cap that cuts off live operators).
   - Prune departed local topics from `live_topics`, `topics`, `latched`, and `catalog_topics` in `run_up` (`lib.rs:3621-3625, 3896-3919`) once all local writers leave and no retained state remains, preventing `MAX_LOCAL_TOPICS` (4096) crashes on long-running robots.
   - Switch `LiveTopic::forward`'s `max_rate_hz` rate limiter (`lib.rs:1553-1565`) from wall-clock `SystemTime` (`now_micros()`) to the monotonic bridge clock (`self.timestamp`), and track direct `--camera` tasks in a `JoinSet` (`lib.rs:3721-3770`).
5. **Verification:**
   - Add targeted unit and live tests covering: Zenoh `zenoh_service`/`zenoh_action` clean close without panic, Zenoh `Motion::shutdown()` zero-Twist delivery + priority + congested `/cmd_vel` stop behavior, two-operator flood test (unleased operator flooding `cmd_vel` neither drops the lease holder's Twists nor delays `Estop`), `owner == 0` shutdown blocking in-flight RPCs, `Motion::shutdown()` publishing after `unsent_stop`, lazy/self-healing `FeedbackDemuxer`, `run_up` departed-topic pruning, and monotonic rate limiting.
   - Run `nix develop --command just ci`.

## Closes

- [#103](https://github.com/moq-dev/robots/issues/103)

## Related

- [Eliminate bridge payload copies, blocking Zenoh calls, and startup double-hashing](/quest/m1/bridge-zero-copy-and-blocking-zenoh.md) - moves the remaining blocking Zenoh calls off Tokio
- [Verify and harden moq-ros across live relay restarts](/quest/m3/relay-restart-resilience.md) - also updates `run_up` and `motion.rs` for relay drops
- [Echo grant_id in LeaseSnapshot and CmdVelFrame and switch operator_key to SHA-256](/quest/m0/rattle-lease-grant-and-sha256-keys.md) - updates `Motion` / `admit_cmd_at` lease fencing
- [Move Foxglove and MCP to topic publish tracks and delete the TopicPublish request](/quest/m1/publish-track-clients.md) - deletes `RpcKind::TopicPublish` before `v0.1.0`

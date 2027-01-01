# [S] Emit zero Twist and revoke lease on moq-ros up shutdown

## Goal

Ensure every graceful stop or error exit of `moq-ros up` revokes any active teleop lease via `proven::disconnect`, cancels active RPC actions, publishes one zero `Twist` to `/cmd_vel`, and waits with a short bounded timeout for reliable local readers to acknowledge it before exiting.

Non-goals: modifying `rattle/ros_bridge` (the proven `disconnect` transition already enforces the invariant), protecting against uncatchable `SIGKILL` or power loss (robot bases still need their own hardware/firmware `cmd_vel` watchdog as defense-in-depth), or changing wire or JSON schemas.

## Plan

Decided 2027-01-01 (`/quest-import` triage of `#64`):

- **Wire `proven::disconnect` and a bounded `/cmd_vel` acknowledgment wait into `run_up` shutdown after `/quest/m2/release-packaging.md` lands `cli::shutdown_signal()` and `SHUTDOWN = 5s`.** Reuses the proven `rattle/ros_bridge` disconnect transition with zero Rattle changes and satisfies the bridge's dead-man stop invariant on every graceful stop or error exit without blocking when no local reader is present (rejected: landing an immediate fix on `main` before PR `#59` introduces `cli::shutdown_signal()`; documenting only that robot bases need their own `cmd_vel` watchdog, which remains required for `SIGKILL`/power loss as defense-in-depth but leaves graceful bridge stop violating the bridge's own stop guarantee).

Implementation guidance:

1. **Expose `LiveCommandBridge::shutdown(&mut self, now: u64) -> CommandResult` (`rs/moq-ros-dds/src/bridge.rs:126-236`):**
   - Call `proven::disconnect(self.lease, self.lease.owner, now)` (`rattle/ros_bridge/src/lease.rt:181-196`). When `self.lease.owner == 0`, `proven::disconnect` is a no-op (`accepted == false`, `emit_zero_twist == false`, `state_changed == false`); when a lease is active, it atomically sets `owner = 0`, `estop = true`, `emit_zero_twist = true`, and bumps `lease_epoch`.
   - Apply `if result.state_changed { self.lease = result.state; }` and return `CommandResult`, matching `LiveCommandBridge::tick`. Zero `rattle/` changes are needed.
2. **Move `cli::shutdown_signal()` inside `run_up` (`rs/moq-ros/src/lib.rs`):**
   - Instead of racing `cli::shutdown_signal()` outside `run_up` in `Command::Up`, create and pin `let shutdown = cli::shutdown_signal(); tokio::pin!(shutdown);` at the very start of `run_up` (before `client.connect(...)`) so PID-1 signal registration and PR `#59`'s `up_exits_cleanly_when_it_is_stopped` (`rs/moq-ros/tests/cli.rs`) behavior during dial remain intact.
   - Select on `&mut shutdown` during `client.connect(...)` (returning `Ok(())` cleanly before any lease exists) and inside `run_up`'s main event loop alongside `workers.join_next()`, `connection.closed()`, and the tick sleep.
3. **Funnel every `run_up` exit path through one teardown helper:**
   - Once `command_bridge`, `rpc_gate`, `lease_producer`, and `cmd_writer` are created, run the loop body inside an inner async block/helper so every exit — signal stop, `connection.closed()`, or any `?` loop error — runs a single teardown path before returning the original `Result<(), CliError>`.
   - Teardown sequence:
     1. Advance lease and RPC fence atomically: `let shutdown = rpc_gate.transition(|| { let result = command_bridge.shutdown(bridge_millis(&shared_media_clock)); (result, rpc_lease_snapshot(command_bridge.lease())) });`. Because `snapshot.estop` becomes `true`, `FenceGate::transition` (`rs/moq-ros/src/rpc/mod.rs:557-567`) marks all active RPC actions cancelled.
     2. Best-effort publish the updated `ros/lease` snapshot via `publish_lease_snapshot(...)`, ignoring errors (the relay connection may already be closed).
     3. If `shutdown.emitted_zero_twist` and `cmd_writer` is `Some(writer)`, write one `moq_ros_dds::zero_twist_payload()` to `cmd_writer`, logging and continuing on write error so teardown never masks the exit or aborts cleanly exiting.
     4. Only when a local `/cmd_vel` reader exists (`has_local_reader(&rtps, "rt/cmd_vel")`), await `tokio::time::timeout(ACK_TIMEOUT, writer.async_wait_for_acknowledgments())` with a short bounded timeout (e.g. `500 ms`–`1 s`, well inside `main.rs`'s `SHUTDOWN = 5s` budget).
     5. **Coordinate with `/quest/m3/rmw-zenoh-adapter.md`:** if PR `#61`'s `graph::Writer` (`rs/moq-ros/src/graph.rs`) has already landed, expose a `Writer::wait_for_ack(&self, timeout: Duration)` seam on `graph::Writer` (guarded bounded DDS acknowledgment wait for `Writer::Dds`; immediate no-op for `Writer::Zenoh`).
4. **Verification (`rs/moq-ros-dds` and `rs/moq-ros`):**
   - Unit-test `LiveCommandBridge::shutdown` for both active-lease revocation (`estop == true`, `emitted_zero_twist == true`, `lease_epoch` bumped, `owner == 0`) and idle no-op (`emitted_zero_twist == false`, state unchanged).
   - Add regression tests covering:
     1. Active lease + signal (`SIGINT`/`SIGTERM`) stop emits one zero `Twist` to `/cmd_vel` and cancels active RPC actions.
     2. Active lease + relay disconnect (`connection.closed()`) or loop error emits one zero `Twist`.
     3. No-lease stop emits no `Twist` and exits immediately.
     4. Missing local `/cmd_vel` reader does not block shutdown.
     5. Unacknowledged `/cmd_vel` reader hits the bounded timeout and exits cleanly within budget.
     6. `/cmd_vel` publish failure logs and still exits cleanly.
   - Confirm `up_exits_cleanly_when_it_is_stopped` still passes and run `nix develop --command just ci`.

## Related

- [Native rmw_zenoh local-graph adapter](/quest/m3/rmw-zenoh-adapter.md) - wraps `cmd_writer` in `graph::Writer`; coordinate a `Writer::wait_for_ack(timeout)` seam if it lands first

## Closes

- [#64](https://github.com/moq-dev/robots/issues/64)

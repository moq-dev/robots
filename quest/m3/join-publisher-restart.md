# [M] Survive robot publisher restarts in moq-ros join

## Goal

Keep `moq-ros join` alive across robot publisher (`moq-ros up`) restarts and startup ordering races by following the ROS broadcast per generation (`consumer.follow(...)`) and atomically resetting lease state, RPC proxies, media tasks, and topic forwarders on every generation transition, while preserving clean EOF (`Ok(None)`) transition to `bag::Playback`, single-active join proxy election, and clean exit on relay disconnect or shutdown signal.

Non-goals: reconnecting the relay QUIC/TCP transport session after `connection.closed()` (separate `[L]` transport layer), changing `rattle/` crates or wire formats, modifying `moq-ros up` or `moq-ros replay` wire semantics, or adding new CLI flags.

## Plan

Decided 2027-01-01 with the maintainer (`/quest-import` triage of `#58`):

- **Follow the ROS broadcast per generation in `moq-ros join` using `consumer.follow(...)` (waiting on startup like `moq-ros foxglove`), sequenced after `/quest/m3/rmw-zenoh-adapter.md`.** ✅ Pure IO-shell change in `rs/moq-ros` that keeps the local DDS/Zenoh participant and relay connection alive across robot restarts, atomically resets all per-generation state so stale tasks cannot leak old data or lease epochs, preserves finite `bag::Playback` EOF semantics, and avoids a large merge conflict with PR `#61`'s `graph::Graph` refactor of `Command::Join` (rejected: fail-fast startup when the robot is not yet online; expanding scope to full relay QUIC/TCP reconnect; closing `#58` to rely on an external process supervisor; hand-rolling retry backoff around one-shot `consumer.request(...)`).

Implementation guidance:

1. **Follow the ROS broadcast across generations (`rs/moq-ros/src/lib.rs:4050-4386`):**
   - Replace one-shot `consumer.request(moq_ros_dds::ros_bridge::broadcast_path(b""), None)` (`L4071-4076`) with `consumer.follow(moq_ros_dds::ros_bridge::broadcast_path(b""), None)`, matching `moq-ros foxglove` (`rs/moq-ros/src/foxglove.rs:156-206`) and `consume_command_path` (`rs/moq-ros/src/lib.rs:3104`).
   - Keep the local graph participant (`rtps` / `graph::Graph`), publisher, bridge marker writer, `rpc_transport`, and relay `connection` alive across generations.
   - Wait cleanly on startup when the robot broadcast is not yet online (logging waiting/online transitions like `foxglove.rs:166-190`), while selecting on `cli::shutdown_signal()` and `connection.closed()` so Ctrl-C/SIGTERM or relay disconnect exits immediately even while waiting for a robot.
2. **Drive an inner per-generation `join_broadcast(...)` loop with atomic teardown:**
   - Extract the per-generation body (`catalog_reader`, `lease_reader`, `replay`/`mode` watch channel, `topic_tasks`, `media_tasks`, `Proxies`, `ended`, `volatile`, `cameras`, `skipped_topics`) into a dedicated helper (`join_broadcast(...)`).
   - **Initial lease gate:** await the new generation's first `ros/lease` snapshot (`L4133-4139`) inside a `tokio::select!` alongside `shutdown`, `connection.closed()`, and `following.available()`. Validate `parse_rpc_lease(initial.value)` and seed `proxies.lease(...)` before applying any catalog snapshot or spawning topic/media/proxy tasks.
   - **Generation transition triggers:**
     - `following.available()` returns `Ok(None)` (route withdrawn) or `Ok(Some(replacement))` (new broadcast identity announced — pass `replacement` directly into the next generation without dropping it).
     - `broadcast.track("catalog")` (`L4080`), `broadcast.track("lease")` (`L4092`), `broadcast.track(&track_name)` (`L4323`), `catalog_reader.next()`, or `lease_reader.next()` returns a recoverable route-loss / track-drop error classified via `moq_net::Error::retry()` (such as `StreamError::Unroutable`, `Error::Dropped`, `StreamError::Cancel`, `StreamError::GoingAway`, `Error::Closed` while `connection` remains open); fail closed and exit on `Retry::Never` protocol violations, malformed catalog/lease JSON, or `connection.closed()`.
     - Guard against tight retry loops if a broadcast handle errors immediately before `following.available()` changes by waiting for the next `following.available()` update or bounding retry cadence cleanly.
   - **Atomic teardown invariant:** before entering the next generation (or returning to the waiting state), abort **and await** every handle in `topic_tasks` and `media_tasks`, add an async `Proxies::shutdown(self)` (in `rs/moq-ros/src/rpc/proxy.rs:33-136`, since `Proxy::drop` currently only calls `task.abort()` without awaiting) so all proxy tasks finish disposing old DDS/Zenoh reply writers and stale `(broadcast_identity, lease_epoch)` state before the replacement generation constructs its `Proxies`, and discard `ended`, `volatile`, `cameras`, `skipped_topics`, and the `replay` watch channel. No generation-`N` task may remain running once generation `N+1` begins.
3. **Preserve finite recording clean EOF -> `bag::Playback` (`rs/moq-ros/src/lib.rs:4149-4161, 4358-4371`):**
   - Keep `catalog_done` and `lease_done` separate from route loss: when both `catalog_reader.next()` and `lease_reader.next()` return clean `Ok(None)` while the broadcast route remains available, transition to `bag::Playback` via `replay.send_replace(Some(bag::Playback::new(...)))` exactly as today.
   - Continue selecting on `following.available()`, `shutdown`, and `connection.closed()` during `bag::Playback` so route withdrawal, replacement, shutdown, or relay disconnect still tears down cleanly.
4. **Verification (`rs/moq-ros/tests/join.rs`):**
   - Extend `rs/moq-ros/tests/join.rs` (using its TCP MoQ origin + local DDS observer harness) with tests covering:
     1. **Robot publisher restart with new `broadcast_identity`:** drop the original ROS route and announce a replacement with a new `broadcast_identity` and fresh `lease_epoch`; verify `moq-ros join` stays alive, resets topics/proxies/lease atomically, and mirrors samples from the new generation with zero stale-generation leakage.
     2. **Startup before robot appears:** launch `moq-ros join` while no ROS broadcast is announced, then announce the broadcast and confirm topics and RPC proxies come online; also confirm `SIGTERM` while waiting exits cleanly.
     3. **Route flap and repeated restarts:** withdraw and re-announce the broadcast multiple times in sequence without exiting, deadlocking, or leaking tasks.
     4. **Single-active proxy re-election after restart:** verify active/standby `moq-ros join` processes maintain exactly one reply writer per service/action across a robot publisher restart.
     5. **Finite recording clean EOF (`bag::Playback`):** closing both `catalog` and `lease` with `Ok(None)` still transitions to `bag::Playback` and delivers recorded samples without resetting.
     6. **Relay disconnect (`connection.closed()`):** dropping the relay connection still exits `moq-ros join` cleanly instead of hanging.
   - Run `nix develop --command just ci`.

## Required

- [Native rmw_zenoh local-graph adapter](/quest/m3/rmw-zenoh-adapter.md) - refactors `Command::Join` in `rs/moq-ros/src/lib.rs` onto `graph::Graph` for DDS and `rmw_zenoh`

## Closes

- [#58](https://github.com/moq-dev/robots/issues/58)

# [M] Bridge local-to-remote topic publications and leased /cmd_vel in moq-ros join

## Goal

Add opt-in local-to-remote publishing to `moq-ros join` (`--allow-write` for allowlisted topics via `.ros/pub`, and `--allow-teleop --command-path <path>` for leased `/cmd_vel` datagrams) so stock ROS 2 operator tools—RViz (`2D Goal Pose`, `2D Pose Estimate`), Nav2, and local joystick/teleop nodes—can drive and command a remote robot natively through the joined ROS graph without custom Rust clients.

Non-goals: enabling writes by default (must remain read-only unless `--allow-write` or `--allow-teleop` is explicitly passed), bypassing the robot's `publish_topics` allowlist, adding acknowledged `TopicPublish` to `rmw_zenoh` (handled by clear error surfacing until Zenoh supports reader acks), or changing `rattle/` crates or wire schemas.

## Plan

Decided 2027-01-01 with the maintainer (`/quest-plan` vision audit):

- **Mirror `moq-ros foxglove` and `moq-ros mcp`'s opt-in safety flags (`--allow-write`, `--allow-teleop --command-path <path>`) on `moq-ros join`, routing allowlisted topics through `.ros/pub` and `/cmd_vel` through leased `.ros/cmd/.../cmd_vel` with bridge-marker loop prevention.** ✅ Completes `VISION.md`'s bidirectional `moq-ros join` architecture, enables stock RViz and local ROS joystick teleop out of the box, and lets [`bench/`](/bench/README.md) retire `examples/bench_operator.rs` so `moq-ros` crosses the same local DDS hop as LiveKit and Zenoh (rejected: leaving `join` one-way for topics forever; forwarding arbitrary non-allowlisted local topics; enabling teleop without explicit opt-in flags).

Implementation guidance:

1. **Extend `Command::Join` CLI flags (`rs/moq-ros/src/lib.rs`):**
   - Add opt-in `--allow-write`, `--allow-teleop` (implies `--allow-write`), and `--command-path <path>` (required with `--allow-teleop`, matching `foxglove` and `mcp`), defaulting to read-only.
   - Reject `--allow-write` / `--allow-teleop` cleanly when connected to a read-only `replay` broadcast.
2. **Multi-bridge loop prevention (`rs/moq-ros/src/graph.rs`, `rs/moq-ros/src/lib.rs`):**
   - Today `Command::Join` opens its local graph with `up = false` (`rs/moq-ros/src/lib.rs`), so it has no bridge-marker reader, `discovery.ignored` stays empty, and `Reader::take` filters only `join`'s own participant GUID—which would let a second `moq-ros join` process in the same DDS domain read the first `join`'s mirrored `/cmd_vel` or allowlisted topics and replay robot motion back to the robot.
   - When `--allow-write` or `--allow-teleop` is enabled on `join`, open the DDS bridge-marker reader (matching `up` and `merge_discovered_rpc_catalog`), continuously drain `graph.observe(&mut discovery)` so `discovery.ignored` tracks **every** participant publishing the bridge marker topic in the domain, and filter writers from **all** bridge participants—not only `join`'s own—before reading or claiming a lease (Zenoh already drops every bridge endpoint in `Inbox::push`).
3. **Allowlisted local-to-remote topic forwarding (`--allow-write`):**
   - For each remote catalog topic marked `publishable: true` (excluding `/cmd_vel` and `geometry_msgs/msg/Twist`, which remain teleop-only), watch non-bridge local writers on `<prefix><topic>` via `graph::Graph`.
   - Subscribe locally only when a non-bridge local writer exists (zero idle overhead), and forward raw CDR samples to the robot over `RpcKind::TopicPublish` (`.ros/pub`) using the active `(broadcast_identity, lease_epoch)` fence.
   - Enforce **at most one in-flight `TopicPublish` call per topic** (matching the robot's single-slot `slot.try_lock()` contract in `rs/moq-ros/src/rpc/dispatch.rs` so overlapping calls never trip `Busy`). While a call is in flight for a topic, keep only the **newest** pending sample (overwriting any superseded unsent sample for both volatile and transient-local topics) so high-rate publishers like 50 Hz `/joy` never accumulate stale backlogs.
   - Reset all local-to-remote forwarders atomically on `join_broadcast` generation transitions (introduced by `/quest/m3/join-publisher-restart.md`).
4. **Leased local `/cmd_vel` bridging (`--allow-teleop`):**
   - Subscribe to local `<prefix>/cmd_vel` (`geometry_msgs/msg/Twist`), ignoring **every** bridge participant's writers (both own and sibling `moq-ros join`/`up` instances).
   - Lazily open a per-claim `grant_id`-fenced teleop lease on `--command-path` (using `/quest/m1/fenced-lease-release.md`'s lease protocol) when a non-bridge local publisher sends `Twist` samples, stream raw CDR `cmd_vel` datagrams to the robot while the lease is active, and maintain heartbeats while local commands arrive.
   - Release the lease cleanly (with `grant_id`) when local `/cmd_vel` goes idle past a bounded dead-man window, the local publisher disappears, the robot restarts, or `moq-ros join` shuts down.
5. **Verification:**
   - Add end-to-end integration tests in `rs/moq-ros/tests/join.rs` covering:
     1. Default `moq-ros join` (no flags) ignores local writes on publishable topics and `/cmd_vel`.
     2. `moq-ros join --allow-write` forwards local samples on an allowlisted topic to `moq-ros up` with at most one in-flight `.ros/pub` call per topic (newest-wins coalescing under slow RTT), without creating an echo loop when the same topic is mirrored back, and never forwards non-allowlisted topics.
     3. `moq-ros join --allow-teleop --command-path ...` acquires the lease on local `/cmd_vel` publication, forwards `Twist` datagrams to the robot's `/cmd_vel`, and releases the lease cleanly on publisher drop, idle timeout, robot restart, or `join` shutdown.
     4. **Two-`join` same-DDS-domain loop test:** run two `moq-ros join` instances in the same DDS domain (default prefix `/`), with the second passing `--allow-teleop --command-path ...`, while the robot publishes `/cmd_vel` and an allowlisted topic; verify the second `join` ignores the first `join`'s mirrored writers and neither claims the lease nor replays `/cmd_vel` or the allowlisted topic back to the robot.
   - Run `nix develop --command just ci`.

## Required

- [Fence teleop lease releases by per-claim grant ID](/quest/m1/fenced-lease-release.md) - defines the per-claim `grant_id` lease claim/heartbeat/release contract that `join --allow-teleop` must use

## Related

- [Re-run x86_64 transport benchmark post-#56 and add browser fan-out](/quest/m3/livekit-benchmark.md) - can replace `examples/bench_operator.rs` once `join --allow-teleop` lands

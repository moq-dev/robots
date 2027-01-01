# [XS] Remove raw ROS topic bandwidth reservations

## Goal

Remove raw ROS topic bandwidth reservations from `moq_net::bandwidth::Allocator` so idle or media-only topics never inflate uplink probing targets or wake adaptive media encoders every second, relying on MoQ track priorities and `kongest` congestion control instead.

Non-goals: changing adaptive `moq-video` / `moq-audio` allocator wiring, changing `rattle/ros_bridge` track priorities, or adding demand-gated telemetry reservations before `/quest/m3/livekit-benchmark.md` Scenario 2 measures whether priority-`>= 60` telemetry causes video GOP shedding.

## Plan

Decided 2026-12-31 with the maintainer (`/quest-import` triage of `#26`):

- **Delete raw ROS topic reservations from `connection.allocator()` and rely on MoQ track priorities plus `kongest`.** `moq_net::bandwidth::Registry::target()` sums every live `Reservation` regardless of track demand, so 30 idle topics at `ROS_TELEMETRY_INITIAL_BPS` (200 kbps) inflate the uplink probe target to 6 Mbps with zero viewers—violating `VISION.md`'s "Zero subscribers = zero uplink". Updating each reservation every 1 s from observed output rate also bumps `registry.generation`, waking adaptive media encoders every second even when only `.hang` media is wanted (`raw_wanted == false && media_wanted == true`). Meanwhile `Plan::divide` serves strict priority tiers where `PointCloud` (priority `20` in `rattle/ros_bridge/src/qos.rt`) sits below video (priority `60` in `hang`), so reserving for point clouds cannot protect video anyway. Revisit priority-`>= 60` telemetry reservations only if `/quest/m3/livekit-benchmark.md` Scenario 2 measures video GOP shedding (rejected: demand-gated `Option<Reservation>` for watched `priority >= 60` topics; demand-gated reservations for all watched topics).

Implementation guidance:

1. **Remove per-topic reservations (`rs/moq-ros/src/lib.rs`):**
   - Delete `LiveTopic.reservation`, `LiveTopic.reservation_window_started_micros`, `LiveTopic.reservation_window_bytes`, `ROS_TELEMETRY_INITIAL_BPS`, and `ROS_TELEMETRY_CEILING_BPS`.
   - Remove the `shared_allocator.reserve(...)` call on topic discovery and the 1 s observed-rate `live.reservation.update(...)` window in the sample ingest loop.
2. **Keep adaptive media wired to `shared_allocator`:**
   - Preserve `connection.allocator()` wiring for direct camera capture (`moq_video::encode::Capture::bandwidth`), `RawVideoProducer`, `OpusAudioProducer`, and `.hang` catalog `Config::with_bandwidth(...)`.
3. **Verification:**
   - Add a regression test in `rs/moq-ros` using `moq_net::bandwidth::Allocator::new(producer.consume())` proving that `producer.demand().wanted()` stays `false` when raw ROS topics are discovered with 0 subscribers and while only raw ROS topics are active (since `Allocator::target()` is `pub(crate)` in `moq-net` 0.22.6 and only a held `Reservation` creates demand on the estimate), and that a peer video-priority `Reservation` on the same allocator receives its full slice without spurious `poll_changed` wakes while raw ROS topics publish.
   - Run `cargo clippy --locked --workspace --all-targets -- -D warnings` and `cargo test --locked --workspace`.

## Required

- [Hardware video and audio bridge (moq-video and moq-audio)](/quest/m1/hardware-video-bridge.md) - introduces the per-topic `Allocator` reservations in `rs/moq-ros/src/lib.rs`

## Closes

- [#26](https://github.com/moq-dev/robots/issues/26)

## Related

- [Head-to-head bufferbloat and fan-out benchmark vs LiveKit and Zenoh](/quest/m3/livekit-benchmark.md) - Scenario 1 verifies zero idle uplink and Scenario 2 measures whether priority `>= 60` telemetry ever causes video shedding

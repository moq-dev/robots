# [M] Make moq-ros up event-driven for commands, announcements, and local graph samples

## Goal

Remove the fixed 20 ms poll sleep in `moq-ros up` (`run_up` and `consume_command_path`) so teleop `/cmd_vel` datagrams, E-stop/lease transitions, command-route announcements, and active local DDS/Zenoh topic samples are forwarded immediately on arrival—eliminating the +10 ms self-inflicted p50 `/cmd_vel` latency penalty and 12× idle CPU overhead over Zenoh measured in [`bench/RESULTS.md`](/bench/RESULTS.md).

Non-goals: changing wire formats, `rattle/` crates, `ros/catalog` schemas, or adding `Connection::monitor()` relay-restart handling (tracked in `/quest/m3/relay-restart-resilience.md`).

## Plan

Decided 2027-01-01 with the maintainer (`/quest-plan` vision audit):

- **Replace `run_up`'s 20 ms sleep loop with an event-driven `tokio::select!` for commands, announcements, lease expiry timers, and active local topic readers.** ✅ `bench/RESULTS.md` measured `moq-ros` `/cmd_vel` at 32 / 41 / 43 ms vs LiveKit 21 / 22 / 23 ms and Zenoh 20 / 21 / 22 ms (+10 ms median = half of the 20 ms sleep at `rs/moq-ros/src/lib.rs:3985`) and 1.2% idle CPU vs Zenoh's 0.1% because `run_up` wakes 50 times/second even at 0 subscribers (rejected: shrinking the sleep interval to 1–2 ms, which would worsen idle CPU while still polling).

Implementation guidance:

1. **Drive commands, announcements, demand, queued publishes, and lease deadlines directly in `run_up`'s `tokio::select!` (`rs/moq-ros/src/lib.rs`):**
   - Select directly on `command_rx.recv()`, `command_done_rx.recv()`, `announcements.next()`, topic/media demand changes (`track.demand().wanted_changed()` and media ingress demand), queued publish-writer match/expiry events (if legacy `.ros/cmd` publishes are still present when this quest lands), `workers.join_next()`, `connection.closed()`, and an exact sleep-until timer computed from the active lease's next TTL deadline (disabled when `command_bridge.lease().owner == 0`), instead of draining `try_recv()` / `try_next()` once per 20 ms sleep.
   - Apply accepted `CommandKind::Twist` and `Estop` transitions immediately on receipt so `/cmd_vel` and E-stop never wait behind discovery or topic polling.
2. **Eliminate busy-wait 20 ms sleeps in command route watchers (`rs/moq-ros/src/lib.rs`):**
   - Replace the 20 ms lookup/poll loops in `consume_command_path` and `consume_cmd_vel_track` with event-driven awaits on track/datagram availability and broadcast closure.
3. **Make active topic readers event-driven across both DDS and Zenoh while preserving latched readers (`rs/moq-ros/src/graph.rs`, `rs/moq-ros/src/lib.rs`):**
   - Keep zero local readers open for **volatile** topics that have no raw track demand, no media ingress demand, and no `--ring` demand (preserving `VISION.md`'s zero-subscriber invariant), while **explicitly preserving** always-open local readers for `transient_local` latched topics (`/tf_static`, `/map`, etc., matching the existing `!raw_wanted && !media_wanted && !transient_local` exception and `rs/moq-ros/tests/mcp.rs`).
   - Open volatile topic readers immediately upon `track.demand().wanted_changed()` (or media demand) so a viewer's first subscription never waits for the coarse discovery timer.
   - Expose an async sample readiness / `next_sample(&mut self)` interface on `graph::Reader` (using RustDDS `async_sample_stream()` for `Reader::Dds` and an async channel/notify on `Reader::Zenoh`), driven by per-active-topic tasks or a `FuturesUnordered` / `JoinSet`.
   - Keep local graph discovery (`graph.observe` + `graph.discover` + catalog diffing) on a coarse, bounded timer (e.g. 250 ms, or DDS/Zenoh discovery events where available) so an idle robot wakes at most a few times per second instead of 50 Hz.
4. **Verification:**
   - Add deterministic tests in `rs/moq-ros` verifying:
     1. A `/cmd_vel` datagram or E-stop command reaches the local `/cmd_vel` writer promptly (well under 10 ms locally, without waiting for any 20 ms discovery tick).
     2. A viewer's first subscription to a volatile topic opens the local DDS/Zenoh reader and forwards samples promptly without waiting for the 250 ms discovery interval, and a first publish (if legacy queued publishes remain) does not wait on the discovery timer.
     3. With zero subscribers and no `--ring`, volatile topics keep zero open local readers and lease timers remain idle when unowned, while `transient_local` latched topics (`/tf_static`) stay matched and retain samples for late viewers (`rs/moq-ros/tests/mcp.rs` continues to pass).
     4. Active lease TTL expiry still fires accurately on schedule and emits zero `Twist`.
   - Run `nix develop --command just ci`.

## Related

- [Verify and harden moq-ros across live relay restarts](/quest/m3/relay-restart-resilience.md) - adds `Connection::monitor()` disconnect handling into `run_up`'s `tokio::select!`
- [Re-run x86_64 transport benchmark post-#56 and add browser fan-out](/quest/m3/livekit-benchmark.md) - measures the resulting `/cmd_vel` latency and idle CPU improvement

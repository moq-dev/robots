# [S] Survive group expiry and transient track errors in moq-ros join

## Goal

Make `moq-ros join`'s raw-topic forwarder survive per-group expiry/eviction without teardown or livelock, recover from transient track errors with bounded backoff while terminating cleanly on track end/session close/cancellation, and align topic subscriptions with ROS QoS.

Non-goals: changing `rattle/ros_bridge/src/qos.rt`, changing wire formats or JSON schemas, adding new CLI flags or runtime metrics/counters to `moq-ros join`, or editing the benchmark harness (benchmark re-verification is optional follow-up work once `/quest/m3/livekit-benchmark.md` lands).

## Plan

Decided 2026-12-31 (`/quest-import` triage of `#46`):

- **Keep raw-topic recovery in `rs/moq-ros/src/lib.rs` with explicit `moq_net::Error` classification, QoS-aware `Subscription`s, mid-group reader-detach polling, and catalog-scoped topic task lifecycles.** `forward_remote_topic` (`rs/moq-ros/src/lib.rs:2227-2280`) currently subscribes with `track.subscribe(None)` (`Start::LATEST`, `max = 0`, `Order::Descending`), propagates every `moq_net::Error` via `?` on `ordered.next_group()` (`L2259-2260`) and `group.read_frame().await` (`L2263`), only checks `has_local_reader` between groups (`L2258-2276`), and runs as a one-shot task gated by a permanent `seen_tracks` set (`L3851-3922`). Because `moq-ros up` publishes each volatile sample as its own group via `write_frame` (`L3591`), a single `moq_net::Error::Stream(moq_net::StreamError::Old)` from `group.read_frame().await` permanently kills topic forwarding, while `max = 0` nullifies `/pointcloud`'s 1000 ms publisher `max_age` (`rattle/ros_bridge/src/qos.rt:28`), causes 0 ms transfer livelock on congested links, and violates `RELIABLE` QoS ordering (rejected: `[XS]` one-liner ignoring `StreamError::Old` because it leaves `max = 0` livelock, `RELIABLE` ordering violation, fatal transient track errors, blind mid-`read_frame` detach, and no test seam; wrapping `forward_remote_topic` in `forward_with_retry` because `forward_with_retry` loops forever even on `Ok(())` and tears down the DDS writer/marker on every expired group; moving IO forwarding glue into `rattle/ros_bridge` because there is no WASM consumer; cross-retry `last_delivered_group` filtering and CLI counters because `moq_mux::Clock::new()` resets on publisher restart and `Ordered` already enforces ascending keys within a subscription; folding into `/quest/m3/livekit-benchmark.md` because this is a core `m1` runtime defect).

Implementation guidance:

1. **Extract a testable MoQ-to-sink forwarding core (`rs/moq-ros/src/lib.rs:2227-2280`):**
   - Split the MoQ subscription, error-handling, backoff, and frame-delivery loop out of `forward_remote_topic` into an internal helper taking `moq_net::track::Consumer`, the QoS-derived subscription parameters, a local-reader presence check, and a sample sink (keeping RustDDS topic/writer creation and `announce_bridge_writer` in the outer shell).
   - This enables fast, deterministic async tests directly against `moq_net::track::Producer`/`Consumer` without RustDDS 50 s participant leases.
2. **Classify `moq_net::Error` using `error.retry()` (matching `run_echo` at `rs/moq-ros/src/cli/mod.rs:978-999` and `run_hz` at `L1058-1084` for per-group loss):**
   - **Per-group loss** (`Error::Stream(StreamError::Old | StreamError::Evicted | StreamError::DeliveryTimeout | StreamError::TooFarBehind) | Error::Lagged`): check this first; on `group.read_frame()`, `break` out of the frame loop and continue reading from the same `Ordered` reader and DDS writer with zero backoff and zero writer teardown (`Ordered` guarantees strictly ascending keys within a subscription); on `ordered.next_group()`, `continue` defensively.
   - **Clean track end** (`Ok(None)` from `ordered.next_group()`): return `Ok(())` and exit cleanly without spin-retrying.
   - **Recoverable track/route errors** from any of `subscribe`, `ordered.next_group()`, or `group.read_frame()`: classify via `moq_net::Error::retry()` (`moq-net 0.22.6`, `src/error.rs:507-525`)—retrying on `Retry::Same | Retry::Reroute` (which covers `Dropped`, `Closed`, `Transport`, `IdleTimeout`, `Session(_)`, `GoingAway`, and `StreamError::{Unroutable, Session(_), Internal, Cancel, GoingAway, ControlTimeout}`), plus `Error::Timeout` and `Error::Stream(StreamError::NotFound)` for transient track-registration races. Log rate-limited, sleep bounded exponential backoff (`100 ms..5 s`, reset to `100 ms` once a frame is delivered), and re-subscribe while local DDS readers still exist. Shutdown and `connection.closed()` already abort every topic task cleanly from the `Command::Join` loop (`rs/moq-ros/src/lib.rs:3945-3952`). Do **not** filter by `last_delivered_group` across re-subscribes because `moq-ros up` keys groups from `moq_mux::Clock::new()` (`rs/moq-ros/src/lib.rs:4019`), which resets on publisher restart.
   - **Fatal/terminal errors** (all remaining `Retry::Never` variants, such as `StreamError::Unauthorized`, `StreamError::MalformedTrack`, `StreamError::NotSupported`, and `Error::ProtocolViolation`): return `Err` and terminate cleanly (fail closed rather than spinning).
3. **Use QoS-aware `moq_net::track::Subscription` (`rs/moq-ros/src/lib.rs:2255`):**
   - **`reliable` or `transient_local` topics:** subscribe with `Start::Live { min: Some(Duration::ZERO), max: None }` and `Order::Ascending`, matching `command_subscription()` (`rs/moq-ros/src/lib.rs:1267-1275`) and `topic echo` (`rs/moq-ros/src/cli/mod.rs:957-963`); `moq-net` automatically clamps `max` to publisher `Info::max_age` if set.
   - **`best_effort` volatile topics:** subscribe with `Order::Descending` and `Start::Live { min: Some(Duration::ZERO), max: Some(budget) }` using a bounded non-zero staleness budget (e.g. `1 s` default fallback). After `track.subscribe(...)` returns, inspect the already-resolved `subscriber.info().max_age`: when `pub_max_age` is `Some(d)` and differs from the fallback (for example a larger configured `max_age_ms`), call `subscriber.update(...)` with `max: Some(d)` (which preserves the live join position in `moq-net 0.22.6`); when `pub_max_age <= 1 s` (such as `/pointcloud`'s 1000 ms at `rattle/ros_bridge/src/qos.rt:28`), `moq-net` already clamps to `pub_max_age` without an extra round-trip; when `pub_max_age` is `None` (such as `/imu`), the `1 s` fallback prevents both 0 ms transfer livelock and unbounded `Ordered` head-of-line waiting.
4. **Poll local-reader detach during `group.read_frame()`:**
   - Select on the reader-presence poll alongside `group.read_frame().await` as well as `ordered.next_group()`, so a stalled open group cannot hold upstream MoQ demand open after the last local DDS subscriber leaves.
5. **Align raw-topic task lifecycle with `media_tasks` (`rs/moq-ros/src/lib.rs:3726-3952`):**
   - Replace `tasks: Vec<JoinHandle<()>>` and permanent `seen_tracks: BTreeSet<String>` (`L3726-3727, 3851-3922`) with `topic_tasks: BTreeMap<String, tokio::task::JoinHandle<()>>` matching `media_tasks` (`L3728, 3749-3849`): retain only topics present in the latest `remote.topics` snapshot (aborting removed ones), drop finished handles so a topic that leaves and reappears in the catalog (or recovers after exit) can be cleanly re-spawned, and abort/await `topic_tasks` on shutdown (`L3945-3952`).
6. **Verification (`rs/moq-ros/src/lib.rs`):**
   - Add deterministic async regression tests against the extracted forwarding core covering:
     1. Expired first group, expired middle group, and consecutive `StreamError::Old` errors delivering subsequent groups in order with zero duplicates.
     2. Slow reader / cache eviction recovery (`StreamError::Evicted` / `Error::Lagged`).
     3. Best-effort overlapping group whose transfer exceeds the publish interval (no 0 ms livelock under the bounded staleness budget).
     4. Recoverable non-`Old` track errors (`error.retry() != Retry::Never`, including `StreamError::Cancel` and `Error::Dropped` from `group.read_frame()` or `ordered.next_group()`, plus `NotFound`/`Timeout`) re-subscribe with bounded backoff, including publisher restart emitting lower `moq_mux::Clock` group keys.
     5. Clean track end (`Ok(None)`) returning `Ok(())` without spin-retrying, and `Retry::Never` errors (`StreamError::Unauthorized`, `StreamError::MalformedTrack`, `Error::ProtocolViolation`) terminating cleanly.
     6. Task cancellation and local-reader detach (including mid-`read_frame()`) dropping upstream MoQ demand (`!track.demand().wanted()`).
   - Run `nix develop --command just ci`.

## Closes

- [#46](https://github.com/moq-dev/robots/issues/46)

## Related

- [Head-to-head bufferbloat and fan-out benchmark vs LiveKit and Zenoh](/quest/m3/livekit-benchmark.md) - Scenario 2 exercises high-rate `/imu`, `/odom`, and `/pointcloud` over a 4 → 1 Mbit/s bufferbloated link where this bug was reproduced

# [M] Re-run x86_64 transport benchmark post-#56 and add browser fan-out

## Goal

Replace the stale, contended pre-`#56` numbers in [`bench/RESULTS.md`](/bench/RESULTS.md) with a clean, serialized (`--jobs 1`, `n >= 3`) x86_64 measurement run after PR `#56`'s topic-expiry fix, harden `bench/analyze.py` and `bench/run.py`, and add headless browser viewers to the `fanout` scenario—decoupled from `aarch64` Jetson hardware so Linux x86_64 hosts can run it immediately.

Non-goals: Jetson Orin NX hardware-encode sampling (split into `/quest/m3/jetson-hardware-benchmark.md`), building a continuous CI benchmark runner, or benchmarking non-ROS transports.

## Plan

Decided 2027-01-01 with the maintainer (`/quest-plan` audit and vision audit):

- **Split x86_64 re-run + browser fan-out away from `aarch64` Jetson Orin NX measurements.** ✅ Removes the `aarch64` host lock that prevented x86_64 Linux hosts from replacing the invalidated pre-`#56` `bench/RESULTS.md` (which dropped 100% of `/pointcloud` and 100% of `/imu` at 4× BDP and ran 3 cells concurrently at `n = 1` on a busy host) while keeping Jetson hardware measurements tracked separately (rejected: keeping x86_64 and Jetson bundled in one `aarch64`-gated quest).

Implementation guidance:

1. **Fix `bench/analyze.py` and `bench/run.py` edge cases:**
   - Guard empty `in_window` in `analyze` (`bench/analyze.py`) so cells with no link samples inside `[start, end]` return `None` instead of raising `IndexError`/`ValueError`.
   - Fix `recovery_ms` in `bench/analyze.py` so trailing silence is not credited via a synthetic `(end_ns, 0.0)` point and require an interactive frame-rate floor rather than letting a 2.5 fps trickle qualify as recovered.
   - Handle cgroup v1 fallback / non-path `CgroupPath` in `Cell.cpu_seconds` (`bench/run.py`), and add pure-Python unit tests in `bench/test_bench.py` for `bench/node.py`'s `stamp_sequence`/`read_sequence` and the `analyze.py` edge cases.
2. **Add headless browser viewers (`fanout`):**
   - Add headless browser viewers to `fanout` at 1, 5, and 20 viewers inside the cloud namespace, reporting join-to-first-decoded-frame separately from ROS viewers.
   - Read the frame number from the decoded pixels, as `bench/node.py` does. Use `@moq/ros` for `moq-ros` and the LiveKit browser SDK for ROS Portal; record Zenoh as unsupported rather than substituting another gateway.
3. **Re-run all four x86_64 scenarios cleanly (`bench/RESULTS.md`):**
   - Run `idle-fleet`, `teleop-bufferbloat`, `fanout` (ROS + browser viewers), and `latched-video` serialized (`--jobs 1`, `n >= 3`) on a quiet Linux host against post-`#56` `moq-ros`, reporting median + spread (min/max or IQR across runs) and removing the staleness notice at the top of `bench/RESULTS.md`.
   - Disclose the H.264-passthrough vs LiveKit-JPEG-transcode asymmetry directly in `bench/RESULTS.md`'s `Latched state and H.264 offload` table (not only in `bench/README.md`), and note the `/cmd_vel` DDS-hop asymmetry of `bench_operator.rs` (or replace it once `/quest/m3/join-bidirectional-publish.md` lands).

## Related

- [Switch camera pixel conversion to kodecs and eliminate JPEG/RGB/JSON hot-path overhead](/quest/m1/camera-pipeline-kodecs-and-zero-copy.md) - attacks the 2× camera transcode CPU gap (`64.6%` vs `32.3%`) before refreshing `bench/RESULTS.md`
- [Eliminate bridge payload copies, blocking Zenoh calls, and startup double-hashing](/quest/m1/bridge-zero-copy-and-blocking-zenoh.md) - cuts `/cmd_vel` jitter, cold-start join time, and 10 MiB `/map` copy overhead before refreshing `bench/RESULTS.md`
- [Eliminate browser cockpit layout thrash and SDK main-thread buffer/hashing overhead](/quest/m2/cockpit-and-sdk-render-hotpath.md) - hardens the browser fan-out path exercised here
- [Jetson Orin NX hardware-encode numbers for the transport benchmark](/quest/m3/jetson-hardware-benchmark.md) - runs the `aarch64` Jetson Orin NX hardware measurements into the same `bench/RESULTS.md`
- [Bridge local-to-remote topic publications and leased /cmd_vel in moq-ros join](/quest/m3/join-bidirectional-publish.md) - lets `moq-ros` cross the same local DDS hop as LiveKit and Zenoh instead of `examples/bench_operator.rs`
- [RFC 10069 multipath bonding across Wi-Fi, 5G, and Starlink](/quest/m3/multipath-bonding.md) - adds a link-cutover scenario to the same harness

## Hosts

- linux - needs network namespaces, `tc`, and rootless Podman
- x86_64 - reproduces and replaces the x86_64 reference numbers in `bench/RESULTS.md`

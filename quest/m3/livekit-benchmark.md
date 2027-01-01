# [M] Re-run transport benchmark post-#56 and add browser fan-out + Jetson numbers

## Goal

Replace the stale, contended pre-`#56` numbers in [`bench/RESULTS.md`](/bench/RESULTS.md) with a clean, serialized (`--jobs 1`, `n >= 3`) measurement run after PR `#56`'s topic-expiry fix, harden `bench/analyze.py`, and finish the two missing benchmark dimensions: headless browser viewers in `fanout`, and real Jetson Orin NX hardware-encode measurements.

Non-goals: building a continuous CI benchmark runner or benchmarking non-ROS transports.

## Plan

Decided 2027-01-01 with the maintainer (`/quest-plan` audit):

- **Re-run `bench/RESULTS.md` post-`#56` serialized at `n >= 3`, fix `bench/analyze.py` edge cases, and keep Jetson scripts out of tree until tested on real Orin NX hardware.** ✅ The published `RESULTS.md` numbers (`896ad43b30c7`) dropped 100% of `/pointcloud` and 100% of `/imu` at 4× BDP—handing `moq-ros` video >1 Mbit/s of extra headroom—and ran 3 cells concurrently at `n = 1` on a busy host, contradicting `bench/README.md:14` (rejected: leaving stale numbers linked from `README.md`; keeping broken untested `bench/jetson.sh` + `bench/tegrastats.py` in-tree).

Implementation guidance:

1. **Fix `bench/analyze.py` and `bench/run.py` bugs:**
   - Guard empty `in_window` in `bench/analyze.py:113-114` so cells with no link samples inside `[start, end]` return `None` instead of raising `IndexError`/`ValueError`.
   - Fix `recovery_ms` (`bench/analyze.py:70`) so trailing silence is not credited via a synthetic `(end_ns, 0.0)` point and require a realistic interactive frame-rate floor rather than allowing a 2.5 fps trickle to qualify as recovered.
   - Support cgroup v1 fallback or handle non-path `CgroupPath` in `bench/run.py:293` (`cpu_seconds`), and add pure-Python unit tests in `bench/test_bench.py` for `bench/node.py`'s `stamp_sequence`/`read_sequence` and the new `analyze.py` edge cases.
2. **Re-run all four x86_64 scenarios cleanly (`bench/RESULTS.md`):**
   - Run `idle`, `teleop-bufferbloat`, `fanout`, and `latched-video` serialized (`--jobs 1`, `n >= 3`) on a quiet Linux host against post-`#56` `moq-ros`, reporting median + spread (min/max or IQR across runs) and removing the staleness notice added by `/quest/m0/delete-dead-scaffolding.md`.
   - Disclose the H.264-passthrough vs LiveKit-JPEG-transcode asymmetry directly in `bench/RESULTS.md`'s `Latched state and H.264 offload` table (not only in `bench/README.md:48`), and note the `/cmd_vel` DDS-hop asymmetry of `bench_operator.rs` (or replace `bench_operator.rs` once `join`/`topic pub` can drive `/cmd_vel` over local DDS).
3. **Browser viewers (`fanout`):**
   - Add headless browser viewers to `fanout` at 1, 5, and 20 viewers inside the cloud namespace, reporting join-to-first-decoded-frame separately from ROS viewers. Read the frame number from pixels as `bench/node.py` does. Use `@moq/ros` for `moq-ros` and the LiveKit browser SDK for ROS Portal; record Zenoh as unsupported rather than substituting another gateway.
4. **Jetson Orin NX hardware numbers:**
   - Re-introduce a tested `just bench-jetson` + `tegrastats` recorder (properly stopping `tegrastats` and tolerating truncated final JSONL lines before summarizing, unlike the removed PR `#44` scripts), run on a real Jetson Orin NX verifying NVENC utilization via `tegrastats`, and add idle, transcode, and H.264 passthrough numbers to `bench/RESULTS.md`.

## Related

- [Delete dead scaffolding, unused configs, and untested Jetson scripts](/quest/m0/delete-dead-scaffolding.md) - removes the broken untested PR `#44` Jetson scripts and banners `bench/RESULTS.md` stale until this quest runs
- [RFC 10069 multipath bonding across Wi-Fi, 5G, and Starlink](/quest/m3/multipath-bonding.md) - adds a link-cutover scenario to the same harness

## Hosts

- linux - needs network namespaces, `tc`, and rootless Podman
- aarch64 - the hardware numbers need a Jetson Orin NX

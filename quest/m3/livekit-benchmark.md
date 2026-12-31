# [M] Head-to-head bufferbloat and fan-out benchmark vs LiveKit and Zenoh

## Goal

Build a reproducible, open benchmark harness (`bench/`) comparing `moq-ros` head-to-head against `livekit/ros-portal` and `zenoh-bridge-ros2dds` under realistic cellular/Starlink bufferbloat, multi-viewer fan-out, idle-robot uptime, large latched topics, and hardware video workloads—publishing repeatable methodology and measured numbers that prove MoQ's advantages mechanically.

Non-goals: hand-wavy synthetic microbenchmarks without real ROS 2 graphs, or running benchmark harnesses inside PR/merge-queue fast gates (benchmarks run on demand and on scheduled/manual hardware runs).

## Plan

- **Reproducible test scenarios (`bench/`):**
  - Network impairment uses **bufferbloat** (not random loss), matching `moq-dev/moq`'s benchmark methodology: `moq-shaper` / Linux `tc` drop-tail queues (e.g. 4 → 1 Mbit/s bandwidth step, 40 ms base RTT, 4×–16× BDP queue), sweeping both bandwidth and viewer count.
  - **Scenario 1 — Idle fleet cost:** 1 robot advertising 30 ROS topics + 2 HD cameras with 0 viewers for 5 minutes → measure robot uplink bytes/sec and CPU/GPU utilization (`moq-ros`: ~0 bps / 0% encode vs push baselines).
  - **Scenario 2 — Teleop under video saturation + bufferbloat:** 720p30 camera + 50 Hz `/imu` + 20 Hz `/odom` + 5 Hz point cloud + 20 Hz `/cmd_vel` commands over the impaired 4 → 1 Mbit/s bufferbloated link → measure `/cmd_vel` p50/p95/p99 glass-to-glass latency, camera p50/p95/p99 frame delay, and recovery time after the bandwidth drop.
  - **Scenario 3 — Multi-viewer fan-out:** 1 robot watched simultaneously by 1, 5, and 20 viewers (browser + remote ROS) → measure robot uplink bandwidth scaling (1× relay fan-out) and viewer join-to-first-frame time.
  - **Scenario 4 — Latched state & offloaded SLAM video:** 10 MiB `/map` + `/robot_description` late-joiner delivery (where LiveKit's 15 KiB RPC limit fails) and compressed H.264 camera passthrough CPU cost on ARM64 / Jetson Orin NX (comparing zero-copy passthrough vs LiveKit's decode → JPEG Q90 → decode pipeline).
- **Reproducibility & outputs:**
  - Containerized local runner (`just bench-ros`) spinning up identical ROS 2 Jazzy publishers, `moq-relay` + `moq-ros`, LiveKit server + `livekit/ros-portal`, and `zenohd` + `zenoh-bridge-ros2dds` behind the same impairment namespace, emitting structured JSON + Markdown tables with exact versions, host specs, and seeds.
  - Separate Jetson Orin NX hardware benchmark recipe (`just bench-jetson`) recording NVENC/VIC utilization, watts, and frame latency.
- **Verification:** smoke mode (`just bench-ros --smoke`, short 10 s run) validates the harness end-to-end on Linux without requiring a GPU.

## Required

- [Pure-Rust RTPS/DDS bridge and zero-config CLI (moq-ros up and join)](/quest/m1/dds-rtps-bridge.md) - provides the `moq-ros` bridge under test
- [Hardware video and audio bridge (moq-video and moq-audio)](/quest/m1/hardware-video-bridge.md) - provides camera and image-topic paths under test

## Related

- [Native rmw_zenoh local-graph adapter](/quest/m3/rmw-zenoh-adapter.md) - optional additional benchmark leg comparing `moq-ros --rmw zenoh`
- [RFC 10069 multipath bonding across Wi-Fi, 5G, and Starlink](/quest/m3/multipath-bonding.md) - follow-up benchmark axis for link handoff

## Hosts

- linux - requires Linux network namespaces (`tc`/shaper) and container runtime for head-to-head runs

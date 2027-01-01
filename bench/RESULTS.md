# Results

> [!WARNING]
> **The `teleop-bufferbloat` numbers are stale.** They predate the topic expiry fix in https://github.com/moq-dev/robots/pull/56, when `moq-ros` stopped forwarding a topic after one expired sample and its video got the freed bandwidth. Each cell also ran once (`n = 1`) with three cells running at a time. A serialized re-run is tracked in [/quest/m3/livekit-benchmark.md](/quest/m3/livekit-benchmark.md).

Measured 2027-01-01 (UTC) with the harness at `896ad43b30c7`, seed `424242`. [README.md](README.md) explains each measurement and its limits.

- Each cell ran once, so treat small differences as noise.
- Idle, teleop and latched cells ran three at a time, and fan-out ran alone. The host is shared. Its load average was 3.6, 1.7, 3.8 on 32 CPUs as the three batches started.
- All encoding was in software.

## What stands out

- **Idle.** `moq-ros` and Zenoh send almost nothing without a viewer. ROS Portal averaged 778 kbit/s.
- **Teleop video.** After the drop to 1 Mbit/s, `moq-ros` recovered in under six seconds at both queue depths with a median camera delay under 100 ms, delivering 40% to 47% of frames. ROS Portal recovered in 6.4 seconds with the shallow queue and never with the deep one, delivering 29%. Zenoh forwards JPEG untouched, which never fits this link.
- **Teleop telemetry.** `moq-ros` delivered none of `/pointcloud` after the drop at either depth. With the shallow queue it also delivered none of `/imu` for the whole run, even before the drop. Both other legs kept a trickle going. `moq-ros join` stops forwarding a topic once one sample expires, tracked in https://github.com/moq-dev/robots/issues/46. Losing the point cloud also freed over 1 Mbit/s for its own video, so the recovery above may get slower once that is fixed.
- **Commands.** Every leg delivered every `/cmd_vel`, and p50 did not move with the drop. `moq-ros` is about 10 ms slower than the others throughout.
- **Fan-out.** Every leg sends one copy uplink, so none grows with viewers. `moq-ros` shows a first picture soonest.
- **Latched state.** `moq-ros` delivered the 10 MiB map to a late viewer in 2.1 seconds and Zenoh in 5.0. ROS Portal delivered only `/tf_static`, because the others exceed its 15 KiB RPC limit.
- **CPU.** Zenoh costs the robot least, because it never transcodes. It also has the lowest H.264 passthrough delay. Transcoding the same camera costs `moq-ros` twice what it costs ROS Portal with one viewer (64.6% against 32.3% of a core) and 1.8 times with five (68.0% against 38.3%). With 20 viewers ROS Portal costs more (83.5% against 73.6%).

## Idle fleet cost

30 topics and two 720p30 cameras, no viewers.

| Leg | Link | Viewers | Uplink bytes/s | Uplink kbit/s | Robot bridge CPU | GPU |
| --- | --- | --- | --- | --- | --- | --- |
| moq-ros | 50 Mbit/s, 4× BDP | 0 | 54 | 0.4 | 1.2% | not exposed |
| livekit | 50 Mbit/s, 4× BDP | 0 | 97,277 | 778.2 | 14.3% | not exposed |
| zenoh | 50 Mbit/s, 4× BDP | 0 | 55 | 0.4 | 0.1% | not exposed |

## Teleop under bufferbloat

Delays are p50 / p95 / p99 ms with the share delivered. Recovery is the time until video stays under 400 ms.

| Leg | Link | Viewers | `/cmd_vel` before | Camera before | `/cmd_vel` after | Camera after | `/imu` p50 after | `/pointcloud` p50 after | Recovery ms | Queue drops |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| moq-ros | 4 → 1 Mbit/s, 4× BDP | 1 | 32 / 41 / 43 (100%) | 79 / 125 / 168 (100%) | 32 / 41 / 42 (100%) | 83 / 1,116 / 1,414 (40%) | n/a (0%) | n/a (0%) | 5,808 | 0 |
| livekit | 4 → 1 Mbit/s, 4× BDP | 1 | 21 / 22 / 23 (100%) | 140 / 184 / 330 (100%) | 21 / 23 / 24 (100%) | 587 / 1,353 / 1,977 (29%) | 515 (23%) | 874 (34%) | 6,363 | 95 |
| zenoh | 4 → 1 Mbit/s, 4× BDP | 1 | 20 / 21 / 22 (100%) | 1,234 / 1,421 / 4,173 (9%) | 20 / 22 / 22 (100%) | 4,884 / 6,252 / 6,252 (2%) | 4,159 (2%) | 4,070 (5%) | never | 32 |
| moq-ros | 4 → 1 Mbit/s, 16× BDP | 1 | 31 / 41 / 42 (100%) | 82 / 126 / 151 (100%) | 32 / 41 / 42 (100%) | 88 / 1,137 / 1,436 (47%) | 38 (87%) | n/a (0%) | 5,607 | 0 |
| livekit | 4 → 1 Mbit/s, 16× BDP | 1 | 21 / 22 / 24 (100%) | 187 / 272 / 532 (90%) | 21 / 22 / 24 (100%) | 2,427 / 4,642 / 5,030 (29%) | 2,265 (25%) | 2,602 (46%) | never | 189 |
| zenoh | 4 → 1 Mbit/s, 16× BDP | 1 | 20 / 21 / 22 (100%) | 4,225 / 10,157 / 15,293 (10%) | 21 / 80 / 156 (100%) | 17,246 / 19,623 / 19,629 (3%) | 16,210 (3%) | 14,873 (2%) | never | 99 |

## Viewer fan-out

All viewers join at once. Join time is p50 / max from viewer bridge start. Camera delay is p50 / p95 / p99 at the first viewer.

| Leg | Link | Viewers | Uplink kbit/s | Robot bridge CPU | First frame ms | Camera delay ms |
| --- | --- | --- | --- | --- | --- | --- |
| moq-ros | 50 Mbit/s, 4× BDP | 1 | 4,203.2 | 64.6% | 507 / 507 | 52 / 62 / 71 |
| livekit | 50 Mbit/s, 4× BDP | 1 | 3,894.0 | 32.3% | 1,122 / 1,122 | 58 / 77 / 122 |
| zenoh | 50 Mbit/s, 4× BDP | 1 | 36,651.3 | 0.7% | 3,226 / 3,226 | 49 / 50 / 51 |
| moq-ros | 50 Mbit/s, 4× BDP | 5 | 4,193.1 | 68.0% | 449 / 450 | 54 / 68 / 75 |
| livekit | 50 Mbit/s, 4× BDP | 5 | 3,899.6 | 38.3% | 1,181 / 3,874 | 90 / 103 / 178 |
| zenoh | 50 Mbit/s, 4× BDP | 5 | 36,639.6 | 0.9% | 3,252 / 3,253 | 50 / 54 / 59 |
| moq-ros | 50 Mbit/s, 4× BDP | 20 | 3,946.8 | 73.6% | 488 / 2,425 | 62 / 136 / 152 |
| livekit | 50 Mbit/s, 4× BDP | 20 | 3,650.7 | 83.5% | 1,270 / 3,343 | 124 / 153 / 250 |
| zenoh | 50 Mbit/s, 4× BDP | 20 | 36,663.1 | 1.5% | 3,234 / 3,249 | 54 / 63 / 66 |

## Latched state and H.264 offload

State is published once, before the viewer exists. Times count from viewer bridge start.

| Leg | Link | Viewers | 10 MiB `/map` ms | 64 KiB `/robot_description` ms | `/tf_static` ms | Robot bridge CPU | Viewer bridge CPU | Camera delay ms |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| moq-ros | 50 Mbit/s, 4× BDP | 1 | 2,137 | 1,192 | 462 | 2.1% | 2.5% | 35 / 45 / 62 |
| livekit | 50 Mbit/s, 4× BDP | 1 | never | never | 1,744 | 24.9% | 12.2% | 69 / 87 / 166 |
| zenoh | 50 Mbit/s, 4× BDP | 1 | 5,024 | 3,164 | 3,164 | 0.4% | 0.4% | 23 / 26 / 50 |

## Setup

AMD Ryzen 9 9950X 16-Core Processor, 32 CPUs, 60 GiB, Linux 7.3.10-300.fc45.x86_64 x86_64. 40 ms base RTT, TCP cubic.

| Component | Version |
| --- | --- |
| ROS image | `localhost/robots-bench:192958485974 5f9da8c09a633b5eeb8` |
| ROS image: iproute2 | `6.1.0-1ubuntu6.4` |
| ROS image: libx264-164 | `2:0.164.3108+git31e19f9-1` |
| ROS image: python3-av | `11.0.0-4build1` |
| ROS image: python3-pil | `10.2.0-1ubuntu1.5` |
| ROS image: ros-jazzy-fastrtps | `2.14.8-1noble.20261211.145336` |
| livekit-server | `livekit/livekit-server:v1.14.1@sha256:d5156d09b1053fd51a11d4cb568031185813044ea6a93a19363705fa270b1b3c` |
| moq-relay | `moqdev/moq-relay:0.22.6@sha256:44b75b094ae8013a38ff0c35bf30af5d3575d7bb1050296f91c8350fd306d2b8` |
| moq-ros | `moq-ros 0.1.0` |
| podman | `6.2.1` |
| ros-portal | `livekit/ros-portal:jazzy-v0.3.0@sha256:4c4caa52913c7a946489b93dfca1229f8c9cf1e8077de72328085ae1f9fad2be` |
| zenoh-bridge-ros2dds | `eclipse/zenoh-bridge-ros2dds:1.10.2@sha256:0183b7e83790a8c57a069743776c2d913041760eb19e64d8cc4fbf7374269034` |
| zenohd | `eclipse/zenoh:1.10.2@sha256:1885c59e7df9f38f73cc3ec0ba5b8efccb566b059a9ae3dd9c3095dcf760b86f` |

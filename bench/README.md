# ROS transport benchmark

Compares `moq-ros`, [LiveKit ROS Portal](https://github.com/livekit/ros-portal), and [`zenoh-bridge-ros2dds`](https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds) carrying the same ROS 2 Jazzy graph over the same bottleneck. Measured numbers are in [RESULTS.md](RESULTS.md).

```sh
nix develop --command just bench-ros --smoke    # about 100 s, validates the harness
nix develop --command just bench-ros            # about 45 min, every scenario at full length
nix develop --command just bench-ros --scenario teleop-bufferbloat --leg moq-ros --bdp 16
nix develop --command just bench-jetson         # on a Jetson Orin
```

It needs Linux, rootless Podman, and `tc`, and never asks for root. The first run builds a ROS image and pulls the other images by digest. Each run writes `report.md`, `results.json`, and a directory of raw event logs per cell to a temporary directory, or to `--output DIR`. It exits nonzero if any cell fails, and a failed cell reports its reason instead of numbers.

Smoke numbers are not results. Windows last ten seconds and four cells share the host.

## How it measures

Every cell gets three private network namespaces, and the link is the only way between the other two. DDS multicast cannot cross it, so nothing bypasses the queue.

```
robot                      link                      cloud
ROS graph + bridge  <-->  tc bottleneck  <-->  relay + viewer bridges + viewers
```

- **Link.** 20 ms of delay each way for a 40 ms base RTT. Both directions pass a token bucket with a drop-tail byte queue. There is no random loss. Queue depth is a multiple of the bandwidth-delay product at the starting rate, and it stays the same size when the rate steps down.
- **TCP.** CUBIC in every namespace, whatever the host runs. Only Zenoh carries its samples over TCP. LiveKit signalling also uses it.
- **Delay.** One host clock times both ends. Each camera frame has its number burned into the pixels, and the viewer reads it back after decoding. So camera delay covers encode, network, and decode on every leg, and does not trust any timestamp a bridge forwards.
- **Delivery.** Percentiles cover only samples that arrived, so each comes with the share delivered. Dropping late frames is often right for video, but it must be visible.
- **Draining.** Publishers stop with the window, then the harness waits until the queue is empty and nothing has arrived for five seconds. Samples stuck behind a long queue still count, and a leg still delivering after two minutes fails.
- **Uplink.** Bytes that left the bottleneck toward the cloud, including headers and acknowledgements.
- **CPU.** Cgroup time of the bridge container alone. 100% is one core.
- **Join.** From the instant a viewer's bridge process starts to its first decoded picture. The ROS subscriber is already waiting.
- **Recovery.** Time from the rate step until video stays under 400 ms, with no longer gap, for two seconds. 400 ms is the ITU-T G.114 limit for interactive use.

## Scenarios

| Scenario | Robot graph | Link |
| --- | --- | --- |
| `idle-fleet` | 30 topics, two 720p30 cameras, no viewers, 5 min | 50 Mbit/s |
| `teleop-bufferbloat` | 720p30 camera, `/imu` 50 Hz, `/odom` 20 Hz, 32 KiB `/pointcloud` 5 Hz, `/cmd_vel` 20 Hz | 4 → 1 Mbit/s, 4× and 16× BDP queue |
| `fanout` | 720p30 camera with 1, 5, and 20 viewers | 50 Mbit/s |
| `latched-video` | 10 MiB `/map`, 64 KiB `/robot_description`, `/tf_static`, H.264 camera | 50 Mbit/s |

Only teleop is meant to congest. The others measure what each leg asks for, so their link is wide enough not to decide the answer.

## Reading the comparison fairly

- Every leg runs its defaults. ROS Portal has no default that fits, so it gets the allowlist its documentation describes, with `latched: true` on the latched topics.
- The camera source is JPEG. `moq-ros` and ROS Portal transcode it to H.264. The Zenoh bridge forwards it untouched, which costs no CPU and about ten times the bandwidth.
- In `latched-video` the source is H.264 for `moq-ros` and Zenoh. ROS Portal accepts only raw or JPEG image topics, so it gets JPEG and transcodes.
- `/cmd_vel` travels from operator to robot, against the congested direction. It shows whether a full uplink delays control, not how a full downlink behaves.
- On the `moq-ros` leg, [`bench_operator`](../rs/moq-ros/examples/bench_operator.rs) publishes `/cmd_vel` under a lease, because `moq-ros join` does not carry it and `moq-ros topic pub` can only repeat one value. The other legs cross one more local DDS hop.
- Viewers are remote ROS graphs. Browser viewers are [not measured yet](/quest/m3/livekit-benchmark.md).
- `/map` holds random occupancy values, which barely compress. Real maps would arrive sooner on legs that compress.

## Jetson

`just bench-jetson` runs the idle fleet, one viewer of a transcoded camera, and H.264 passthrough while sampling `tegrastats`, then adds GPU, NVENC, NVDEC, VIC, and watts to the report for each cell. Containers get the hardware through an NVIDIA CDI spec. The `tegrastats` parser is unit tested, but the recipe has not yet run on a Jetson, so there are no published hardware numbers. Elsewhere the GPU column reads `not exposed`.

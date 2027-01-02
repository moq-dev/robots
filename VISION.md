# Vision

`moq-dev/robots` makes accessing, teleoperating, inspecting, and recording a ROS 2 robot over the internet effortless: **one static binary, zero YAML allowlists, zero WebRTC SFU overhead, and one proven Rattle core shared across robot, CLI, and browser.**

## North star

- **Zero subscribers = zero uplink, zero encode.** Pull-based `moq-lite` lets a robot advertise its entire ROS 2 graph and all onboard cameras without transmitting a single sensor or video byte until a viewer, recorder, or remote GPU subscribes. Demand flows lazily in both directions: `moq-ros join` mirrors remote topics into a local ROS graph without pulling WAN traffic until a local node (such as RViz) actually subscribes.
- **One static binary, zero ROS distro matrix.** Speak RTPS/DDS (and optionally `rmw_zenoh`) directly from Rust, read `.msg`/`.idl` schemas from `$AMENT_PREFIX_PATH` / `--msg-path` (deferring DDS XTypes dynamic type discovery until pulled by a real workload), and identify types by standard **RIHS01** hashes—never raw `.msg` comments. One binary works across ROS 2 Humble, Jazzy, Kilted, Lyrical, ARM64 Jetson, and macOS operator laptops with no `rclcpp`, `libwebrtc`, or GStreamer installation tax.
- **One proven Rattle core, zero hand-maintained mirrors.** Put ROS `.msg`/`.idl` schema parsing, RIHS01 type hashing, bidirectional CDR/XCDR ↔ JSON transcoding, and the ROS-over-MoQ QoS/teleop-lease state machine once in `#![never_panics]` `#![total]` Rattle (`rattle/`) compiled via [`snek`](https://github.com/kixel-ai/snek) to both Rust (`mir2rs`) and browser WASM (`snek js`). Robots transmit compact CDR once; ROS peers consume CDR zero-copy while browsers, CLIs, and cloud agents decode typed JSON off the exact same stream.
- **Local `kixel` daemon on the robot, zero lock-in everywhere.** Run [`kixel`](https://github.com/kixel-ai/kixel) (an embedded `moq-relay` + control client) locally on the robot for automatic LAN P2P peering, local black-box caching, mTLS/JWT lifecycle, and managed WAN uplinks—or point `moq-ros` directly at any self-hosted `moq-relay` or MoQ CDN. `moq-ros` speaks plain MoQ with no daemon-specific IPC.
- **Packets to pixels, built for real cellular and Starlink links.** Pair `moq-video` hardware encoding (V4L2, NVIDIA Jetson `libnvv4l2` VIC zero-copy, NVENC, VAAPI) and zero-copy H.264/H.265/AV1 passthrough with `kongest` KBR bufferbloat-resistant congestion control, track priorities (E-stop and `/cmd_vel` never starve behind video), and `kuic` RFC 10069 multipath bonding across Wi-Fi, 5G, and Starlink.
- **Live stream = flight recorder = cloud rosbag.** Keep bounded in-RAM history (`max_age`) for instant pre-incident rewind (`Start::Time`), stream raw CDR + `hang` video + schemas directly to object storage via `moq-archive` with zero transcoding, and export lossless Foxglove-ready `.mcap` files on demand.
- **Prove it with open numbers.** Ship reproducible bufferbloat, idle-uplink, fan-out, and hardware-encode benchmarks pitting `moq-ros` head-to-head against `livekit/ros-portal` and `zenoh-bridge-ros2dds`.

## Architecture pillars

- **Proven sans-IO core (`rattle/`):**
  - `ros_schema` provides the bounded `.msg`/`.srv`/`.action`/`.idl` parser, RIHS01 type hasher, and Draft 2020-12 JSON Schema generator.
  - `ros_catalog` validates `ros/catalog`, `schema/<RIHS01>` (`ros-type.v1`), `ros-command.v1` and `ros/lease` against `schemas/*.schema.json` with Rust/WASM golden parity fixtures.
  - `ros_cdr`: schema-driven bidirectional XCDR1/XCDR2 ↔ JSON codec with strict bounds and OOM-safe allocation caps.
  - `rtps`: sans-IO ROS 2 NoKey DDS wire codec, discovery, bounded fragmentation and reliable delivery. Native socket integration is separate.
  - `ros_bridge`: MRPC framing, DDS QoS → MoQ track policy (`RELIABLE`/`BEST_EFFORT`, native `TRANSIENT_LOCAL` latched retention, priority classes, stream vs datagram tracks), and deterministic teleop lease / dead-man E-stop state machine.
  - `ros_mcap` encodes and validates MCAP records and coordinates bounded sorted runs. Rust supplies scratch files and Zstandard compression.
  - `ros_bag_core` manages ring retention, read-through cache policy and the replay playhead. Rust owns the pool, object downloads and clocks.
- **Rust IO shell & CLI (`rs/`):**
  - Single static `moq-ros` binary consuming published `moq-dev/moq` crates (`moq-net`, `moq-tokio`, `moq-video`, `moq-audio`, `moq-archive`, `moq-json`, `moq-auth`), pure-Rust RTPS/DDS (auto-detecting FastDDS localhost SHM with a 1-line `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` hint), and optional `rmw_zenoh`.
  - Services and Actions over standard `moq-lite-07` (`moq-socket` unlisted hidden tracks) immediately, upgrading transparently to native `kixel-00` `Service::Stream` (`DIAL`) / `Service::Datagram` once `moq 0.23` and `kixel` `m1` land (`Service::MoqPush` deferred until pulled by a fleet workload).
- **Browser SDK, instant cockpit, and ecosystem (`js/`):**
  - `@moq/ros`: TypeScript + WASM SDK decoding live wire CDR streams, publishing prioritized commands, and invoking Services/Actions (`AbortSignal` → Action cancel).
  - `<moq-ros>` (`@moq/ros-cockpit`): zero-install embeddable cockpit (WebCodecs camera grid, topic tree/inspector/plotter, auto-generated Service/Action forms, gamepad teleop with dead-man E-stop, live↔DVR scrubber) compatible with `moq.dev` and `moq-dev/demos` embed contracts.
  - `moq-ros foxglove`: zero-config local Foxglove WebSocket (`foxglove.sdk.v1`) bridge for stock Foxglove Studio and Lichtblick with lazy per-panel MoQ subscriptions and hardware `CompressedVideo`.
  - `moq-ros mcp`: zero-config local MCP bridge (stdio and loopback Streamable HTTP) giving stock AI agents lazy `ros://` topic/camera inspection, on-demand `.hang` keyframe snapshots and `Start::Time` DVR rewind, and read-only-by-default actuation guarded by `(broadcast_identity, lease_epoch)` causal fencing.
- **Future pull-driven adapters (non-ROS robotics):**
  - Once ROS 2 ships end-to-end, thin adapters for **MAVLink** drones and **LeRobot** arms plug into the same MoQ broadcast, video, archive, and cockpit fabric only when pulled by a real workload.

## Anti-goals

- **No intra-robot RMW replacement in v1:** Keep local microsecond shared-memory IPC on DDS/Zenoh; `moq-ros` is the zero-config edge bridge for LAN/WAN/browser/cloud access, not an `rmw_moq` middleware.
- **No C++/distro build matrix or `libwebrtc`/GStreamer tax:** Never require per-distro `rclcpp` builds, `libwebrtc`, or hand-written GStreamer launch strings for standard cameras and ROS topics.
- **No business logic in relays:** Relays and local `kixel` daemons remain payload-agnostic caches and routers; all ROS schemas, CDR framing, and video codecs stay at the edges.
- **No simulator bloat:** Heavy 3D simulators (`fleet`, `stage`, `pointcloud`) stay in `moq-dev/demos`; `moq-dev/robots` tests against lightweight containerized ROS 2 graphs, synthetic fixtures, and real hardware.
- **No hand-maintained codec mirrors:** Never write parallel Rust and TypeScript CDR or `.msg` parsers; generate both from the proven `rattle/` crates.

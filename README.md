# robots

**ROS 2 and robotics over [Media over QUIC](https://moq.dev).** One static, distro-agnostic binary and one proven Rattle core replace WebRTC SFU portals, per-distro C++ bridges, YAML allowlists, and rosbridge with pull-based live pub/sub, hardware adaptive video, native latched topics, and zero-install browser tooling.

See [`VISION.md`](VISION.md) for the architecture and north star, [`quest/README.md`](quest/README.md) for the active roadmap, and [`AGENTS.md`](AGENTS.md) for contributor guidelines.

## Why MoQ for ROS 2?

- **Zero YAML, zero idle uplink:** MoQ is pull-based. `moq-ros up <url>` announces the entire local ROS 2 graph and sends **zero bytes** over cellular or Starlink until an operator, recorder, or cloud GPU subscribes. Relays merge N viewers into one robot uplink.
- **One static binary across ROS distros:** Pure-Rust RTPS/DDS (plus optional `rmw_zenoh`) reads `.msg`/`.idl` schemas from `$AMENT_PREFIX_PATH` and computes standard **RIHS01** type hashes—no `rclcpp`, no `libwebrtc`, no per-distro `.deb` matrix, and full Humble ↔ Jazzy ↔ Kilted ↔ Lyrical interop.
- **Send CDR once, decode JSON in the browser:** The shared CDR/XCDR codec, `.msg`/`.idl` schema parser, RIHS01 hasher, and bridge state machine live once in proven Rattle (`rattle/`) compiled via [`snek`](https://github.com/kixel-ai/snek) to both Rust (`mir2rs`) and browser WASM (`snek js`). Robots transmit compact CDR once; ROS nodes ingest CDR zero-copy while browsers and cloud agents decode typed JSON from the same stream.
- **Native latched topics of arbitrary size:** On `moq-lite`, the newest group never expires while live. `/tf_static`, `/robot_description`, and multi-megabyte `/map` occupancy grids work out of the box with no RPC payload cap.
- **Hardware adaptive video without GStreamer boilerplate:** Powered by `moq-video` (V4L2, Jetson `libnvv4l2` VIC zero-copy, NVENC, VAAPI) with on-demand encoding (closes the encoder at 0 viewers), KBR bufferbloat-resistant bitrate adaptation, and zero-copy H.264/H.265/AV1 passthrough.
- **Local LAN P2P + global CDN via `kixel` (or any MoQ relay):** Point `moq-ros` at a local [`kixel`](https://github.com/kixel-ai/kixel) daemon (`localhost`) for automatic LAN peering, local black-box caching, and managed WAN uplinks—or connect directly to any standalone `moq-relay` or MoQ CDN with zero lock-in.
- **Built-in flight recorder & MCAP:** Keep an in-RAM pre-incident ring buffer (`max_age`) for instant rewind, archive every camera and CDR track straight to S3 via `moq-archive`, and export Foxglove-ready `.mcap` files losslessly.

## Planned CLI & Packages

```sh
# On the robot (connects to local kixel daemon or any MoQ relay; no YAML required):
moq-ros up https://relay.example.com/fleet/bot-42

# From any laptop (no ROS 2 installation required):
moq-ros topic list https://relay.example.com/fleet/bot-42
moq-ros topic echo https://relay.example.com/fleet/bot-42 /imu/data_raw

# Lazily mount into a local ROS 2 graph for RViz or offloaded SLAM:
moq-ros join https://relay.example.com/fleet/bot-42 --prefix /bot42
```

- `rattle/` — proven `#![never_panics]` Rattle core (`ros_schema`, `ros_cdr`, `ros_bridge`) emitting Rust and browser WASM.
- `rs/` — Rust IO shell and static `moq-ros` CLI/bridge binary (`moq-net`, `moq-tokio`, `moq-video`, `moq-audio`, `moq-archive`, RTPS/DDS, Zenoh).
- `js/` — [`@moq/ros`](js/ros/README.md) TypeScript/WASM SDK and the planned `<moq-ros>` embeddable web cockpit.

## Benchmarks

[`bench/`](bench/README.md) runs `moq-ros`, LiveKit ROS Portal, and `zenoh-bridge-ros2dds` over the same bufferbloated link. See the [measured results](bench/RESULTS.md).

## License

Dual-licensed under [Apache License, Version 2.0](LICENSE-APACHE) or [MIT license](LICENSE-MIT), at your option.

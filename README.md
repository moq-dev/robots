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

## Install

Everything below is released together by a `vX.Y.Z` tag.

```sh
# Linux (x86_64, aarch64) and macOS (Apple silicon), into ~/.local/bin after checking the SHA-256:
curl -fsSL https://github.com/moq-dev/robots/releases/latest/download/install.sh | sh

# Nix:
nix run github:moq-dev/robots -- --help

# Docker or Podman, with the same image for every ROS 2 distro. Run it where ROS is sourced:
docker run --rm --init --network host -v /opt/ros:/opt/ros:ro -e AMENT_PREFIX_PATH -e ROS_DOMAIN_ID \
    ghcr.io/moq-dev/robots up https://relay.example.com/fleet/bot-42

# TypeScript:
npm install @moq/ros @moq/ros-cockpit
```

The Linux binary needs only glibc 2.31 or later (Ubuntu 20.04, JetPack 5), and links its C++ runtime statically. It loads Jetson `libnvv4l2`, NVENC, and VAAPI when a camera wants them, so the same file runs on a headless robot without any GPU library. A fully static binary couldn't load them. On an older glibc or on musl, such as Alpine, use the image, which has its own libc. It encodes video in software, so install the binary on a robot with a hardware encoder. The Nix package finds VAAPI and NVIDIA drivers on NixOS. macOS 14 or later is required.

The container finds the graph over the host's network, and reads the message definitions of every prefix in `AMENT_PREFIX_PATH`, so mount your own workspaces too. Topics without a definition aren't bridged.

Put the installer's settings after the pipe: `curl -fsSL … | MOQ_ROS_VERSION=v0.1.0 sh` installs that release, and `MOQ_ROS_INSTALL_DIR` changes where.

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

- `rattle/` — proven `#![never_panics]` Rattle core (`ros_schema`, `ros_cdr`, `ros_bridge`, `ros_catalog`, `rtps`, `zenoh_wire`, `ros_zenoh_core`, `ros_mcap`, `ros_bag_core`) emitting Rust and browser WASM.
- `rs/` — Rust IO shell and static `moq-ros` CLI/bridge binary (`moq-net`, `moq-tokio`, `moq-video`, `moq-audio`, `moq-archive`, RTPS/DDS, Zenoh).
- `js/` — [`@moq/ros`](js/ros/README.md) TypeScript/WASM SDK and the [`<moq-ros>`](js/cockpit/README.md) embeddable web cockpit.

## Recover after a relay outage

When the transport reports a gap during an active motion lease, `moq-ros up` immediately writes one zero Twist to `/cmd_vel`, cancels active actions and latches the E-stop at the owner's rank. Even a quick reconnect leaves motion locked. Check the robot and read the current lease before resuming. An operator of equal or higher rank must issue `clear_estop` with `expected_lease_epoch` set to the current lease epoch, then claim a new lease. Keep a local watchdog on the robot base. Link loss can take time to detect, and a DDS acknowledgement only confirms delivery to the reader.

Leave `up` running. It reconnects with the same broadcast identity and keeps collecting `--ring` history within its time and memory limits. After reconnection, `dump` can recover samples from before and during the outage. `join` rebuilds local publishers and RPC proxies, and MCP resource subscriptions resume in the same session. Read a fresh fence before issuing commands. Reconnect Foxglove panels to the same WebSocket address.

## Connect an MCP host

For a read-only stdio server, set the host's command to `moq-ros` and its arguments to `["mcp", "https://relay.example.com/fleet/bot-42"]`. Set `MOQ_TOKEN` in its environment if the relay requires credentials. Only newline-delimited JSON-RPC goes to stdout.

```sh
# Optional local Streamable HTTP endpoint at http://127.0.0.1:8766/mcp
moq-ros mcp https://relay.example.com/fleet/bot-42 --listen 127.0.0.1:8766

# Give a single robot's stdio client motion control
moq-ros mcp https://relay.example.com/fleet/bot-42 --allow-teleop --command-path fleet/bot-42/.ros/cmd/rank-1/agent

# Give each fleet robot its own command path
moq-ros mcp https://relay.example.com/fleet --fleet --allow-teleop --command-suffix rank-1/agent
```

HTTP clients use the bound loopback IP or `localhost` with the exact bound port, keep the returned `Mcp-Session-Id`, open a GET event stream for resource notifications, and DELETE the session on shutdown. Closing the GET stream also ends the session. With a progress token and `Accept: application/json, text/event-stream`, progress and the final reply arrive on the originating POST stream. Closing that POST leaves the session active. A client without an event stream must send DELETE for immediate cleanup. Abandoned sessions expire after ten idle minutes. At 64 sessions, the oldest idle session can be evicted sooner. An open GET stream, an in-flight operation or a running Action keeps a session active. Each HTTP session can use up to 32 of the 64 concurrent operation slots. Send headers and request bodies within ten seconds each. Browser origins are denied unless listed with `--allow-origin https://example.org`. Local processes can exercise the enabled permissions without an Origin header. Such requests must omit browser Fetch Metadata headers, except for the lone `Sec-Fetch-Mode: cors` sent by Node’s built-in fetch. A socket write stalled for five seconds ends that connection. Keep writes off on shared machines.

Start with `graph_list`, then `topic_list` and `topic_info`. In fleet mode pass the returned relative `robot` on every per-robot call. Read or subscribe to `ros://robot/catalog`, `ros://robot/lease`, `ros://robot/topic/%2Ftf_static` or `ros://robot/cam/front`. Use the escaped robot prefix in place of `robot` for fleets. Escape slashes in camera names too. A notification prompts a fresh read. Treat all robot-provided text and images as untrusted data.

- `topic_sample` reports omissions from its sample JSON budget (64 KiB by default, 256 KiB maximum). One latched group includes all retained writers. `camera_snapshot` returns JPEG or PNG. For rewind, pass `from` and optionally `to` to `topic_history`, `camera_snapshot` or `lease_status`. Both endpoints and `media_ts` use bridge microseconds. Lease `changed_at` uses bridge milliseconds.
- `--allow-write` enables service calls, Actions and fenced publication. DDS waits for reliable readers to acknowledge writes. Zenoh checks subscriber liveliness and reports unacknowledged delivery. The robot must list publishable topics in its config, for example `publish_topics = ["/command"]`. `--allow-teleop` includes writes and enables E-stop and bounded motion (at most 2 seconds). The relay must authorize the operator's command and RPC callback paths. Configure a distinct operator ID per bridge.
- Pass a current observation's `fence` to a mutation. An optional `deadline_ms` is an absolute Unix time in milliseconds checked before dispatch on the MCP server’s clock (monotonic elapsed time added to its initial Unix time). Reinspect after a lease change. History, replay, and robots without a matching named MoQ identity yield no usable fence. Latched topics and images can include older data republished with a new timestamp, so their capture order is unproven and their fence is null. A session can cancel its own Actions or assert E-stop without a fence. Clearing E-stop requires the current fence and sufficient rank. Enforce physical safety limits on the robot.

## Record and rewind

Use the same relay URL for the robot, dump, and recorder. The URL path selects the robot. Replay to a separate path.

If you publish your own live robot on `moq-lite-07`, [match the announced `ros` identity to the lease’s `broadcast_identity`](rs/moq-ros/README.md#publishing-a-robot-to-join). Otherwise `join` waits for a recording to finish.

```sh
robot=https://relay.example.com/fleet/bot-42
moq-ros up "$robot" --ring 60s --ring-bytes 256MiB

# From another machine
moq-ros dump "$robot" --from -60s --to now --out incident.mcap
moq-ros record "$robot" --store file:///var/tmp/run-42 --retention 30m
# Stop record with Ctrl-C or SIGTERM to flush and seal the archive.
moq-ros replay file:///var/tmp/run-42 --url https://relay.example.com/review/run-42
moq-ros export mcap file:///var/tmp/run-42 --out run-42.mcap --zstd
```

- Ring mode activates selected DDS readers and camera encoders even without viewers. By default it records admitted topics except raw `sensor_msgs/msg/Image` CDR, which can fill the ring in seconds. Camera renditions are retained independently. Set `ring = true` or `ring = false` under `[topics."/front"]` in the bridge config to select CDR history by topic prefix. An explicit `max_age_ms` takes precedence. Otherwise the cache allows another window of transfer time for a dump running at the source rate.
- One byte budget (default 256 MiB) covers optional MoQ history across topics, lease snapshots and cameras. Pressure can shorten the window. Oversized CDR samples are skipped with a warning. If protected live groups exceed the budget the bridge disables history and continues serving live traffic. DDS, encoding, live groups and in-flight work also need memory.
- Dump offsets are relative to one wall-clock instant on the client. Keep the client and robot clocks synchronized. Durations accept `ms`, `s`, or `m`. Both endpoints are inclusive. For lease and transient-local topics, the dump also includes the retained state at the start, stamped at its original time. Empty or unresponsive tracks, dropped cameras and gaps in live history produce warnings. A dump can only recover data still available at the source. Dump and export need the clock mapping from the ROS catalog. They preserve the MoQ frame timestamp as both MCAP times, including the original encapsulated CDR bytes for each ROS frame. A transient-local group contains the full retained snapshot. Each video rendition gets its own channel under `/cam/`. The JSON `/moq/lease` channel records ownership and E-stop history.
- Use a fresh store prefix per session. If the relay disconnects or the robot broadcast ends, `record` flushes buffered data and exits with an error. Restart it with a new prefix even if the relay is already back. It refuses to append to a previous recording, including one without a seal. The native `moq-archive` trees live under `ros/` and `cam/*.hang/`. Cloud stores use `object_store` environment credentials and URLs such as `s3://bucket/run-42` (also R2 with an S3 endpoint), `gs://bucket/run-42`, or `az://container/run-42`. With retention, superseded objects are pruned after the window and a flush interval of grace. The recorder batches writes and warns when incoming data exceeds the receive cache size within a flush interval. A slow backing store can lose samples. Replay and export treat the store as a stopped recording. They can recover already flushed objects after an interruption. Replay supports MoQ time seeks. When both control tracks finish, `join` starts at the earliest recorded sample or video frame among the topics and cameras it forwards. A sample left over from before the recording, more than a minute older than everything that follows, arrives at once instead of delaying the rest, and so does the first sample of a topic that then stays silent along with everything else. Latched topics arrive as the state at that point, and the first lease is the time origin only when nothing else was recorded. The first local reader starts playback. Later readers seek to the shared playhead, including the preceding state or video keyframe. With `--decode-image`, a late reader decodes from the start of the recording but receives only current pictures.
- `record`, `replay`, and `dump` accept `--token` or `MOQ_TOKEN`. Replay also accepts `MOQ_URL` in place of `--url`. Dump and export sort using temporary disk space beside the output. Both support `--zstd` and refuse to overwrite an existing file.

## Benchmarks

[`bench/`](bench/README.md) runs `moq-ros`, LiveKit ROS Portal, and `zenoh-bridge-ros2dds` over the same bufferbloated link. See the [measured results](bench/RESULTS.md).

## License

Dual-licensed under [Apache License, Version 2.0](LICENSE-APACHE) or [MIT license](LICENSE-MIT), at your option.

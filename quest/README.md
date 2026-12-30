# Robots questline

## Goal

Build `moq-dev/robots`: a zero-config, distro-agnostic ROS 2 over [Media over QUIC](https://moq.dev) stack with a formally proven Rattle core (`rattle/`), a single static Rust CLI/bridge binary (`rs/`), and a zero-install TypeScript/WASM SDK and web cockpit (`js/`)—working seamlessly with a local [`kixel`](https://github.com/kixel-ai/kixel) daemon or any standalone `moq-relay`.

See [`VISION.md`](/VISION.md) for the north star, architecture pillars, and anti-goals.

## Plan

Milestones are ordered by priority and dependency readiness:

- **[m0](/quest/m0/README.md)** — Toolchain, CI, and proven Rattle ROS core: `flake.nix` + `snek` + Rust/Bun workspace + CI queue, proven `ros_schema` (`.msg`/`.idl` + RIHS01 + JSON Schema), proven `ros_cdr` (bidirectional XCDR1/XCDR2 ↔ JSON), and proven sans-IO `ros_bridge` (bidirectional lazy demand, QoS mapping, teleop leases & dead-man E-stop).
- **[m1](/quest/m1/README.md)** — Zero-config `moq-ros` bridge, native CLI, hardware cameras, and Services/Actions: pure-Rust RTPS/DDS bridge (`moq-ros up` / `moq-ros join`) with arbitrary-size native latched topics and cross-distro RIHS01 interop, zero-ROS remote CLI (`topic list|echo|pub|hz`), `moq-video`/`moq-audio` hardware camera & zero-copy compressed video bridge, and Services + Actions over `moq-socket` on standard `moq-lite-07` relays.
- **[m2](/quest/m2/README.md)** — Browser SDK, instant web cockpit, and release packaging: `@moq/ros` (WASM CDR/schema/bridge core + `@moq/net`), `<moq-ros>` embeddable multi-camera/topic/teleop/DVR cockpit (`@moq/ros-cockpit`), and static binary / multi-arch OCI / npm release pipelines.
- **[m3](/quest/m3/README.md)** — Unfair-advantage moat: `rmw_zenoh` local adapter, on-robot black-box flight recorder & `moq-archive` ↔ lossless `.mcap` export, zero-config `moq-ros foxglove` WebSocket bridge, zero-config `moq-ros mcp` agent bridge with on-demand camera/DVR inspection and lease-fenced actuation, reproducible head-to-head bufferbloat/fan-out benchmarks against `livekit/ros-portal` and `zenoh-bridge-ros2dds`, plus upstream-gated upgrades to native `kixel-00` `DIAL`/`PUBLISH` transport and `kuic` RFC 10069 multipath bonding.

### Settled architecture decisions (2026-12-30, maintainer `/quest-plan`)

- **Standalone public `moq-dev/robots` repository.** ✅ Houses the Rattle (`snek`) proof pipeline, static binary releases, `@moq/ros` npm SDK, and live benchmarks cleanly without polluting `moq-dev/demos`'s non-Rattle embed setup (rejected: private repo; adding Rattle and published binaries inside `moq-dev/demos`).
- **Proven Rattle core (`rattle/`) compiled via `snek` to Rust (`mir2rs`) and browser WASM (`snek js`), paired with a Rust IO shell (`rs/`) and TypeScript UI (`js/`).** ✅ Eliminates hand-maintained CDR/schema/framing mirrors between robot, CLI, and browser while formally proving panic freedom and bounds safety on untrusted wire payloads (rejected: hand-written Rust + TypeScript mirrors).
- **Pure-Rust RTPS/DDS + optional `rmw_zenoh` wire bridge (no `rclcpp` / distro build matrix).** ✅ One static `moq-ros` binary works across Humble, Jazzy, Kilted, Lyrical, ARM64 Jetson, and macOS; reads `.msg`/`.idl` from `$AMENT_PREFIX_PATH` (or DDS XTypes) and auto-detects FastDDS localhost SHM with a 1-line `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` hint (rejected: per-distro `rclcpp` `.deb`/Docker builds; day-one hybrid `rcl` shim).
- **Standard `moq-lite-07` relays today (`moq-socket` for Services/Actions, operator broadcast for teleop), upgrading to native `kixel-00` `DIAL`/`PUBLISH` in `m3`.** ✅ Unblocks `m1`–`m2` immediately against any `moq-relay`, MoQ CDN, or local `kixel` daemon without waiting on `moq 0.23` or `kixel` `m1` (rejected: blocking v1 on `kixel-00`).
- **ROS 2 end-to-end first (`m0`–`m3`); non-ROS adapters (MAVLink, LeRobot) deferred to `VISION.md` until pulled.** ✅ Keeps the roadmap focused on beating `livekit/ros-portal` decisively before adding new robot protocols (rejected: planning MAVLink/LeRobot quests upfront).
- **Local `moq-ros mcp` bridge (standard MCP stdio + loopback-only Streamable HTTP, compact meta-tools + `ros://` resources, read-only by default with mandatory robot-enforced `(broadcast_identity, lease_epoch)` causal fencing across all `RpcTransport` dials, deny-by-default `.ros/pub` allowlists preserving zero-YAML human command broadcasts, and dedicated `<prefix>/ros` `lease` snapshot track) in `m3` before extracting a generic MCP-over-MoQ spec.** ✅ Proves agent-over-MoQ robot inspection, DVR rewind, and takeover-safe actuation end-to-end against a local `kixel` daemon or any `moq-relay` with stock MCP hosts and zero pre-SEP WebRTC/WebSocket draft baggage (rejected: copying `mcp-ext-realtime`; embedding MCP inside `moq-ros up`; non-loopback HTTP binds; bridge-only or optional RPC fencing; breaking zero-YAML on human command broadcasts; filing an upstream generic spec issue upfront).

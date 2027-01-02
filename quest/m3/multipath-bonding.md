# [S] RFC 10069 multipath bonding across Wi-Fi, 5G, and Starlink

## Goal

Expose `kuic`'s RFC 10069 QUIC multipath bonding and failover in `moq-ros up --interfaces wlan0,wwan0,eth0` (with primary/backup path policy and live per-path stats published on `/diagnostics`), giving mobile robots hitless Wi-Fi ↔ 5G ↔ Starlink handoff and bandwidth aggregation on a single connection—eliminating WebRTC ICE-restart blackouts.

Non-goals: implementing QUIC multipath state machines or Linux socket striping inside `moq-dev/robots` (owned upstream by `moq-dev/moq`), putting high-churn RTT/loss metrics into `ros-catalog.v1.schema.json`, or building an IP-layer VPN/TUN bond.

## Plan

Decided 2027-01-01 with the maintainer (`/quest-plan` vision audit):

- **Keep multipath bonding parked behind upstream `moq-dev/moq` `kuic` support and report live per-path telemetry on `/diagnostics` (`diagnostic_msgs/msg/DiagnosticArray`) instead of `ros/catalog`.** ✅ Keeps `ros/catalog` quiet and schema-stable while exposing per-path RTT, loss, and active/backup state natively to ROS 2, Foxglove, MCP, and `<moq-ros>` (rejected: dropping the quest before upstream lands; mutating `ros/catalog` on every RTT/loss update).

Implementation guidance:

- Add `--interfaces <iface[:available|backup],...>` to `moq-ros up` (and matching `[network.paths]` in `moq-ros.toml`) wired directly into `moq-tokio`'s multipath path-management API once upstream ships it.
- Publish live per-path RTT, loss, and active/backup state as `diagnostic_msgs/msg/DiagnosticArray` on `/diagnostics` (at a bounded cadence, e.g. 1 Hz, when that schema is available): write to the local `/diagnostics` publisher AND forward the bridge-emitted payload directly to the `/diagnostics` MoQ track (or explicitly exempt this internal diagnostics publisher from `moq-ros up`'s own-writer self-echo filter without weakening loop filtering for any other topic) so both local ROS tools and remote `<moq-ros>`, Foxglove, and MCP viewers receive live path stats during handoffs without churning `ros/catalog`.
- Extend [`bench/`](/bench/README.md) with a link-cutover scenario (dropping the primary interface mid-teleop while a backup 5G path is live) asserting zero session reset and bounded control-latency spike compared to LiveKit WebRTC ICE restart.

## Waiting

- moq-dev/moq: wire `kuic`'s RFC 10069 multipath API into `moq-tokio` and `moq-relay` Linux drivers with striping (check `moq-dev/moq` `quest/0.23.x/quic-multipath/` and published `moq-tokio` release)

## Hosts

- linux - multipath interface binding and cutover tests require Linux network namespaces

## Related

- [Port RPC rendezvous/proxy, media framing, motion/forwarder state, and CLI/TOML config cores to native Rattle](/quest/m4/ros-rpc-and-media-core.md) - owns `moq-ros.toml` and CLI parsing once `rattle/ros_config_media` lands

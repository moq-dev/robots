# [S] RFC 10069 multipath bonding across Wi-Fi, 5G, and Starlink

## Goal

Expose `kuic`'s RFC 10069 QUIC multipath bonding and failover in `moq-ros up --interfaces wlan0,wwan0,eth0` (with primary/backup path policy and live per-path stats in `ros/catalog` / diagnostics), giving mobile robots hitless Wi-Fi ↔ 5G ↔ Starlink handoff and bandwidth aggregation on a single connection—eliminating WebRTC ICE-restart blackouts.

Non-goals: implementing QUIC multipath state machines or Linux socket striping inside `moq-dev/robots` (owned upstream by `moq-dev/moq`), or building an IP-layer VPN/TUN bond.

## Plan

- Add `--interfaces <iface[:available|backup],...>` to `moq-ros up` (and matching `[network.paths]` in `moq-ros.toml`) wired directly into `moq-tokio`'s multipath path-management API once upstream ships it.
- Publish live per-path RTT, loss, and active/backup state onto `<prefix>/ros` diagnostics (or `/diagnostics` locally) so `<moq-ros>` and `moq-ros graph` show which cellular/Wi-Fi/Starlink links are carrying traffic.
- Extend `bench/` (`m3/livekit-benchmark.md`) with a link-cutover scenario (dropping the primary interface mid-teleop while a backup 5G path is live) asserting zero session reset and bounded control-latency spike compared to LiveKit WebRTC ICE restart.

## Waiting

- moq-dev/moq: wire `kuic`'s RFC 10069 multipath API into `moq-tokio` and `moq-relay` Linux drivers with striping (check `moq-dev/moq` `quest/0.23.x/quic-multipath/` and published `moq-tokio` release)

## Required

- [Pure-Rust RTPS/DDS bridge and zero-config CLI (moq-ros up and join)](/quest/m1/dds-rtps-bridge.md) - provides the `moq-ros up` session wiring

## Related

- [Head-to-head bufferbloat and fan-out benchmark vs LiveKit and Zenoh](/quest/m3/livekit-benchmark.md) - adds the link-cutover multipath comparison axis

## Hosts

- linux - multipath interface binding and cutover tests require Linux network namespaces

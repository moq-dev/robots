# m3: unfair-advantage moat (rmw_zenoh, MCAP flight recorder, Foxglove, MCP, kixel-00, multipath, LiveKit benchmark)

## Goal

Extend `moq-dev/robots` beyond feature parity into capabilities WebRTC/LiveKit fundamentally cannot match: native `rmw_zenoh` local-graph bridging, an on-robot black-box flight recorder and lossless `moq-archive` ↔ `.mcap` cloud rosbag pipeline, a zero-config local Foxglove/Lichtblick WebSocket bridge (`moq-ros foxglove`), a zero-config local MCP bridge (`moq-ros mcp`) for AI agents with on-demand camera/DVR inspection and lease-fenced actuation, a reproducible head-to-head bufferbloat/fan-out benchmark against `livekit/ros-portal` and `zenoh-bridge-ros2dds`, plus upstream-gated upgrades to native `kixel-00` `DIAL`/`Datagram` transport (`Service::MoqPush` deferred until pulled) and `kuic` RFC 10069 multipath bonding.

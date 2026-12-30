# [S] Foxglove and Lichtblick local WebSocket bridge (moq-ros foxglove)

## Goal

Add a zero-config `moq-ros foxglove <url> [--listen 127.0.0.1:8765]` subcommand to the static `moq-ros` binary implementing the standard Foxglove WebSocket protocol (`foxglove.sdk.v1`), so robotics engineers can connect **stock, unmodified Foxglove Studio and Lichtblick** (desktop or browser) to any remote robot over MoQ with zero ROS 2 install, zero `.foxe` plugin install, zero VPN, lazy per-panel topic subscriptions, raw CDR passthrough, and native H.264/H.265 `foxglove.CompressedVideo` playback.

Non-goals: building a custom `.foxe` extension (Foxglove's public `.foxe` API registers panels, converters, and file-based WASM Data Loaders rather than custom live network transports), embedding a Foxglove UI fork, or exposing the local WebSocket listener beyond loopback by default.

## Plan

- **Local Foxglove WebSocket server (`rs/moq-ros/src/foxglove.rs`):**
  - Bind strictly to `127.0.0.1:8765` by default (explicit `--listen` required to widen). Because the WAN hop runs over MoQ/QUIC and only loopback speaks WebSocket, there is zero WAN TCP head-of-line blocking.
  - Read `<prefix>/ros` `catalog` and advertise every ROS topic (with `ros2msg` / `ros2idl` schema text from `rattle/ros_schema` and `cdr` encoding) plus every sibling `.hang` camera track (as `foxglove.CompressedVideo` with `cdr` encoding) to the connected Foxglove client without subscribing over MoQ yet.
  - **Lazy per-panel demand:** translate Foxglove `subscribe` / `unsubscribe` messages directly into MoQ track subscriptions so WAN traffic flows *only* for topics active in open Foxglove panels, immediately unsubscribing when panels close.
  - Forward raw CDR frames verbatim (zero JSON conversion overhead) and wrap `.hang` H.264/H.265/AV1 access units into `foxglove.CompressedVideo` CDR frames so Foxglove uses WebCodecs hardware decode with zero CPU JPEG transcoding.
  - Advertise `ros/catalog` Services over Foxglove's WebSocket `advertiseServices` / `callService` messages wired directly to `m1/services-and-actions.md`'s `RpcTransport`, and support publishing from Foxglove panels (`publish` → prioritized operator command track).
- **Archive & MCAP synergy:** live streams use `moq-ros foxglove`; recorded archives open directly in Foxglove via `moq-ros export mcap` (`/quest/m3/flight-recorder-and-mcap.md`) or by pointing `moq-ros foxglove` at a `moq-ros replay` broadcast.
- **Verification:**
  - Automated contract test speaking the real `foxglove.sdk.v1` WebSocket protocol against `moq-ros foxglove` ↔ `moq-relay` ↔ `moq-ros up`, asserting: zero upstream MoQ subscriptions before a Foxglove `subscribe` frame, lazy unsubscribe on panel close, raw CDR byte fidelity, valid `foxglove.CompressedVideo` keyframe framing, and Service call round-trip.

## Required

- [Pure-Rust RTPS/DDS bridge and zero-config CLI (moq-ros up and join)](/quest/m1/dds-rtps-bridge.md) - provides `ros/catalog`, lazy CDR tracks, and the `moq-ros` CLI
- [Hardware video and audio bridge (moq-video and moq-audio)](/quest/m1/hardware-video-bridge.md) - provides `.hang` camera tracks wrapped as `foxglove.CompressedVideo`

## Related

- [ROS 2 Services and Actions over moq-socket](/quest/m1/services-and-actions.md) - provides `RpcTransport` backing Foxglove `callService`
- [On-robot flight recorder and lossless MCAP export (moq-archive)](/quest/m3/flight-recorder-and-mcap.md) - handles offline `.mcap` export and `moq-ros replay` timelines

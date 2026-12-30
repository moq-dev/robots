# [S] Foxglove and Lichtblick local WebSocket bridge (moq-ros foxglove)

## Goal

Add a zero-config `moq-ros foxglove <url> [--listen 127.0.0.1:8765]` subcommand to the static `moq-ros` binary implementing the standard Foxglove WebSocket protocol (`foxglove.sdk.v1` and `foxglove.websocket.v1`), so robotics engineers can connect **stock, unmodified Foxglove Studio and Lichtblick** (desktop or browser) to any remote robot over MoQ with zero ROS 2 install, zero `.foxe` plugin install, zero VPN, lazy per-panel topic subscriptions, raw CDR passthrough, and native H.264/H.265 `foxglove.CompressedVideo` playback.

Non-goals: building a `.foxe` extension (Foxglove's public `.foxe` API registers panels, converters, and file-based WASM Data Loaders rather than custom live network transports), embedding a Foxglove UI fork, or exposing the local WebSocket listener beyond loopback by default.

## Plan

Decided 2026-12-30 with the maintainer (`/quest-plan` review):

- **Adopt `moq-ros foxglove` (loopback WebSocket bridge, read-only by default with strict `Origin` allowlist) as the sole Foxglove/Lichtblick integration.** ✅ Works out of the box with stock Foxglove Studio and Lichtblick without needing a nonexistent live-transport `.foxe` API (rejected: keeping a `.foxe` extension / adding a `.foxe` WASM Data Loader quest; dropping Foxglove/Lichtblick integration).

Implementation guidance:

- **Hardened local WebSocket server (`rs/moq-ros/src/foxglove.rs`):**
  - Bind strictly to `127.0.0.1:8765` by default (explicit `--listen` required to widen). Because the WAN hop runs over MoQ/QUIC and only loopback speaks WebSocket, there is zero WAN TCP head-of-line blocking.
  - **Cross-Site WebSocket Hijacking (CSWSH) defense:** inspect the HTTP Upgrade `Origin` header on every connection and reject any unlisted browser origin with HTTP `403 Forbidden`. Allow only an explicit built-in allowlist of official Foxglove and Lichtblick desktop/app origins plus user-supplied `--allow-origin <origin>` entries (for self-hosted Lichtblick instances); allow absent `Origin` only for non-browser local clients.
  - **Read-only by default:** advertise and serve topic/camera subscriptions only unless `--allow-write` is explicitly passed (enabling `advertiseServices` / `callService` wired to `m1/services-and-actions.md`'s `RpcTransport`—auto-populating its mandatory `{ expected_broadcast_identity, expected_lease_epoch }` fence from `<prefix>/ros` `lease`—and zero-YAML non-motion `publish` over the caller's authorized command broadcast, which still fails closed when E-stop is latched).
  - **Explicit teleop lease ownership (`--allow-teleop --command-path <path>`):** require an explicit `--allow-teleop` flag (implying `--allow-write`) to accept `/cmd_vel` publications from Foxglove's Teleop panel; when enabled, the bridge claims, heartbeats, and tags `cmd_vel` with the active `lease_epoch` using the caller's authorized command path, and cleanly releases/E-stops the lease on WebSocket disconnect. Without `--allow-teleop`, motion topics are never advertised as publishable.
  - **Dual subprotocol negotiation:** negotiate both `foxglove.sdk.v1` (current Foxglove Studio) and `foxglove.websocket.v1` (Lichtblick / legacy Studio clients) cleanly.
- **Lazy per-panel MoQ bridging:**
  - Read `<prefix>/ros` `catalog` and advertise every ROS topic (with `ros2msg` / `ros2idl` schema text from `rattle/ros_schema` and `cdr` encoding) plus every sibling `.hang` camera track (as `foxglove.CompressedVideo` with `cdr` encoding) without subscribing over MoQ yet.
  - Translate Foxglove `subscribe` / `unsubscribe` messages directly into MoQ track subscriptions so WAN traffic flows *only* for topics active in open Foxglove panels, immediately unsubscribing when panels close.
  - Forward raw CDR frames verbatim (zero JSON conversion overhead) and wrap `.hang` H.264/H.265/AV1 access units into `foxglove.CompressedVideo` CDR frames so Foxglove uses WebCodecs hardware decode with zero CPU JPEG transcoding.
- **Archive & MCAP synergy:** live streams use `moq-ros foxglove`; recorded archives open directly in Foxglove via `moq-ros export mcap` (`/quest/m3/flight-recorder-and-mcap.md`) or by pointing `moq-ros foxglove` at a `moq-ros replay` broadcast.
- **Verification:**
  - Automated contract test speaking both `foxglove.sdk.v1` and `foxglove.websocket.v1` against `moq-ros foxglove` ↔ `moq-relay` ↔ `moq-ros up`, asserting: HTTP `403` rejection of unlisted browser `Origin` headers, refusal of `publish` / `callService` in default read-only mode, zero upstream MoQ subscriptions before a Foxglove `subscribe` frame, lazy unsubscribe on panel close, raw CDR byte fidelity, valid `foxglove.CompressedVideo` keyframe framing, `callService` round-trip under `--allow-write`, and managed lease claim + disconnect E-stop under `--allow-teleop`.

## Required

- [Pure-Rust RTPS/DDS bridge and zero-config CLI (moq-ros up and join)](/quest/m1/dds-rtps-bridge.md) - provides `ros/catalog`, lazy CDR tracks, and the `moq-ros` CLI
- [Hardware video and audio bridge (moq-video and moq-audio)](/quest/m1/hardware-video-bridge.md) - provides `.hang` camera tracks wrapped as `foxglove.CompressedVideo`

## Related

- [ROS 2 Services and Actions over moq-socket](/quest/m1/services-and-actions.md) - provides `RpcTransport` backing Foxglove `callService`
- [On-robot flight recorder and lossless MCAP export (moq-archive)](/quest/m3/flight-recorder-and-mcap.md) - handles offline `.mcap` export and `moq-ros replay` timelines

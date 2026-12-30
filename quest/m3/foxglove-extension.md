# [S] Foxglove and Lichtblick MoQ extension (@moq/foxglove)

## Goal

Ship `js/foxglove` (`@moq/foxglove`): a native data-source extension for Foxglove Studio and Lichtblick built on `@moq/ros`, allowing robotics engineers to open `moq://relay.example.com/fleet/bot-42` (live or `moq-archive` replay) directly inside their existing 3D/TF/plot layouts with zero `foxglove_bridge`, zero VPN, lazy per-panel topic subscriptions, and native H.264/H.265 `foxglove.CompressedVideo` playback.

Non-goals: building a custom 3D visualizer inside this package, or supporting legacy Foxglove WebSocket v1 (`rosbridge`) servers.

## Plan

- **Extension wiring (`js/foxglove/src/`):**
  - Implement Foxglove/Lichtblick's extension `DataSource` / panel-subscription lifecycle on top of `@moq/ros`:
    - Connect to a robot MoQ URL (with optional JWT token input) and advertise every topic from `ros/catalog` along with its schema immediately without subscribing to topic payloads.
    - Subscribe over MoQ *only* to topics actively requested by open Foxglove panels, unsubscribing immediately when panels close or switch topics.
    - Feed sibling `.hang` H.264/H.265/AV1 video tracks directly as `foxglove.CompressedVideo` messages so Foxglove uses WebCodecs hardware decode with zero CPU JPEG transcoding.
    - Support `moq-archive` playback mode (timeline duration, pause, seek via `Start::Time`) when an archive URL is opened.
- **Packaging & verification:**
  - Build a reproducible `.foxe` extension bundle alongside the `@moq/foxglove` npm package.
  - Automated contract test mocking the Foxglove extension host API against a live local `moq-relay` + `moq-ros up`, verifying lazy subscription attach/detach, decoded CDR topic delivery, and `foxglove.CompressedVideo` keyframe framing.

## Required

- [TypeScript and WASM SDK (@moq/ros)](/quest/m2/js-ros-sdk.md) - provides connection, catalog, lazy CDR decoding, and `Start::Time` rewind

## Related

- [On-robot flight recorder and lossless MCAP export (moq-archive)](/quest/m3/flight-recorder-and-mcap.md) - supplies archived timelines opened by the extension

# [M] On-robot flight recorder and lossless MCAP export (moq-archive)

## Goal

Turn live MoQ robot streams directly into an on-robot black-box flight recorder and a zero-transcode cloud rosbag pipeline: `moq-ros up --ring <dur>` retains a bounded RAM ring buffer (`max_age`) for instant pre-incident rewind over the same connection, `moq-ros record` archives every CDR, schema, and `hang` video track straight to S3/GCS/local object storage via `moq-archive`, and `moq-ros export mcap` writes standard Foxglove-ready `.mcap` files losslessly.

Non-goals: cloud video transcoding/compositing (like LiveKit Egress), custom proprietary bag formats, or replacing `moq-archive`'s object-store layout.

## Plan

- **On-robot flight recorder (`moq-ros up --ring 60s [--ring-bytes 256MiB]`):**
  - Configure `max_age` on designated topics, `<prefix>/ros` `lease` snapshots, and camera tracks (and subscribe locally even at 0 remote viewers only for explicitly ringed tracks, bounded by a strict RAM budget) so the robot's local `moq-net` cache (or local `kixel` daemon) always holds the trailing window of telemetry, video, and lease/E-stop transitions leading up to a fault or E-stop.
  - Add `moq-ros dump <url> --from -60s --to now --out incident.mcap` to pull that exact pre-incident window over cellular on demand via `moq-lite-07` `Start::Time` ranged subscriptions.
- **Cloud rosbag recording (`moq-ros record` & `moq-ros replay`):**
  - Wrap `moq-archive::Producer` to record `<prefix>/ros` (`catalog`, `lease` snapshot history, and all CDR topics) and sibling `<prefix>/cam/*.hang` broadcasts into any `object_store` backend (local filesystem, S3, R2, GCS, Azure) with zero transcoding and optional `--retention <dur>` DVR pruning.
  - Wrap `moq-archive::Consumer` in `moq-ros replay <store-url>` so any recorded session serves back as a live time-seekable MoQ broadcast (including its timestamped `lease` transitions) playable in `<moq-ros>`, `moq-ros join` (RViz), `moq-ros foxglove`, or `moq-ros mcp`.
- **Lossless MCAP exporter (`rs/moq-ros-mcap`, `moq-ros export mcap`):**
  - Map `moq-archive` (or a live `Start::Time` range) 1:1 into MCAP:
    - `ros/catalog` schemas → MCAP `Schema` records (`ros2msg` / `ros2idl` + `cdr` message encoding).
    - `<prefix>/ros` `lease` snapshot transitions → JSON-encoded `/moq/lease` MCAP channel preserving exact timestamps and E-stop/ownership transitions.
    - CDR topic tracks → MCAP `Channel` + `Message` records preserving exact nanosecond log/publish timestamps and raw CDR bytes verbatim.
    - `hang` H.264/H.265/AV1 video tracks → MCAP `foxglove.CompressedVideo` CDR messages so Foxglove Studio plays back recorded video + point clouds + `/tf` in frame-accurate sync with zero re-encoding.
  - Support optional `zstd` MCAP chunk compression.
- **Verification:**
  - Round-trip test: publish synthetic ROS 2 topics + `/tf_static` + H.264 camera + lease/E-stop transitions → `moq-ros up --ring 30s` → trigger `moq-ros dump` & `moq-ros record` → `moq-ros replay` & `moq-ros export mcap` → validate resulting `.mcap` and replayed `lease` track with an independent MCAP reader asserting exact message counts, schema names, CDR byte equality, monotonic timestamps, timestamped lease/E-stop history fidelity, and valid `foxglove.CompressedVideo` keyframes.

## Required

- [Pure-Rust RTPS/DDS bridge and zero-config CLI (moq-ros up and join)](/quest/m1/dds-rtps-bridge.md) - provides timed CDR tracks and `ros/catalog`
- [Hardware video and audio bridge (moq-video and moq-audio)](/quest/m1/hardware-video-bridge.md) - provides sibling `.hang` video tracks archived alongside CDR

## Related

- [Instant embeddable web cockpit (moq-ros element)](/quest/m2/web-cockpit.md) - rewinds into `--ring` and `moq-archive` streams via the DVR scrubber
- [Foxglove and Lichtblick local WebSocket bridge (moq-ros foxglove)](/quest/m3/foxglove-bridge.md) - connects stock Foxglove Studio and Lichtblick to live streams and `moq-ros replay` timelines

# [M] Port RPC rendezvous/proxy, media framing, motion/forwarder state, and CLI/TOML config cores to native Rattle

## Goal

Move the remaining pure sans-IO logic from `rs/moq-ros/src/{rpc/{mod,codec,socket,proxy},media,media_writer,motion,topic_forward,lib,cli}.rs` into two proven `#![never_panics]` `#![total]` Rattle crates—`rattle/ros_rpc` and `rattle/ros_config_media`—and wire them into `rs/moq-ros` during the transition, eliminating hand-rolled Rust parsers (`toml`, `url`, `base64`, `speedy` where used locally) and duplicate video/config logic.

Non-goals: hardware camera capture or GPU/software video encoding (`V4L2`, `libnvv4l2`, NVENC, VAAPI, OpenH264, `moq-video`/`moq-audio`, tracked in `/quest/m4/native-moq-media-and-archive-drivers.md`), or replacing the Tokio runtime in `rs/moq-ros` (tracked in `/quest/m4/native-moq-ros-binary.md`).

## Plan

Decided 2027-01-01 with the maintainer (`/quest-plan` Rattle/snek rewrite):

- **Extract RPC rendezvous/proxy state, media bitstream/image validators, and CLI/TOML config parsing into proven Wave 1 Rattle crates (`rattle/ros_rpc`, `rattle/ros_config_media`) immediately in parallel with `m1`–`m3`.** ✅ Shrinks `rs/moq-ros` to a thin I/O shell while proving action goal-ID splicing, single-active proxy election, Annex B conversion, byte-budget caps, and CLI/TOML parsing before the native runtime cutover (rejected: leaving 10k+ lines of pure Rust protocol/config/framing logic inside `rs/moq-ros` until Wave 2).

Implementation guidance:

1. **Proven `rattle/ros_rpc` (`deps = ["ros_bridge", "ros_cdr", "ros_catalog"]`):**
   - Port the sans-IO `moq-socket` rendezvous and session state machine (`rs/moq-ros/src/rpc/socket.rs`: hidden track naming, request/response/feedback/cancel lifecycle, concurrency permit accounting, and disconnect-mid-goal cancel transition).
   - Port `CDR_LE` action goal-ID splicing (`action_payload_with_uuid`, `strip_action_goal_id`, failing closed on non-`CDR_LE` encapsulation headers without round-tripping floats through JSON) and `action_result_default_payload` (`rs/moq-ros/src/rpc/{mod,codec}.rs`).
   - Port the single-active join RPC proxy election, collision detection, and graceful-drain state machine (`rs/moq-ros/src/rpc/proxy.rs`) alongside `motion.rs` (lease-to-RPC fence coordination) and `topic_forward.rs` (topic forwarding/coalescing policy).
2. **Proven `rattle/ros_config_media` (`deps = ["ros_bridge", "ros_catalog"]`):**
   - **Config & CLI parsing:** port `moq-ros.toml` config parsing (`BridgeConfigFile` with strict unknown-key rejection matching `rs/moq-ros/src/lib.rs:162-189`: `[topics.*]` overrides, `include_prefixes`/`exclude_prefixes`, `publish_topics`, lease/ring defaults — do **not** invent nonexistent `[cameras.*]` or `[network.paths]` sections), human duration (`ms`/`s`/`m`) and byte-size (`KiB`/`MiB`/`GiB`) parsers, relay URL + path/prefix parsing, and unified CLI argument parsing across all `moq-ros` subcommands (`up`, `join`, `topic`, `service`, `action`, `graph`, `dump`, `record`, `replay`, `export`, `foxglove`, `mcp`) — retiring the `toml` and `url` Rust dependencies for config/CLI parsing.
   - **Media framing & validators (`rs/moq-ros/src/media.rs`, `media_writer.rs`):** port `CameraSpec` parsing, ROS `sensor_msgs/msg/{Image,CompressedImage}` and audio message header/stride/encoding validation (`MAX_MEDIA_BYTES = 64 MiB`), canonical `avcC`/`hvcC` -> Annex B bitstream conversion and `foxglove_msgs/msg/CompressedVideo` CDR framing (unifying all 4 copies across `export`, `foxglove`, `lib.rs`, and `mcp`), and `media_writer::Budget` bounded sample-byte accounting.
3. **Transition wiring, proofs, and tests:**
   - Wire `rattle/ros_rpc` and `rattle/ros_config_media` into `rs/moq-ros-rattle` and call them from `rs/moq-ros`, replacing duplicated Rust implementations.
   - Port unit tests from `rs/moq-ros/src/{motion_test,topic_forward_test,media_writer_test,rpc/test,rpc/proxy_test}.rs` into `tests/ros_rpc.{rs,mjs}` and `tests/ros_config_media.{rs,mjs}` (asserting exact fixtures including `±inf` goal preservation and `avcC`/`hvcC` Annex B captures).
   - Prove with `snek prove --write --affected ros_rpc ros_config_media` on Linux, publish via `just upload`, update `quest.toml`, and run `nix develop --command just ci --all`.

## Hosts

- linux - required for `snek prove --write` and `just upload`

## Required

- [Port ros/catalog, command/lease envelopes, DDS naming, and workspace schema resolution to native Rattle](/quest/m4/ros-catalog-and-command-core.md) - `rattle/ros_rpc` and `rattle/ros_config_media` depend directly on `ros_catalog`
- [Move Foxglove and MCP to topic publish tracks and delete the TopicPublish request](/quest/m1/publish-track-clients.md) - removes the publish request, so it is not ported first

## Related

- [Delete dead moq-ros-dds mocks and fix concrete CLI and camera catalog bugs](/quest/m1/split-moq-ros-and-delete-mocks.md) - cleans up `rs/moq-ros` CLI and `next_camera_catalog` bugs before `m4` absorbs CLI/config parsing
- [RFC 10069 multipath bonding across Wi-Fi, 5G, and Starlink](/quest/m3/multipath-bonding.md) - if multipath lands first, add `[network.paths]` and `--interfaces` to `rattle/ros_config_media`

# [M] Port Foxglove WebSocket and MCP Streamable HTTP/JSON-RPC protocol cores to native Rattle

## Goal

Build proven `#![never_panics]` `#![total]` sans-IO Rattle crates (`rattle/ros_foxglove` and `rattle/ros_mcp`) replacing all pure protocol, security-guard, session, fencing, and message-framing logic in `rs/moq-ros/src/foxglove{,.rs,/catalog.rs,/write.rs}` and `rs/moq-ros/src/mcp/{mod,fence,tools,resources,resources/sample,transport}.rs`, and wire them into `rs/moq-ros` during the transition so the Foxglove and MCP surfaces reduce to thin TCP/stdio loops ready for native Rattle cutover.

Non-goals: replacing Tokio/Axum/Tungstenite TCP sockets yet (handled in `/quest/m4/native-moq-ros-binary.md` once `kixel-ai/snek#953` + `#955` land), or JPEG/PNG camera snapshot decoding/encoding (handled in `/quest/m4/native-moq-media-and-archive-drivers.md`).

## Plan

Decided 2027-01-01 with the maintainer (`/quest-plan` Rattle/snek rewrite):

- **Move Foxglove (`foxglove.sdk.v1` / `foxglove.websocket.v1`) and MCP (JSON-RPC 2.0, Streamable HTTP/SSE rules, `ros://` URI routing, sample budgeting, causal fencing) protocol state machines into proven Wave 1 Rattle crates.** ✅ Proves origin/host/loopback write guards, per-client panel/rate/session caps, untrusted-data tagging, and `(broadcast_identity, lease_epoch)` causal fencing directly in Rattle MIR before the native binary replaces `axum` and `tokio-tungstenite` (rejected: porting Foxglove and MCP straight from Axum/Tungstenite only during final binary cutover).

Implementation guidance:

1. **Proven `rattle/ros_foxglove` (`deps = ["ros_bridge", "ros_cdr", "ros_catalog", "ros_rpc"]`):**
   - Port `foxglove/catalog.rs` (`Graph`, `Source`, channel/service advertisement diffs, `ros2msg` inline schema assembly, `/cam/*` `CompressedVideo` channel mapping, and replay read-only capability flags).
   - Port `foxglove.rs` and `foxglove/write.rs` wire framing: little-endian binary message frames (`MessageData`, `ClientMessageData`, `ServiceCallRequest`, `ServiceCallResponse`), JSON control frames (`serverInfo`, `advertise`, `unadvertise`, `subscribe`, `unsubscribe`, `advertiseServices`, `clientAdvertise`, `status`), loopback/origin/`Host`/`Sec-Fetch-*` validation, per-client panel-permit accounting, write/twist rate limiting, and fenced `.ros/pub` + leased `/cmd_vel` command dispatch state machines.
   - Prove panel-permit conservation, write-permission gating (`--allow-write`/`--allow-teleop`/`--allow-remote-write`), and fail-closed rejection of unlisted or `Twist` `clientPublish` topics.
2. **Proven `rattle/ros_mcp` (`deps = ["ros_bridge", "ros_cdr", "ros_catalog", "ros_rpc"]`):**
   - Port `mcp/mod.rs` and `mcp/transport.rs` protocol rules: JSON-RPC 2.0 request/response/notification/progress framing, Streamable HTTP `Host`/`Origin`/`Sec-Fetch-*`/`Mcp-Session-Id`/`Accept` validation, bounded 64-session table with 10-minute idle TTL + oldest-idle-session cap eviction, and per-session operation-permit accounting (zero mutex-poison panics).
   - Port `mcp/tools.rs`, `mcp/resources.rs`, and `mcp/resources/sample.rs`: compact meta-tool argument validation (`graph_list`, `topic_list`, `topic_info`, `topic_sample`, `topic_history`, `topic_publish`, `camera_snapshot`, `lease_status`, `service_call`, `action_start`, `action_cancel`, `action_status`, `teleop_cmd`, `estop`), `ros://` URI parsing and percent-escaping (single-robot and `--fleet`), sample JSON budget truncation (64 KiB default, 256 KiB cap) with omission reporting, and consistent `"untrusted": true` tagging on robot-controlled strings.
   - Port `mcp/fence.rs`: `(broadcast_identity, lease_epoch)` causal fence parsing/verification, `deadline_ms` local check, latched/history/replay null-fence rules, and read-only-by-default actuation gating.
3. **Transition wiring, proofs, and tests:**
   - Wire `rattle/ros_foxglove` and `rattle/ros_mcp` into `rs/moq-ros-rattle` and replace the hand-written protocol/state logic in `rs/moq-ros/src/foxglove*` and `rs/moq-ros/src/mcp/*`.
   - Port unit tests from `rs/moq-ros/src/foxglove/test.rs` and `rs/moq-ros/src/mcp/test.rs` into `tests/ros_foxglove.{rs,mjs}` and `tests/ros_mcp.{rs,mjs}` with adversarial origin/host/session-exhaustion/truncation/fence fixtures.
   - Prove with `snek prove --write --affected ros_foxglove ros_mcp` on Linux, publish via `just upload`, update `quest.toml`, and run `nix develop --command just ci --all`.

## Hosts

- linux - required for `snek prove --write` and `just upload`

## Required

- [Delete legacy .ros/cmd CommandKind::Publish and enforce .ros/pub + Foxglove write guards](/quest/m1/remove-legacy-cmd-publish.md) - defines the final `.ros/pub` and `--allow-remote-write` rules for Foxglove
- [Harden moq-ros mcp Streamable HTTP transport, snapshot decode bounds, and native Rust tests](/quest/m3/harden-mcp-http-and-snapshots.md) - defines the hardened MCP session, `Host`, and `Sec-Fetch-*` rules
- [Port ros/catalog, command/lease envelopes, DDS naming, and workspace schema resolution to native Rattle](/quest/m4/ros-catalog-and-command-core.md) - `rattle/ros_foxglove` and `rattle/ros_mcp` depend directly on `ros_catalog`
- [Port RPC rendezvous/proxy, media framing, motion/forwarder state, and CLI/TOML config cores to native Rattle](/quest/m4/ros-rpc-and-media-core.md) - `rattle/ros_foxglove` and `rattle/ros_mcp` depend directly on `ros_rpc`

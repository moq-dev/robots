# [M] ROS 2 Services and Actions over moq-socket

## Goal

Add first-class, zero-YAML support for both **ROS 2 Services** and **ROS 2 Actions** (including streaming feedback and cancellation) over standard `moq-lite-07` relays using the [`moq-socket`](https://github.com/moq-dev/moq/blob/main/drafts/draft-lcurley-moq-socket.md) rendezvous convention on hidden `.ros/srv/` and `.ros/act/` tracks, plus `moq-ros service` and `moq-ros action` CLI subcommands and cross-graph `moq-ros join` proxying.

Non-goals: upgrading the transport to native `kixel-00` `Service::Stream` (`DIAL`) tunnels (owned by `/quest/m3/kixel-native-transport.md`), or browser UI forms (owned by `/quest/m2/web-cockpit.md`).

## Plan

Decided 2026-12-30 with the maintainer (`/quest-plan`):

- **Ship Services and Actions on standard `moq-lite-07` via `moq-socket` first, then upgrade to native `kixel-00` `DIAL` in `m3`.** ✅ Works today against any `moq-relay`, MoQ CDN, or local `kixel` daemon without waiting on `moq 0.23` or `kixel` `m1` (rejected: blocking Services/Actions on `kixel-00`).

Implementation guidance:

1. **Auto-discovery & catalog advertising:**
   - Detect local DDS ROS 2 Services (`rq/<name>Request` + `rr/<name>Reply`) and Actions (`<name>/_action/{send_goal,get_result,cancel_goal,feedback,status}`) automatically and publish their names, request/response/goal/feedback/result types, and RIHS01 hashes in `ros/catalog`—zero YAML service allowlists or hardcoded participant identities.
2. **Transport abstraction (`rs/moq-ros/src/rpc/`):**
   - Implement a small, clean `RpcTransport` trait behind `moq-socket` (hidden `.server` / `.client` namespaces with replay protection, 64-bit incarnation, bounded accepted set, and reliable framed streams) so `m3/kixel-native-transport.md` swaps in `kixel-00` `Service::Stream` with zero changes to ROS framing.
   - **Service wire framing:** dial `<prefix>/.ros/srv/<escaped-service>`, send 1 framed CDR request (with RIHS01 hash header), read 1 framed CDR response (or typed error status), clean half-close.
   - **Action wire framing:** dial `<prefix>/.ros/act/<escaped-action>`, send goal CDR frame → receive accepted/rejected frame → receive 0..N streaming feedback CDR frames → receive terminal result CDR frame. Client stream reset / `CANCELLED` (or explicit cancel frame) triggers ROS 2 `_action/cancel_goal` on the robot cleanly!
3. **Bridge & CLI integration:**
   - `moq-ros up`: answers remote Service and Action dials against local DDS service/action servers, enforcing bounded concurrency and per-call timeouts.
   - `moq-ros join`: lazily exposes remote Services and Actions as local DDS service/action servers so remote `ros2 service call` and `ros2 action send_goal` work natively.
   - CLI subcommands (zero ROS install needed): `moq-ros service list|call <url> <srv> [json]` and `moq-ros action list|send_goal <url> <act> <json>` (streaming feedback JSON lines to stdout; `Ctrl-C` cancels the remote ROS 2 Action!).
4. **Verification:**
   - End-to-end tests over a local `moq-relay` covering: Service request/response, timeout and unknown-service errors, replay rejection of stale dials, Action goal → multi-step feedback → succeeded result, and mid-flight client disconnect / `Ctrl-C` cancelling the server-side ROS 2 Action.
   - Containerized ROS 2 integration test calling Turtlesim `/reset` + `/spawn` services and `/turtle1/rotate_absolute` Action across a MoQ relay.

## Required

- [Proven Rattle bidirectional CDR/XCDR codec (ros_cdr)](/quest/m0/ros-cdr-codec.md) - encodes/decodes Service and Action JSON ↔ CDR payloads in the CLI
- [Pure-Rust RTPS/DDS bridge and zero-config CLI (moq-ros up and join)](/quest/m1/dds-rtps-bridge.md) - provides DDS discovery, `ros/catalog`, and the `moq-ros` CLI

## Related

- [TypeScript and WASM SDK (@moq/ros)](/quest/m2/js-ros-sdk.md) - implements the matching browser Service/Action client over `moq-socket`
- [Native kixel-00 DIAL and MoqPush transport upgrade](/quest/m3/kixel-native-transport.md) - drops the +1 RTT `moq-socket` handshake when `kixel-00` is available

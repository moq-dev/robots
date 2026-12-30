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
   - **Service wire framing:** dial `<prefix>/.ros/srv/<escaped-service>`, send 1 framed CDR request carrying a RIHS01 hash header and a **mandatory** causal fence `{ expected_broadcast_identity, expected_lease_epoch }`, read 1 framed CDR response (or typed error status), clean half-close.
   - **Action wire framing:** dial `<prefix>/.ros/act/<escaped-action>`, send goal CDR frame carrying a RIHS01 hash header and a **mandatory** causal fence `{ expected_broadcast_identity, expected_lease_epoch }` → receive accepted/rejected frame → receive 0..N streaming feedback CDR frames → receive terminal result CDR frame. Client stream reset / `CANCELLED` (or explicit cancel frame) triggers ROS 2 `_action/cancel_goal` on the robot cleanly!
   - **Acknowledged fenced topic publish (`<prefix>/.ros/pub/<escaped-topic>`):** reuse the same 1-request/1-response `RpcTransport` framing with a RIHS01 hash and **mandatory** causal fence to publish a single non-motion CDR payload. Enforced **deny-by-default** on `moq-ros up` against an explicit `moq-ros.toml` publish allowlist (surfaced in `ros/catalog`, while leaving human `--command-path` broadcasts zero-YAML), returning an explicit `OK` or typed error frame (`TOPIC_NOT_PUBLISHABLE`, `ESTOP_ACTIVE`, `ROBOT_RESTARTED`, `LEASE_HELD`, `STALE_FENCE`) so callers such as `moq-ros mcp --allow-write` (which hold no command-broadcast publish grant) receive authoritative robot-side confirmation and cannot publish unlisted motion topics.
   - **Mandatory robot-side atomic fence enforcement (`moq-ros up`):** on **every** Service, Action, and `.ros/pub` dial, `moq-ros up` derives the caller's verified `<operator-id>` strictly from the `moq-socket` callback `.client/<dialer>` (or `kixel-00` verified metadata, matching `<prefix>/.ros/cmd/.../<operator-id>`) and checks atomically immediately before dispatching to local DDS: valid fence present, `estop == false`, `broadcast_identity == expected_broadcast_identity`, `lease_epoch == expected_lease_epoch`, and no *other* verified operator holds the active lease (`owner.is_none() || owner == Some(verified_dialer)`). On missing or mismatched fence, refuse with typed error (`ESTOP_ACTIVE`, `ROBOT_RESTARTED`, `LEASE_HELD`, or `STALE_FENCE`) carrying the robot's fresh `<prefix>/ros` `lease` snapshot. For every accepted Action, `moq-ros up` automatically triggers local `_action/cancel_goal` if E-stop latches or another verified operator claims the lease while the Action is in flight.
3. **Bridge & CLI integration:**
   - `moq-ros up`: answers remote Service, Action, and allowlisted `.ros/pub` dials against local DDS, enforcing bounded concurrency, per-call timeouts, mandatory causal fences, and the deny-by-default `.ros/pub` allowlist.
   - `moq-ros join`: lazily exposes remote Services and Actions as local DDS service/action servers (auto-populating `{ expected_broadcast_identity, expected_lease_epoch }` from `<prefix>/ros` `lease`) so remote `ros2 service call` and `ros2 action send_goal` work natively.
   - CLI subcommands (zero ROS install needed): `moq-ros service list|call <url> <srv> [json]` and `moq-ros action list|send_goal <url> <act> <json>` (auto-populating the mandatory causal fence from `<prefix>/ros` `lease`, with optional `--lease-epoch` override; streaming feedback JSON lines to stdout; `Ctrl-C` cancels the remote ROS 2 Action!).
4. **Verification:**
   - End-to-end tests over a local `moq-relay` covering: Service request/response, timeout and unknown-service errors, replay rejection of stale dials, mandatory robot-side fence rejection (missing fence, `STALE_FENCE`, `ESTOP_ACTIVE`, `LEASE_HELD`, `ROBOT_RESTARTED`) returning the fresh lease snapshot, `.ros/pub` deny-by-default rejection (`TOPIC_NOT_PUBLISHABLE`) vs. allowlisted `OK`, Action goal → multi-step feedback → succeeded result, automatic robot-side Action cancellation on E-stop or higher-rank human takeover, and mid-flight client disconnect / `Ctrl-C` cancelling the server-side ROS 2 Action.
   - Containerized ROS 2 integration test calling Turtlesim `/reset` + `/spawn` services and `/turtle1/rotate_absolute` Action across a MoQ relay.

## Required

- [Proven Rattle bidirectional CDR/XCDR codec (ros_cdr)](/quest/m0/ros-cdr-codec.md) - encodes/decodes Service and Action JSON ↔ CDR payloads in the CLI
- [Pure-Rust RTPS/DDS bridge and zero-config CLI (moq-ros up and join)](/quest/m1/dds-rtps-bridge.md) - provides DDS discovery, `ros/catalog`, and the `moq-ros` CLI

## Related

- [TypeScript and WASM SDK (@moq/ros)](/quest/m2/js-ros-sdk.md) - implements the matching browser Service/Action client over `moq-socket`
- [Native kixel-00 DIAL and MoqPush transport upgrade](/quest/m3/kixel-native-transport.md) - drops the +1 RTT `moq-socket` handshake when `kixel-00` is available

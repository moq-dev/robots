# [S] Fix MoQ client lifecycle, URL schemes, token rotation, and cockpit archive playback

## Goal

Fix the verified non-wire-breaking MoQ session, auth-rotation, and browser archive-playback gaps across `rs/moq-ros`, `js/ros`, and `js/cockpit`: align `RelayUrl::parse` with `moq-tokio`'s real URL schemes, close sessions cleanly on exit and tag `SETUP` `implementation`, support live JWT token rotation without reconnecting, pin Foxglove camera follows to the robot's identity, and switch cockpit live↔DVR scrubbing onto `@moq/watch`'s `Watch.Archive` / shared connection instead of tearing down and redialing QUIC.

Non-goals: changing wire schemas or broadcast paths (handled in `/quest/m1/content-addressed-schema-tracks.md` and `/quest/m1/single-broadcast-media-catalog-tracks.md`), track compression/batching/datagram policies (handled in `/quest/m1/moq-track-policy-compression-and-batching.md`), deferring `.ros/cmd` broadcasts or `cmd_vel` subscriptions (all teleop clients wait on `cmd_vel` demand pre-claim and unclaimed cockpit E-stop relies on an already-live subscription for zero-delay stop), disabling reconnect on `moq-net` (which already fails fast before first session establishment and uses reconnect for GOAWAY handover), or `moq-socket` RPC redesign (left as-is until `kixel-00` `DIAL` in `/quest/m3/kixel-native-transport.md`).

## Plan

Decided 2027-01-02 with the maintainer (`/quest-plan` MoQ audit):

- **Land all non-wire-breaking MoQ client, URL-scheme, auth-rotation, and cockpit archive fixes in one parallel `[S]` quest that does not block `v0.1.0`.** ✅ Stops `RelayUrl::parse` from accepting broken schemes (`quic://`, `moq://`) and rejecting valid ones (`moql://`, `ws://`, `wss://`, `unix://`), closes QUIC/MoQ sessions cleanly on exit with `SETUP` `implementation` diagnostics, allows seamless in-band JWT rotation on long-running robot and cockpit sessions, closes Foxglove's unpinned camera follow until single-broadcast consolidation lands, and eliminates QUIC reconnect latency when scrubbing between live and DVR in `<moq-ros>` (rejected: bundling non-breaking client fixes behind wire-break release gates; deferring `.ros/cmd` / `cmd_vel` subscriptions which breaks client pre-claim waits and delays unclaimed E-stop; setting `with_reconnect(false)` which breaks GOAWAY handover on long CLI runs).

Implementation guidance:

1. **Fix `RelayUrl::parse` schemes (`rs/moq-ros/src/lib.rs`):**
   - Accept the exact schemes supported by `moq-tokio`'s `Client` (`http`, `https`, `moql`, `moqt`, `ws`, `wss`, `tcp`, `tls`, `unix`), removing invalid `quic` and `moq` schemes that currently pass `RelayUrl::parse` and fail later in `moq-tokio`, and add unit tests for each accepted/rejected scheme (including `unix://` socket paths for local `kixel` daemons).
2. **Graceful session shutdown and `SETUP` `implementation` (`rs/moq-ros/src/{lib,cli/mod,bag/archive,foxglove,mcp/mod}.rs`):**
   - Call `Connection::close().await` / `Client::close().await` cleanly on shutdown across `up`, `join`, `record`, `replay`, `foxglove`, `mcp`, and relay-backed CLI subcommands so peers receive an explicit MoQ/QUIC close rather than an abrupt timeout. (Keep `moq-net`'s default reconnect enabled so initial dial/auth failures still fail fast while established long-running commands survive relay GOAWAY.)
   - Set `SETUP` `implementation` to `format!("moq-ros/{}", env!("CARGO_PKG_VERSION"))` on `moq-tokio` clients (and mirror in `@moq/ros` where `@moq/net` exposes it) for relay/observability diagnostics.
3. **Live JWT token rotation (`rs/moq-ros/src/lib.rs`, `js/ros/src/robot.ts`, `js/cockpit/src/embed.ts`):**
   - Add optional `--token-file <path>` (or SIGHUP/file-watch reload) wired into `moq-tokio`'s `Connection::tokens()` in-band Auth stream (`moq-lite-07`) so long-lived `up`, `join`, `record`, `foxglove`, and `mcp` processes rotate expiring JWTs without dropping QUIC sessions or latching E-stop.
   - Expose a reactive token source (`Signal<readonly string[]>` / `tokens` option) in `@moq/ros` and `<moq-ros>` forwarded to `@moq/net` `Connection`.
4. **Pin Foxglove camera follow & switch cockpit DVR onto `Watch.Archive` (`rs/moq-ros/src/foxglove.rs`, `js/cockpit/src/embed.ts`, `js/cockpit/src/cameras.ts`):**
   - Pin `foxglove.rs`'s `bridge.remote.follow(camera.track, Some(identity))` to the robot's broadcast identity until `/quest/m1/single-broadcast-media-catalog-tracks.md` replaces sibling camera follows with tracks on the robot broadcast.
   - Update `js/cockpit/src/embed.ts` and `cameras.ts` to keep the live `@moq/net` `Connection` alive across live↔DVR scrubbing and use `@moq/watch`'s `Watch.Archive` (reusing the shared connection/origin when live and archive share an endpoint, or keeping the live connection warm without tearing down teleop/control when inspecting archive history).
5. **Verification:**
   - Add unit/integration tests for: `RelayUrl::parse` scheme acceptance/rejection (`moql`, `ws`, `wss`, `unix` accepted; `quic`, `moq` rejected), graceful `Connection::close` on exit, in-band JWT token rotation keeping a live session uninterrupted, pinned Foxglove camera identity check, and cockpit live↔archive toggle without closing a borrowed live connection.
   - Run `nix develop --command just ci`.

## Related

- [Fix Zenoh proxy panics, separate E-stop control plane, drain shutdowns, and harden RPC dispatch](/quest/m1/bridge-control-plane-and-rpc-safety.md) - touches overlapping `run_up` shutdown handling
- [Harden @moq/ros framing and WASM init, cockpit E-stop preemption, and moq-ros mcp bounds](/quest/m2/js-cockpit-estop-and-mcp-hardening.md) - keeps cockpit E-stop preemption intact alongside `Watch.Archive` updates
- [Consolidate robot cameras and audio into the single ros broadcast as named Hang catalog tracks](/quest/m1/single-broadcast-media-catalog-tracks.md) - supersedes Foxglove's sibling camera follow once single-broadcast media lands

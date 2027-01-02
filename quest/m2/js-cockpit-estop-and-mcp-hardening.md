# [M] Harden @moq/ros framing and WASM init, cockpit E-stop preemption, and moq-ros mcp bounds

## Goal

Fix the verified browser safety, packaging, and MCP DoS/resource bugs before `v0.1.0`: eliminate top-level `await` WASM initialization in `@moq/ros`, unify bounded frame reading across `topic`/`live`/`rpc` (fixing `payloadOf()` unsliced EOF and eager `frame.readAll()` allocations), make `<moq-ros>` E-stop preempt an in-flight `Release` immediately and match its `Space` shortcut label, and close `moq-ros mcp`'s duplicate live camera subscription, per-session subscription exhaustion, unbounded HTTP/1.1 keep-alive connections, `teleop_cmd` heartbeat/TTL race, and 64 MiB vs 16 MiB `sample.rs` mismatch.

Non-goals: rewriting `rs/moq-ros/src/mcp/` into native Rattle (handled in `/quest/m4/foxglove-and-mcp-protocol-core.md`) or changing wire schemas (handled in `/quest/m0/rattle-lease-grant-and-sha256-keys.md`).

## Plan

Decided 2027-01-02 with the maintainer (`/quest-plan` post-audit):

- **Fix the JS SDK/cockpit safety & `esm.sh` packaging issues alongside the remaining `moq-ros mcp` resource/subscription bounds in one `m2` quest gating `v0.1.0` (`m2/first-release-setup.md`).** ✅ Prevents a 5–60 s cockpit E-stop stall during `Release`, removes a bundler/`esm.sh` top-level-`await` pitfall before the first npm release, closes 256 MiB eager header allocations in `rpc.ts`, and fixes real live-camera double-subscribing and HTTP session DoS holes in `mcp` (rejected: shipping `v0.1.0` with blocked E-stop and TLA `"sideEffects": false` contradiction; splitting small JS and MCP fixes across separate release-gating quests).

Implementation guidance:

1. **`@moq/ros` framing, WASM init, and teleop fixes (`js/ros/`):**
   - **Unified bounded frame reader (`js/ros/src/{topic,live,rpc}.ts`):** extract one `readBoundedFrame(frame, limit, signal)` helper that checks `frame.size > limit`, collects received chunks and joins them once into an exact-size buffer (no repeated doubling and copying), rejects chunk overflows (`used + chunk.length > frame.size`) as a typed protocol error instead of swallowing via `.catch(() => undefined)`, and checks `used === frame.size` / returns `buffer.subarray(0, used)` on EOF (fixing `topic.ts:234`'s trailing zero-padded slack bytes). Use it across `topic.ts`, `rpc.ts:367` (closing up to 256 MiB eager header allocation), and `live.ts:142`.
   - **Remove top-level `await` WASM init (`js/ros/src/core.ts:36-50`, `js/ros/package.json:14`):** eliminate module-import `bridge = await core.ros_bridge()` (which contradicts `"sideEffects": false`, breaks CJS/bundler/`esm.sh` edge cases, and leaves `loadedBridge()` wedged after a transient fetch failure). Initialize lazily with retry-on-failure (making `operatorKey` async or exposing an explicit `Core.load()`/`ready()` boundary that `Robot.connect()` awaits automatically), and fix `parseCommandPath` (`core.ts:184-191`) when `at < 0`.
   - **Teleop & typed-array fixes:** in `js/ros/src/teleop.ts:480`, check `lease.rank !== this.rank` in `released` so closing a lower-rank claim doesn't stall for a full `ttl_ms` when the same operator holds a higher-rank lease; in `js/ros/src/message.ts:119-121`, reject signed/unsigned typed-array mismatches (`Uint8Array` for `int8[]`, `Int8Array` for `uint8[]`) consistently with plain JS arrays instead of silently reinterpreting two's-complement bytes.
2. **`<moq-ros>` cockpit E-stop & shortcut safety (`js/cockpit/src/{embed,drive}.ts`):**
   - **Preempt `Release` on `E-stop` (`embed.ts:125-133`, `drive.ts:31-58`):** clicking `E-stop` while `teleop.close()` is waiting on a release echo must **immediately** transmit `estop` (never waiting up to `ttl_ms` / 60 s for `close()` to time out), cancel/abandon the pending release wait cleanly, and keep `drive.ts`'s `session` signal synchronized with the active handle.
   - **Honest `Space` E-stop UX (`drive.ts:112, 169-174`):** either enable `Space` outside editable/button elements whenever a robot is connected with teleop enabled, or dynamically reflect whether `Space` is active on the button label so an operator monitoring an autonomous/remote run is never misled by a dead `"■ E-stop · Space"` cue.
3. **`moq-ros mcp` resource, keep-alive, and teleop fixes (`rs/moq-ros/src/mcp/`):**
   - **Live `camera_snapshot` single subscription & bounded buffer (`mcp/resources/camera.rs:40, 135-141, 148, 191-193`):** pass the already-open `subscriber` from `subscribe_camera` into `pictures()` instead of keeping an unread `_live` subscriber alive while opening a second subscription; replace the 3 MiB per-frame zeroed `vec![0; ...]` with a growable bounded `Write` adapter; return a clear busy error instead of raw `"no permits available"` when `DECODERS` is saturated.
   - **Per-session subscription cap & HTTP idle keep-alive bound (`mcp/resources.rs:94`, `mcp/transport.rs:482-495, 529-534`):** cap `resources/subscribe` per HTTP session (e.g., `PER_SESSION = 32` out of 64 global) so one session cannot exhaust subscriptions for others; add an idle keep-alive timeout (or bound idle connections) in `serve()` so 128 idle HTTP/1.1 keep-alive connections cannot pin all connection slots.
   - **`teleop_cmd` heartbeat/TTL safety & `--fleet` cleanup (`mcp/fence.rs:182, 326-398`):** either emit heartbeats during `teleop_cmd` motion or enforce an RTT-safe `duration_ms` margin (e.g., `duration_ms <= ttl_ms / 2` with a clear error) so the robot's dead-man timer cannot trip mid-command; verify `Commands::ready(true)` (`fence.rs:182`) checks `velocity.priority().is_some()` before awaiting `priority_changed()` (adding a sequential two-`teleop_cmd` test); prune idle/failed `--fleet` entries from `bridge.commands`.
   - **Align `sample.rs` cap (`mcp/resources/sample.rs:29, 127-131`):** cap raw frame reads to `ros_cdr::MAX_PAYLOAD_BYTES` (16 MiB) — or use `cdr_to_json_metadata` for oversized bulk fields — instead of buffering 64 MiB frames only for `cdr_to_json` to reject them.
4. **Verification:**
   - Add unit/integration tests covering: `readBoundedFrame` early EOF truncation & overflow error, a before/after benchmark of it on 1 MiB and 10 MiB chunked frames, `@moq/ros` lazy WASM load & tarball/ESM import, cockpit `E-stop` firing immediately during a stalled `Release` (asserting `< 500 ms` delivery, never `ttl_ms`), `mcp` live `camera_snapshot` opening exactly one video track subscription, per-session subscription exhaustion isolation, idle keep-alive connection reclamation, and two sequential `teleop_cmd` calls reusing `bridge.commands`.
   - Run `nix develop --command just ci`.

## Related

- [Port Foxglove WebSocket and MCP Streamable HTTP/JSON-RPC protocol cores to native Rattle](/quest/m4/foxglove-and-mcp-protocol-core.md) - inherits these hardened MCP session/subscription/fence rules
- [Echo grant_id in LeaseSnapshot and CmdVelFrame and switch operator_key to SHA-256](/quest/m0/rattle-lease-grant-and-sha256-keys.md) - updates `js/ros/src/teleop.ts` and `rs/moq-ros/src/mcp/fence.rs` lease checks

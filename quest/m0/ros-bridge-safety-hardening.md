# [S] Harden ros_bridge paths, prefix matching, lease monotonicity, and bindings hygiene

## Goal

Close verified path-validation, allowlist, lease, and snapshot-accounting gaps in `rattle/ros_bridge`, tighten its MIR proofs, and fix build/format coverage gaps in `rs/moq-ros-rattle` and `quest.toml`.

Non-goals: changing live DDS/MoQ runtime transport in `rs/moq-ros-dds` (owned by PR #8 / `m1`) or modifying `ros_cdr` / `ros_schema` internals.

## Plan

Decided 2026-12-31 with the maintainer (`/quest-plan`):

- **Delete dead `Lease.expired_owner_rank` and replace `PolicyOverride`'s `force_datagram`/`force_reliable` booleans with a `TransportOverride` enum.** ✅ Removes write-only dead state (`estop_rank` already enforces post-timeout/disconnect/estop rank fencing) and makes contradictory transport overrides unrepresentable while `m0` is still pre-consumer (rejected: keeping legacy struct fields and only adding runtime rejection).
- **Scope as an independent parallel `m0` quest linked via `## Related`.** ✅ Lands cleanly alongside `ros-cdr-rewrite` and `ros-schema-parser-hardening` without blocking PR #8 (rejected: deferring bridge hardening or gating `m1` via `## Required`).

Implementation guidance:

1. **Path validation & MIR proofs (`rattle/ros_bridge/src/paths.rt`, `specs/Lib.antt`, `proofs/`):**
   - Decode `%XX` sequences inside `check_path` / `valid_prefix` and reject percent-encoded navigation (`%2e`, `%2e%2e`), encoded path separators (`%2f`, `%5c`), control characters (`0x00..=0x1f`, `0x7f` DEL), and invalid UTF-8 bytes so inputs like `fleet/%2e%2e/other` and `fleet/%00/bot` fail closed everywhere (`check_path`, `broadcast_path`, `track_path`, `service_path`, `action_path`, `publish_path`, `camera_path`, `command_path`).
   - Reject raw `0x7f` (DEL) consistently in `check_path`, `canonical_topic`, `escape_topic`, and `unescape_topic`.
   - Add MIR postconditions proving `check_path` rejects empty, oversized, over-deep, navigation, and control-char inputs and proving `escape_topic` / `unescape_topic` output bounds.
2. **QoS prefix matching, override enum, and snapshot accounting (`rattle/ros_bridge/src/qos.rt`):**
   - Fix `prefix_matches` to fail closed when `prefix.is_empty()` (currently `prefix_matches(b"/cmd_vel", b"")` returns `true`, turning an accidental empty allowlist entry into a wildcard for every absolute ROS topic).
   - Replace `PolicyOverride`'s `force_datagram: bool` + `force_reliable: bool` with a `TransportOverride` enum (`Inherit`, `Datagram`, `Reliable`), updating MIR postconditions to preserve safety-critical/latched invariants.
   - Fix `snapshot_replace` to reject `snapshot.writers == 0`, `old_frames > snapshot.frames`, `old_bytes > snapshot.bytes`, and `snapshot.writers > max_writers` (passing `max_writers`) instead of silently saturating, and prove non-underflow and `snapshot_add`/`snapshot_remove` accounting invariants in MIR.
3. **Lease dead-state & monotonic-clock hardening (`rattle/ros_bridge/src/lease.rt`):**
   - Remove the write-only `expired_owner_rank` field from `Lease` (and its unused parameter/postconditions on `transition`, `estop`, `timeout`, `disconnect`, `release`).
   - Reject regressed timestamps (`now < state.last_heartbeat`) in `heartbeat`, `admit_cmd_at`, `claim`, `release`, `timeout`, and `disconnect` so an out-of-order clock can never rewind `last_heartbeat` or bypass expiry checks, and prove `state.last_heartbeat <= result.state.last_heartbeat` on accepted heartbeats.
4. **Bindings & CI hygiene (`rs/moq-ros-rattle/build.rs`, `quest.toml`):**
   - Watch `../../rattle/sha256/mir` in `rs/moq-ros-rattle/build.rs` (transitive dependency of `ros_schema`) and recurse into subdirectories when rewriting generated `.rs` files in `OUT_DIR`.
   - Add `schemas/**` to `[tests.format]` `paths` in `quest.toml` and include `schemas` in its `biome check` command.
5. **Verification:**
   - Update `tests/ros_bridge.rs`, `tests/ros_bridge.mjs`, and `rs/moq-ros-rattle/tests/exports.rs` with Rust/WASM parity tests covering percent-encoded traversal/separators/NUL/DEL/invalid-UTF-8 prefixes, fail-closed empty `prefix_matches`, `TransportOverride`, `snapshot_replace` zero-writer/underflow rejection, regressed clock rejection in `heartbeat`/`admit_cmd_at`/`claim`/`timeout`, and randomized lease sequences.
   - Regenerate `rattle/ros_bridge/mir/` on Linux with `snek prove --write --affected ros_bridge` and publish with `snek upload`.

## Hosts

- linux - Rattle MIR proof regeneration (`snek prove --write --affected ros_bridge`) requires Linux x86-64 or ARM64

## Related

- [Zero-ROS remote CLI (topic list, echo, pub, hz)](/quest/m1/remote-cli.md) - uses `ros_bridge` path and lease bindings
- [ROS 2 Services and Actions over moq-socket](/quest/m1/services-and-actions.md) - uses `ros_bridge` path and prefix-matching helpers for `.ros/srv`, `.ros/act`, and `.ros/pub`
- [TypeScript and WASM SDK (@moq/ros)](/quest/m2/js-ros-sdk.md) - consumes the cleaned-up `Lease` and `PolicyOverride` WASM bindings

# [S] Clean up ros_bridge path, lease, and policy APIs

## Goal

Replace `rattle/ros_bridge`'s $O(N^2)$ byte-at-a-time path API and fix its prefix validation and `claim()` timeout semantics so Rust (`mir2rs`) and browser WASM (`snek js`) callers can use `ros_bridge` cleanly without FFI overhead, dead helpers, or caller footguns—while preserving every proven safety invariant.

Non-goals: adding network/DDS IO (owned by `/quest/m1/dds-rtps-bridge.md`) or moving `lease`/`demand`/`qos` state machines out of Rattle.

## Plan

Decided 2026-12-30 with the maintainer (`/quest-plan` after 24h audit):

- **Keep `lease`, `demand`, and `qos` policy/snapshot-accounting invariants in proven Rattle; replace byte-stepping `path_byte_at` with clean `String`-returning path builders and prune dead/trivial FFI glue.** ✅ Removes $O(N^2)$ per-byte WASM arena copying and trivial FFI wrappers while preserving formal panic-freedom and teleop/latched safety proofs (rejected: keeping byte-at-a-time `path_byte_at`; moving `ros_bridge` out of Rattle).
- **Allow an empty root prefix (`""`) in the `ros_bridge` wire path contract.** ✅ Emits `ros`, `ros/t/<escaped>`, `cam/<name>.hang`, and `.ros/...` directly at the relay root for zero-config single-robot deployments instead of forcing a synthetic prefix (rejected: keeping a non-empty prefix requirement; having the CLI inject a default prefix like `robot`).

Implementation guidance:

- **Single-pass `String`-returning path builders (`paths.rt`):**
  - Replace `path_byte_at`, `escape_byte_at`, `decode_escape`, and dead `escape_code`/`unescape_code` (whose `if`/`else` branches were identical) with single-pass `fallible_allocations` functions returning bounded `String` (empty on invalid input or OOM, or `Option<String>` if cleanly supported by both `mir2rs` and `snek js`) for `escape_topic`, `unescape_topic`, `broadcast_path`, `track_path`, `service_path`, `action_path`, `publish_path`, `camera_path`, `command_path`, and `unranked_command_path`.
  - Keep `rattle/ros_bridge/specs/Allows.antt` fail-closed (`("", no_more)` default), granting `fallible_allocations` strictly to the allocating path-builder/unescape functions while leaving `demand.rt`, `qos.rt`, and `lease.rt` zero-allocation.
  - Validate `prefix` inside every path builder (never emitting unvalidated prefixes like `../evil/ros/t/%2Fscan`).
- **Prefix contract consistency (`check_path`):**
  - Support empty root prefixes (`""` → `ros`, `ros/t/<escaped>`, `cam/<name>.hang`, `.ros/...`) for single-robot deployments without a fleet prefix.
  - Define consistent, fail-closed handling for leading-slash prefixes (either normalize a single leading `/` consistently with CLI `--prefix /bot42` or reject leading `/` explicitly and align CLI normalization before calling `ros_bridge`), and enforce canonical `rank-<n>` formatting (`parse_command_path` and `command_path` agree on rank `0`).
- **Eliminate `claim()` timeout ambiguity (`lease.rt`):**
  - Fix `claim()` when an existing lease has already timed out so it does not return `accepted: true` for the caller's claim while actually setting `owner: 0` and `LeaseEvent::Timeout` (for example, split `accepted` vs. `state_changed` or return `accepted: false` with the timeout transition applied, preserving all MIR postconditions: monotonic `lease_epoch`, `estop == true`, `estop_rank >= max(owner_rank, verified_owner_rank)`, and `emit_zero_twist == true`).
- **Prune trivial FFI glue (`demand.rt`, `qos.rt`):**
  - Remove `demand::loop_allowed` (1-line `origin != bridge`) and single-prefix `qos::topic_allowed` / `qos::policy_for_topic` (multi-prefix allow/deny matching belongs in the Rust/TS config layer). Retain `demand_step`/`demand_actions`, `policy`/`policy_with_override`, and bounded latched-snapshot accounting (`snapshot_within_bounds`, `snapshot_add`, `snapshot_replace`, `snapshot_remove`).
- **Verification:**
  - Regenerate `rattle/ros_bridge/mir/` on Linux (`snek prove --write --affected ros_bridge`), publish updated MIR (`snek upload`), and update `rattle/ros_bridge/README.md`'s `<!-- proven -->` table.
  - Update Rust (`tests/ros_bridge.rs`) and WASM (`tests/ros_bridge.mjs`) parity suites to cover single-pass path emission, OOM injection on the allocating path builders, invalid prefix rejection (`../evil`), empty-prefix root paths, and `claim()` against an expired lease.

## Related

- [Shared build-time Rust bindings for Rattle crates (moq-ros-rattle)](/quest/m0/rust-rattle-bindings.md) - consumes `ros_bridge` in the Rust workspace
- [Pure-Rust RTPS/DDS bridge and zero-config CLI (moq-ros up and join)](/quest/m1/dds-rtps-bridge.md) - Rust IO shell driving `ros_bridge`
- [TypeScript and WASM SDK (@moq/ros)](/quest/m2/js-ros-sdk.md) - browser consumer driving `ros_bridge` via `snek js`

## Hosts

- linux - Rattle proving requires x86-64 or ARM64 Linux

# [M] Echo grant_id in LeaseSnapshot and CmdVelFrame and switch operator_key to SHA-256

## Goal

Close the remaining pre-`v0.1.0` teleop fencing and operator-key collision gaps in `rattle/ros_bridge`, `schemas/ros-command.v1.schema.json`, `rs/`, and `js/ros/`: echo the active `grant_id` in `ros/lease` snapshots, verify `grant_id` in `CmdVelFrame` / `admit_cmd_at`, require a non-zero `grant_id` on `claim`/`takeover`/`heartbeat`/`release`, replace unkeyed 64-bit FNV-1a `operator_key` with truncated SHA-256 (deleting the unbounded `operator_ids` maps in `rs/moq-ros-dds`), and update all four operator clients (`cli`, `foxglove`, `mcp`, `js/ros`) to check `grant_id` on lease echoes before driving.

Non-goals: changing relay-level `.ros/cmd/**` path authorization, adding cryptographic signatures to datagrams, or changing MRPC frame layouts.

## Plan

Decided 2027-01-02 with the maintainer (`/quest-plan` post-audit):

- **Echo `grant_id` in `LeaseSnapshot`, check `grant_id` in `CmdVelFrame`/`admit_cmd_at`, require non-zero `grant_id` on `claim`/`takeover`/`heartbeat`/`release`, replace FNV-1a `operator_key` with truncated SHA-256 (deleting unbounded `operator_ids` maps), and gate `v0.1.0` on it.** ✅ Makes same-operator claim-race velocity injection unrepresentable (today two sessions sharing `(operator, rank)` racing from epoch `E` both see `(epoch == E+1, owner, rank)` match and the loser streams `/cmd_vel` under the winner's epoch), eliminates unkeyed FNV-1a collisions using the already-pinned `[external.sha256]` crate, and removes unbounded `BTreeMap<String, u64>` growth in `bridge.rs` before `v0.1.0` freezes wire formats (rejected: echoing `grant_id` in `LeaseSnapshot` only; keeping unkeyed FNV-1a and untagged `grant_id: None` sessions).

Implementation guidance:

1. **Proven `rattle/ros_bridge` lease & key updates (`rattle/ros_bridge/`):**
   - Add `deps = ["sha256"]` in `rattle/ros_bridge/snek.toml` (consuming root `snek.toml`'s pinned `[external.sha256]`) and replace FNV-1a in `rattle/ros_bridge/src/lease.rt:28-35` (`operator_key`) with `u64::from_be_bytes(sha256(operator)[0..8])`, returning `1` if the truncated digest is `0` so the proven `result >= 1` invariant holds.
   - Make `grant_id` mandatory (`grant_id != 0`, rejecting `0` / untagged legacy sessions) in `claim`/`takeover`/`heartbeat`/`release` (`rattle/ros_bridge/src/lease.rt:87-94, 116-140, 176-197`), removing the pre-`v0.1.0` legacy `grant_id == 0` fallback.
   - Extend `admit_cmd_at(state, operator, rank, epoch, grant_id, now)` (`lease.rt:244-257`) to require `grant_id != 0 && grant_id == state.grant_id` in addition to `owner`, `rank`, `epoch`, and `now`, proving in `rattle/ros_bridge/proofs/Invariants.antt` that a mismatched `grant_id` can never admit motion.
2. **Wire schemas & `CmdVelFrame` (`schemas/`, `rs/moq-ros-dds/`, `rs/moq-ros/`, `js/ros/`, `tests/ros_interop.sh`):**
   - Require `grant_id` (`integer`, `minimum: 1`, `maximum: 18446744073709551615`) on `claim`, `takeover`, `heartbeat`, and `release` in `schemas/ros-command.v1.schema.json`, update the schema's `cmd_vel` header description from 8 bytes to 16 bytes little-endian, update `tests/ros_interop.sh:35` (which asserts the schema's header description text), and update `tests/fixtures/ros_command/{valid,invalid}.jsonl`.
   - Add `grant_id: u64` (`0` when unowned/released/stopped) to `LeaseSnapshot` across `rs/moq-ros-dds/src/relay.rs`, `rs/moq-ros/src/rpc/mod.rs`, `rs/moq-ros/src/lib.rs`, `js/ros/src/lease.ts`, and `js/ros/test/` (and ensure `quest/m4/ros-catalog-and-command-core.md`'s `schemas/ros-lease.v1.schema.json` reflects it).
   - Extend `CmdVelFrame` (`rs/moq-ros-dds/src/relay.rs:94-135`, `rs/moq-ros/src/lib.rs`, `js/ros/src/teleop.ts:615`) from an 8-byte little-endian header (`epoch`) to a **16-byte little-endian** header (`epoch: u64 LE || grant_id: u64 LE || cdr`), preserving little-endian byte order and failing closed on `< 21` bytes (16-byte header + at least 5 bytes of encapsulated CDR, matching the existing `8 + 5 = 13` rule) or `grant_id == 0`.
   - Delete the unbounded `operator_ids: BTreeMap<String, u64>` caches in `rs/moq-ros-dds/src/bridge.rs:102, 235-239, 614, 653-657`; compute `operator_key` directly via proven `rattle/ros_bridge::operator_key`.
   - Update the wire/owner documentation in `rs/moq-ros-dds/README.md:19-41` and `rattle/ros_bridge/README.md:12` to reflect the 16-byte little-endian `cmd_vel` header, mandatory `grant_id`, and truncated SHA-256 `operator_key`.
3. **Update all five operator clients to verify `lease.grant_id == my_grant_id`:**
   - Update `rs/moq-ros/src/cli/mod.rs`, `rs/moq-ros/src/foxglove/write.rs`, `rs/moq-ros/src/mcp/fence.rs`, `rs/moq-ros/examples/bench_operator.rs`, and `js/ros/src/teleop.ts` so a claiming session only transitions to active when `lease.epoch == expected && lease.owner == owner && lease.rank == rank && lease.grant_id == my_grant_id`, and includes `my_grant_id` in every `CmdVelFrame`.
   - Update SHA-256 `operator_key` test vectors in `tests/ros_bridge.{rs,mjs}`, `rs/moq-ros-rattle/tests/exports.rs`, and `js/ros/test/lease.test.ts`.
4. **Verification:**
   - Add regression tests (both unit/model-check in `js/ros/test/teleop.test.ts` and live bridge tests in `rs/moq-ros/src/motion_test.rs`) proving that when two sessions with the exact same `(operator, rank)` race to claim epoch `E`, the loser recognizes `lease.grant_id != its_grant_id`, does not transition to active, and any spoofed `CmdVelFrame` carrying the loser's `grant_id` is rejected by `admit_cmd_at`.
   - Regenerate `rattle/ros_bridge/mir/` (`snek prove --write --affected ros_bridge`), publish via `just upload`, verify `snek upload --check`, and run `nix develop --command just ci --all`.

## Hosts

- linux - required for `snek prove --write` and `just upload`

## Related

- [Port ros/catalog, command/lease envelopes, DDS naming, and workspace schema resolution to native Rattle](/quest/m4/ros-catalog-and-command-core.md) - models `ros-lease.v1.schema.json` and `CmdVelFrame` in native Rattle

# [M] Fence teleop lease releases by per-claim grant ID

## Goal

Fence teleop lease releases, heartbeats, and cross-rank motion admission inside the proven `rattle/ros_bridge` kernel using an explicit per-claim `grant_id` nonce, optional `expected_lease_epoch`, and rank check, so an aborting, timing-out, or closing operator session can only release its own grant and never terminate or drive under another concurrent session of the same operator, while deleting the Rust-only `stale()` guard and updating all lease clients.

Non-goals: changing the binary `cmd_vel` datagram wire format (`lease_epoch || raw CDR`), adding `grant_id` to `ros/lease` snapshots (echoing `grant_id` on `ros/lease` or tagging `cmd_vel` datagrams with `grant_id` for two simultaneous publishers sharing the exact same `<prefix>/.ros/cmd/rank-<n>/<operator>` path is out of scope), or changing relay command-path authorization.

## Plan

Decided 2027-01-01 with the maintainer (`/quest-import` triage of `#52`):

- **Add an optional non-zero `grant_id` claim nonce to `schemas/ros-command.v1.schema.json` and move all release/heartbeat fencing into `rattle/ros_bridge::lease`.** ✅ Closes both cross-rank and same-rank release/heartbeat interference for the same operator without fragile client-side `base_epoch + 1` prediction, closes cross-rank `cmd_vel` / echo confusion by checking rank in `admit_cmd_at` and the Rust clients, upholds the `AGENTS.md` core boundary (one proven Rattle lease kernel shared by Rust and WASM, deleting the duplicate Rust `stale()` and JS `fake.ts` checks), and stays additive on v1 wire envelopes (rejected: keeping `ros-command.v1.schema.json` unchanged with `expected_lease_epoch + owner_rank`, which leaves the same-rank `E + 1` release race open; closing `#52` without changes).

Implementation guidance:

1. **Extend `rattle/ros_bridge` lease kernel and proofs (`rattle/ros_bridge/src/lease.rt`, `rattle/ros_bridge/specs/Lib.antt`):**
   - Add `pub grant_id: u64` to `Lease` (`lease.rt:2-12`; `0` means no grant ID / unowned, initialized to `0` in `empty_lease`).
   - Add a `GrantMatches : lease-Lease → Option ℕ → Type 0` predicate to `rattle/ros_bridge/specs/Lib.antt` alongside `EpochMatches`:
     - `GrantMatches state none = (state.grant_id ≡ 0)` (an unfenced command cannot match a grant-fenced active lease, while legacy unfenced-claim + unfenced-release envelopes remain compatible).
     - `GrantMatches state (some g) = (¬ (g ≡ 0)) × (state.grant_id ≡ g)` (fail closed on `Some(0)` and require exact match on non-zero `g`).
   - Update `transition` (`lease.rt:44-59`) to take `grant_id: u64`, setting `grant_id` on accepted `Claim`/`Takeover` and clearing it to `0` on `Release`, `Timeout`, `Disconnect`, `Estop`, and `ClearEstop`.
   - Update `claim` (`lease.rt:84-98`) to accept `grant_id: Option<u64>`:
     - Fail closed (`rejected(state)`) when `grant_id == Some(0)`.
     - Store `grant_id.unwrap_or(0)` in `result.state.grant_id` on accepted `Claim`/`Takeover` (including same-operator re-claim, replacing any prior session's grant ID).
   - Update `heartbeat` (`lease.rt:100-108`) to accept `expected_epoch: Option<u64>` and `grant_id: Option<u64>`, requiring `EpochMatches` and `GrantMatches` inside Rattle before updating `last_heartbeat`, and preserving `state.grant_id`.
   - Update `release` (`lease.rt:143-157`) to accept `expected_epoch: Option<u64>` and `grant_id: Option<u64>`:
     - Check `state.owner == 0`, `state.owner != operator`, `EpochMatches`, and `GrantMatches` **before** checking TTL expiry (`now - last_heartbeat > ttl_ms`), so a stale or wrong-grant release is always a pure `rejected(state)` no-op (`state_changed: false`, `emit_zero_twist: false`) and never mutates state or stops the robot.
     - Prove both safety and liveness in Rattle:
       - `¬EpochMatches(state, expected_epoch) → (result.accepted ≡ false) × (result.state ≡ state) × (result.emit_zero_twist ≡ false)`
       - `¬GrantMatches(state, grant_id) → (result.accepted ≡ false) × (result.state ≡ state) × (result.emit_zero_twist ≡ false)`
       - `(state.lease_epoch < u64::MAX) × (state.owner != 0) × (state.owner == operator) × EpochMatches × GrantMatches → result.accepted ≡ true`
       - `result.accepted ≡ true → (result.emit_zero_twist ≡ true) × (result.state.owner ≡ 0) × (result.state.grant_id ≡ 0) × (result.state.lease_epoch > state.lease_epoch)`
       - Duplicate release after release/takeover/timeout/estop is idempotent (`rejected(state)`), and epoch rollover (`u64::MAX`), reconnect, timeout, and estop preserve all existing monotonicity and rank invariants.
   - Update `admit_cmd_at` (`lease.rt:194-203`) to also take `rank: u8` (from the trusted command path in `rs/moq-ros-dds/src/bridge.rs:180-191, 714-725` and `js/ros/test/fake.ts:81-85`) and require `state.owner_rank == rank` (proving `¬ (state.owner_rank ≡ rank) → result ≡ false`), so a losing cross-rank session of the same operator can never have `cmd_vel` datagrams admitted under another rank's grant.
   - Update the kernel callers and docs for the new signatures and contract: `tests/ros_bridge.rs`, `tests/ros_bridge.mjs`, `rs/moq-ros-rattle/tests/exports.rs`, `rattle/ros_bridge/README.md` (specifically the `<!-- proven -->` row at `L31` that currently states any owner release is accepted unless the epoch is exhausted), and `rs/moq-ros-dds/README.md` (`L17-18`).
   - Regenerate and commit `rattle/ros_bridge/mir/` (`snek prove --write --affected ros_bridge`) and publish with `just upload` on Linux.
2. **Extend `schemas/ros-command.v1.schema.json` and wire decoding (`rs/moq-ros-dds/src/relay.rs`, `rs/moq-ros/src/lib.rs`):**
   - Add an optional additive property to `schemas/ros-command.v1.schema.json` (which sets `"additionalProperties": false`):
     ```json
     "grant_id": {
       "description": "Optional non-zero per-claim nonce binding a claim or takeover to its matching heartbeats and release.",
       "type": ["integer", "null"],
       "minimum": 1,
       "maximum": 18446744073709551615
     }
     ```
   - Add `pub grant_id: Option<u64>` (and builder `with_grant_id(u64)`) to `CommandMessage` (`rs/moq-ros-dds/src/relay.rs:164-245`).
   - Extend `CommandWire` and `decode_command` (`rs/moq-ros/src/lib.rs:1955-2042`) with `#[serde(deny_unknown_fields)]` (matching `"additionalProperties": false`) and `#[serde(default)] grant_id: Option<u64>`, failing closed (`Err`) when `grant_id == Some(0)` or malformed.
   - Add golden valid/invalid JSON parity fixtures under `tests/fixtures/ros_command/` (including v1 envelopes without `grant_id`, valid non-zero `grant_id`, `grant_id: null`, and invalid `grant_id: 0`, negative, float, string, `18446744073709551616` overflow, unknown fields) validated in both Rust (`jsonschema` + `decode_command`) and TypeScript (`js/ros/test/`).
3. **Delete the Rust-only and JS-only fencing checks (`rs/moq-ros-dds/src/bridge.rs`, `js/ros/test/fake.ts`):**
   - Delete `fn stale()` (`rs/moq-ros-dds/src/bridge.rs:115-117`), its now-unused `fn rejected()` helper (`L102-110`), and its guard arms in `LiveCommandBridge::apply` (`L165-171`) and `CommandBridge::apply` (`L699-705`), passing `command.expected_lease_epoch` and `command.grant_id` directly to `proven::claim`, `proven::heartbeat`, and `proven::release`.
   - Remove the matching duplicate `fenced` / `expected !== this.state.lease_epoch` check in `js/ros/test/fake.ts:55-76`, extend its JSON reviver (`L235-239`) to parse `grant_id` as `BigInt`, and pass `expected_lease_epoch` and `grant_id` straight into the WASM `ros_bridge` kernel.
4. **Update all lease clients to send per-claim `grant_id` and verify rank on echo:**
   - **`js/ros/src/teleop.ts` (`L88-91, 160-206, 568-570`):** Add `grant?: bigint` to `LeaseCommand` and `TeleopState`; generate a non-zero 64-bit random `bigint` per `claim` attempt (passed on the `claim` event so `teleopStep` stays pure/deterministic); include `grant_id` in `commandFrame` on `claim`, `heartbeat`, and `release`; on **every** exit from `claiming` without a grant — including `OFFLINE` / `ROBOT_RESTARTED` / `LEASE_LOST` / `ESTOP_ACTIVE` lease echoes (`L165-167`), timeout (`L200`), abort, and close (`L205`) — send `{ kind: "release", grant: state.grant }` (never an unfenced bare `{ kind: "release" }`, and no predicted epoch) so only a grant from that exact claim can be released; when overwriting the retained command frame after `stopping`/`clearing` settles (no claim `grant`), send a fenced no-op (e.g. `{ kind: "heartbeat", epoch: U64_MAX }`) that cannot disturb another session's active grant.
   - **`rs/moq-ros/src/foxglove/write.rs` (`L129-135, 170-245`):** Generate a non-zero `u64` `grant_id` (`getrandom`) per claim attempt; keep `Stage::Claimed` and `Release`'s expected `epoch` computation (`L222, L229`) alongside `grant_id` so `observe` and immediate close-then-reclaim continue to work; update `observe` (`L240-241`) to also require `lease.rank == self.rank`; change only the `release` wire payload in `Drop` (`L188`) to send `grant_id: Some(grant_id)` (with `expected_lease_epoch: None` while `Stage::Claimed` and `Some(epoch)` once `Stage::Granted`) and send `grant_id` on `claim` and `heartbeat`.
   - **`rs/moq-ros/src/cli/mod.rs` (`L1465-1474, 1525-1555, 1595-1602`):** Generate a non-zero `u64` `grant_id` per claim, include it on `claim`, `heartbeat`, and `release`, require `lease.rank == command.rank` when matching the claim echo (`L1540`) and active lease snapshots, and replace `lease_epoch.saturating_add(1)` (`L1596-1601`) with `grant_id: Some(grant_id)` (`expected_lease_epoch: lease_owned.then_some(lease_epoch)`).
   - **`rs/moq-ros/examples/bench_operator.rs` (`L106, 156`):** Attach a per-claim `grant_id` on `claim`, `heartbeat`, and `release`.
   - **`rs/moq-ros/src/mcp/fence.rs` (`L202-246, 355-405`):** Generate a non-zero `u64` `grant_id` per claim in `control(...)`, pass `grant_id` on `claim` and `release` in `Commands::control` / `Motion::stop` (with `expected_lease_epoch: None` if `Motion` drops before the claim echo confirms, and `Some(epoch)` once confirmed), and require `granted.rank == command.rank` at `L383-387` so a cross-rank loser never sends `Twist` datagrams.
5. **Verification:**
   - Rust (`rs/moq-ros-dds/tests/bridge_scenarios.rs`, `rs/moq-ros/src/foxglove/test.rs`, `rs/moq-ros/src/cli/mod.rs`, `tests/ros_bridge.rs`) and TypeScript (`js/ros/test/teleop.test.ts`, `tests/ros_bridge.mjs`) tests covering:
     - Cross-rank concurrent sessions of the same operator racing from epoch `E`: winning session is preserved when the losing session aborts/closes/times out before echo, the losing session never transitions to active (in JS, CLI, and Foxglove), and any `Twist` datagram from the losing rank is rejected by `admit_cmd_at`.
     - Same-rank concurrent claim/release races from epoch `E`: delayed or aborted losing release with its own `grant_id` is a no-op without stopping the robot.
     - Route flap / `OFFLINE` echo during `claiming` in `teleop.ts` sends a grant-fenced release that frees its own grant if it won (avoiding TTL E-stop) and leaves any other grant untouched.
     - Reordered claim/release/echo sequences, abort-before-echo releasing the exact grant if it won and doing nothing (zero Twist not emitted) if it lost.
     - Duplicate release idempotency, valid release freeing its exact grant with zero Twist, wrong/missing `grant_id` rejected on both `release` and `heartbeat`, `grant_id: 0` rejected fail-closed.
     - Epoch rollover (`u64::MAX`), reconnect, timeout, and estop preserving safety and liveness invariants.
     - Golden `ros-command.v1.schema.json` parity in both Rust and TypeScript.
   - Run `nix develop --command just ci --all`.

## Hosts

- linux - required for `snek prove --write --affected ros_bridge` and `just upload`

## Closes

- [#52](https://github.com/moq-dev/robots/issues/52)

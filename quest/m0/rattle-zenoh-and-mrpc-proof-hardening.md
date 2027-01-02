# [S] Fix zenoh_wire multi-message batch framing, unify RIHS01 hex case, and strengthen Rattle MIR postconditions

## Goal

Fix multi-transport-message TCP batch framing in `rattle/zenoh_wire` before Wave 2's native `rattle/ros_zenoh` driver builds on it, tighten `rattle/ros_zenoh_core` and `rattle/ros_bridge/src/mrpc.rt` error classification and MIR postconditions, unify strict lowercase `RIHS01_` hex validation across Rattle/schemas/Rust, and deduplicate `tests/fail_alloc.rs` across all Rattle crate test harnesses.

Non-goals: wiring `rattle/zenoh_wire` into `rs/moq-ros-zenoh` or replacing `zenoh 1.10.2` in the Rust workspace (handled directly by Wave 2's `/quest/m4/native-dds-and-zenoh-drivers.md`), or changing `ros_bridge` lease/grant wire formats (handled in `/quest/m0/rattle-lease-grant-and-sha256-keys.md`).

## Plan

Decided 2027-01-02 with the maintainer (`/quest-plan` post-audit):

- **Fix `zenoh_wire` multi-message TCP batch framing and strengthen MIR postconditions across `zenoh_wire`, `ros_zenoh_core`, and `ros_bridge` now while these sans-IO crates are fresh.** ✅ Prevents session failures when a Zenoh router batches mixed transport messages (`Frame`, `Fragment`, `KeepAlive`, `Close`) in one TCP write frame, proves every span-indexing contract relied upon by host callers directly in MIR, and removes duplicated `FailAlloc` test harnesses (rejected: deferring `zenoh_wire` framing fixes until Wave 2 socket debugging; leaving unchecked span indexing in host wrappers).

Implementation guidance:

1. **Fix `rattle/zenoh_wire` multi-transport-message TCP batch framing (`rattle/zenoh_wire/src/{transport,session}.rt`):**
   - `transport_at` (`transport.rt:105`) only stops scanning network messages inside `Kind::Frame` when `b[at] & 31 == 5` (another `Frame`), and `session.rt:190` rejects any non-`Frame` trailing transport message in a batch. Generalize `transport_at` and `session::advance` to recognize and dispatch any valid Zenoh transport message (`Frame` 5, `Fragment` 6, `KeepAlive` 4, `Close` 3) batched in one TCP write frame, with differential test cases against `zenoh-codec` in `rs/moq-ros-zenoh/tests/wire.rs` and `tests/zenoh_wire.{rs,mjs}`. (Keep the existing `batch_size` comparisons in `transport.rt:171` and `session.rt:183` unchanged: in `zenoh-transport 1.10.2`, negotiated `batch_size` includes the 2-byte TCP length prefix.)
2. **Tighten `rattle/ros_zenoh_core` & `rattle/ros_bridge/src/mrpc.rt`:**
   - In `rattle/ros_zenoh_core/src/discovery.rt:37, 53`: parameterize the bridge node name (instead of hardcoding `"moq_ros_bridge"`) and reject or validate conflicting duplicate `put == true` updates for an existing `gid`.
   - In `rattle/ros_bridge/src/mrpc.rt:66-71, 99`: distinguish `body > MAX_RPC_FRAME_BYTES` (`FrameError::TooLarge`), `bytes.len() < body + 4` (`FrameError::Truncated`), and trailing bytes (`FrameError::Invalid`); enforce `status` byte consistency with `has_status` in `encode_frame` (empty or `"null"` when `!has_status`, non-empty when `has_status`).
   - **Unify strict lowercase `RIHS01_` validation (REP-2011):** restrict `valid_hash` in `rattle/ros_bridge/src/mrpc.rt:30` (which `rattle/ros_catalog/src/catalog.rt` and `rs/moq-ros-dds/src/schema.rs` now delegate to), `schemas/ros-catalog.v1.schema.json:77`, and `rs/moq-ros-dds/src/dds.rs` to lowercase `[0-9a-f]{64}`, matching `rattle/ros_zenoh_core/src/keys.rt:32-36`.
3. **Add missing MIR postconditions & consolidate `tests/fail_alloc.rs`:**
   - Add MIR `ensures` postconditions proving valid slice bounds for:
     - `mrpc::decode_frame` (`hash_start <= hash_end <= bytes.len()`, `identity_start <= identity_end <= bytes.len()`, `payload_start <= payload_end <= bytes.len()`, `status_start <= bytes.len()`),
     - `zenoh_wire::decode_message` (all 7 spans: `key`, `parameters`, `payload`, `attachment`, `timestamp`, `source`, `responder`),
     - `zenoh_wire::transport_at` (`zid`, `cookie`, `body` spans `<= b.len()`),
     - `ros_zenoh_core::discovery::observe` (`endpoints.len() <= 4096` and `bytes <= 1048576`),
     - `ros_bridge::qos::prefix_matches` (root grant and segment-boundary invariants).
   - Replace `snapshot_remove`'s silent `saturating_sub` (`rattle/ros_bridge/src/qos.rt:118`) or prove non-underflow precondition cleanly, and guard `rs/moq-ros/src/retained.rs:60` with `saturating_sub` / `checked_sub` fail-closed accounting.
   - Replace the 3 inlined `FailAlloc` copies in `tests/ros_bridge.rs`, `tests/ros_schema.rs`, and `tests/ros_cdr.rs` with shared `tests/fail_alloc.rs` (updating `quest.toml` path entries for those 3 test gates).
4. **Verification:**
   - Regenerate affected `mir/` directories (`snek prove --write --affected zenoh_wire ros_zenoh_core ros_bridge ros_catalog`), publish with `just upload`, verify `snek upload --check`, and run `nix develop --command just ci --all`.

## Hosts

- linux - required for `snek prove --write` and `just upload`

## Related

- [Build native Rattle RTPS/DDS and rmw_zenoh I/O drivers](/quest/m4/native-dds-and-zenoh-drivers.md) - consumes `rattle/zenoh_wire` and `rattle/ros_zenoh_core`
- [Echo grant_id in LeaseSnapshot and CmdVelFrame and switch operator_key to SHA-256](/quest/m0/rattle-lease-grant-and-sha256-keys.md) - also edits `rattle/ros_bridge`

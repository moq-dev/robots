# [M] Consolidate operator_key and MRPC into ros_bridge, prune demand.rt, and wire prefix_matches + snapshot bounds

## Goal

Reconcile the `rattle/ros_bridge` core boundary with `AGENTS.md`: delete the unused `demand.rt` module and dead scalar exports (updating `AGENTS.md`, `VISION.md`, and READMEs to match), move the duplicated `operator_key` hash (fixing the truncated FNV-1a offset basis before `v0.1.0`) and MRPC v1 binary frame codec into proven `rattle/ros_bridge`, and wire `ros_bridge::prefix_matches` and `ros_bridge::snapshot_*` into `rs/moq-ros` to close the `prefix == "/"` bug and the unbounded `transient_local` RAM hole.

Non-goals: changing the teleop lease fencing semantics (tracked in `/quest/m1/fenced-lease-release.md`), changing `ros-catalog.v1.schema.json` or `ros-command.v1.schema.json`, or adding new `moq-socket` rendezvous states to Rattle.

## Plan

Decided 2027-01-01 with the maintainer (`/quest-plan` audit & review):

- **Delete unused `demand.rt` + dead exports (and update `AGENTS.md`, `VISION.md`, `quest/README.md`, `rattle/ros_bridge/README.md`, and `rs/moq-ros-dds/README.md` to remove the Rattle `demand` claim), move `operator_key` and MRPC v1 framing into `rattle/ros_bridge`, fix `operator_key`'s truncated 19-digit FNV-1a offset basis to standard `0xcbf29ce484222325` before `v0.1.0`, and wire `prefix_matches` + `snapshot_*` into `rs/moq-ros`.** ✅ Eliminates three copy-pasted `operator_key` copies with a typo'd constant (`1469598103934665603` vs `14695981039346656037`), eliminates parallel Rust/TS MRPC codecs, removes unmaintained dead proofs consistently across code and repo rules, gates `/quest/m2/first-release-setup.md` on this pre-`v0.1.0` hash fix, and fixes two live bugs in `rs/moq-ros` using kernels already proven in Rattle (rejected: keeping the truncated 19-digit constant; keeping `operator_key`/MRPC outside Rattle; wiring `demand.rt` into `rs/moq-ros`; leaving `prefix_matches`/`snapshot_*` unused).

Implementation guidance:

1. **Prune dead `ros_bridge` surface (`rattle/ros_bridge/`) and align docs/rules:**
   - Delete `rattle/ros_bridge/src/demand.rt` and its exports (`demand_step`, `demand_actions`, `Demand`, `DemandOrigin`, `DemandActions`) from `rattle/ros_bridge/snek.toml`, specs, proofs, and tests.
   - Remove the Rattle demand-kernel claims consistently across `AGENTS.md:3`, `VISION.md:9,20`, `quest/README.md:13`, `rattle/ros_bridge/README.md:3,12-13` (dropping the two `demand` rows from its `<!-- proven -->` table), and `rs/moq-ros-dds/README.md:4,41` (maintainer-approved rule/doc update).
   - Delete dead exports `paths::check_segments`, `paths::check_path_contract`, `paths::escaped_byte_len`, and `lease::max_rank` from `snek.toml` and `paths.rt`.
   - Clean up `paths.rt`: remove dead `if rank != 0` branch (`paths.rt:289`), replace the 3 KB single-line 256-arm `rank_text` match (`paths.rt:275`) with a small decimal formatter, remove redundant `fuel` parameter on `parse_rank` (`paths.rt:352`), and align `valid_prefix` (`paths.rt:249`) with the actual `broadcast_path <= 4096` byte budget.
2. **Add proven `operator_key` and MRPC v1 codec to `rattle/ros_bridge`:**
   - Implement `operator_key(operator: &str) -> u64` in `rattle/ros_bridge` (zero-alloc `no_more`, standard 64-bit FNV-1a offset basis `0xcbf29ce484222325` and prime `0x100000001b3`, mapping `0` to `1` so `owner == 0` stays reserved for unowned, proven total/never-zero).
   - Implement bounded MRPC v1 binary frame encode/decode (`encode_frame`, `decode_frame`, `decode_status`, enforcing `MAX_RPC_FRAME_BYTES`) in `rattle/ros_bridge/src/mrpc.rt`, proven `#![total]` `#![never_panics]` with bounded allocation in `specs/Allows.antt`.
   - Export both in `rattle/ros_bridge/snek.toml`, verify against `tests/fixtures/ros_rpc/mrpc.json` in `tests/ros_bridge.{rs,mjs}`, and update `rs/moq-ros-rattle`.
3. **Replace parallel Rust and TypeScript implementations:**
   - Replace `operator_key` in `rs/moq-ros-dds/src/bridge.rs:851`, inline FNV-1a in `rs/moq-ros/src/cli/mod.rs:1491-1516`, and `operatorKey` in `js/ros/src/lease.ts:94-100` with calls to `ros_bridge::operator_key` (Rust `mir2rs` / JS WASM). Update any test fixtures asserting the old truncated hash.
   - Replace hand-rolled MRPC framing in `rs/moq-ros/src/rpc/mod.rs:212-350` and `js/ros/src/mrpc.ts` (208 lines) with thin typed wrappers over `ros_bridge` MRPC exports.
4. **Wire proven `prefix_matches` and `snapshot_*` into `rs/moq-ros`:**
   - Replace hand-rolled `topic == prefix || topic.starts_with(&format!("{prefix}/"))` in `BridgeConfigFile::allows_topic` (`rs/moq-ros/src/lib.rs:196`) and `override_for` with `moq_ros_rattle::ros_bridge::qos::prefix_matches`, adding a regression test for `include_prefixes = ["/"]` matching `"/scan"`.
   - Wire `ros_bridge::qos::snapshot_add` / `snapshot_replace` (and `SnapshotBounds`) into `run_up`'s `transient_local` retained-frame path so `live.retained` enforces a deterministic total-byte cap even when `--ring` is disabled (closing the 4,096 × 64 MiB = 256 GiB per-topic RAM hole). Add a regression test verifying byte-cap eviction without `--ring`.
5. **Re-prove, publish MIR, and verify:**
   - Run `nix develop --command snek prove --write --affected ros_bridge` on Linux, publish via `just upload`, and run `nix develop --command just ci --all`.

## Hosts

- linux - required to re-prove and publish updated `ros_bridge` MIR packages

## Related

- [Fence teleop lease releases by per-claim grant ID](/quest/m1/fenced-lease-release.md) - also modifies `rattle/ros_bridge` and regenerates its MIR
- [Delete dead moq-ros-dds mocks, split lib.rs, extract moq-ros-client, and feature-gate operator tools](/quest/m1/split-moq-ros-and-delete-mocks.md) - touches `rs/moq-ros/src/lib.rs` and `rs/moq-ros-dds/src/bridge.rs`

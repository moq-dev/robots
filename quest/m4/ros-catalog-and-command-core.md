# [M] Port ros/catalog, command/lease envelopes, DDS naming, and workspace schema resolution to native Rattle

## Goal

Create the proven `#![never_panics]` `#![total]` `rattle/ros_catalog` crate covering the bounded `ros/catalog` v1 JSON document (`rs/moq-ros-dds/src/catalog.rs`), `ros-command.v1` / `ros/lease` wire envelopes (`rs/moq-ros-dds/src/relay.rs`, `rs/moq-ros-dds/src/bridge.rs`), ROS↔DDS topic/type/endpoint naming (`rs/moq-ros-dds/src/dds.rs`, `rs/moq-ros-dds/src/discovery.rs`), RPC header helpers (`rs/moq-ros-dds/src/rpc.rs`), and pure `.msg`/`.srv`/`.action`/`.idl` dependency resolution (`rs/moq-ros-dds/src/schema.rs`), add `schemas/ros-lease.v1.schema.json`, and wire `ros_catalog` into both the existing Rust bridge and `@moq/ros` WASM so catalog and command validation never diverge.

Non-goals: implementing RTPS/DDS UDP sockets (tracked in `/quest/m4/rtps-wire-core.md` and `/quest/m4/native-dds-and-zenoh-drivers.md`), changing any `v1` wire schema fields, or deleting `rs/moq-ros-dds` before the native runtime cutover.

## Plan

Decided 2027-01-01 with the maintainer (`/quest-plan` Rattle/snek rewrite):

- **Extract all pure `moq-ros-dds` domain logic into proven `rattle/ros_catalog` in Wave 1 (unblocked, parallel with `m0`–`m3`), backed by RFC 8259 JSON parsing rather than `split_once`.** ✅ Retires the hand-maintained Rust and TypeScript `ros/catalog`, `ros-command.v1`, and `ros-lease.v1` validators and DDS naming/schema-closure logic immediately with zero upstream blockers, while creating the clean `moq-ros-catalog` crate boundary for `snek`/`mir2rs` publishing (rejected: keeping duplicate Rust `serde_json`/`jsonschema` and TS validators until the final runtime cutover; reviving the old `split_once` `catalog.rt` parser).

Implementation guidance:

1. **Create proven `rattle/ros_catalog` (`deps = ["ros_schema", "ros_cdr", "ros_bridge"]`):**
   - **Bounded `ros/catalog` v1 codec:** implement RFC 8259 JSON encode/decode/validation matching `schemas/ros-catalog.v1.schema.json` (enforcing `MAX_CATALOG_BYTES = 1 MiB`, `MAX_CATALOG_ENTRIES = 4096`, `MAX_CATALOG_TEXT = 4096`, `MAX_DEFINITION_FIELDS = 512`, exact IEEE-754 safe integer bound `2^53 - 1`, and unknown-field rejection). Prove panic freedom, termination, and allocation/size caps in `specs/Allows.antt` and `proofs/`.
   - **Command & lease envelope codecs:** add `schemas/ros-lease.v1.schema.json` documenting the `ros/lease` snapshot wire format (explicitly preserving `"additionalProperties": true` forward compatibility for unknown fields, matching `LeaseSnapshot` in `rs/moq-ros/src/rpc/mod.rs` and `checkLease` in `js/ros/src/lease.ts`). Move `CommandMessage`, `CommandKind`, `LeaseSnapshot`, `CmdVelFrame`, `BridgeConfig`, and `zero_twist_payload` (`rs/moq-ros-dds/src/relay.rs` and live parts of `bridge.rs`) into proven Rattle matching `schemas/ros-command.v1.schema.json` (honoring `/quest/m1/remove-legacy-cmd-publish.md` if merged, rejecting unknown fields) and `schemas/ros-lease.v1.schema.json` (tolerating unknown fields while rejecting string-encoded `u64`s and invalid types), failing closed on `grant_id == Some(0)`, overflowed `u64`, and malformed envelopes.
   - **DDS naming, RPC headers, and FastDDS SHM heuristics:** port `dds_topic_name`, `dds_type_name`, `ros_topic_name`, and `ros_type_name` from `rs/moq-ros-dds/src/dds.rs:249-320`, `service_endpoint`, `action_endpoint`, and `DiscoveryMonitor` SHM-only locator diagnostics from `rs/moq-ros-dds/src/discovery.rs`, and the two distinct ROS 2 DDS RPC identity formats from `rs/moq-ros-dds/src/rpc.rs:66-120`:
     - **Cyclone DDS (`rmw_cyclonedds_cpp`, vendor prefix `[0x01, 0x10]`) in-band header:** 16-byte `cdds_request_header_t` (64-bit client handle + 64-bit sequence) spliced at bytes `4..20` immediately after the 4-byte `CDR_LE` encapsulation header (`in_band_header`, request strip, reply match/encapsulate).
     - **Fast DDS out-of-band identity:** 24-byte RTPS `SampleIdentity` (16-byte writer GUID + 8-byte `SequenceNumber`) carried in RTPS inline QoS (never spliced into the CDR body).
   - **Workspace schema closure (`SchemaIndex`):** port the pure `.msg`/`.srv`/`.action`/`.idl` lookup, package-relative reference resolution, cycle detection, and topological `references_for` sorting from `rs/moq-ros-dds/src/schema.rs` (taking `(path, content)` records so the pure core stays `#![total]` while OS directory scanning stays in the thin host shell).
2. **Wire into Rust (`rs/moq-ros-rattle`, `rs/moq-ros-dds`) and WASM (`js/ros`), and update boundary docs:**
   - Expose `ros_catalog` through `rs/moq-ros-rattle` during the transition and replace duplicate logic in `rs/moq-ros-dds/src/{catalog,dds,discovery,relay,rpc,schema}.rs` and `js/ros/src/{catalog,lease}.ts` with calls to the proven Rattle core.
   - In the implementation PR (with maintainer confirmation on the rule/doc diff), update the JSON-envelope boundary sentence in `AGENTS.md` and `VISION.md` so they state that `ros/catalog`, `ros-command.v1`, and `ros/lease` envelope validation lives in proven `rattle/ros_catalog` verified against `schemas/*.schema.json` golden fixtures (superseding the pre-`m4` Rust/TS-only envelope validation note).
3. **Prove, publish MIR, and verify:**
   - Validate all golden fixtures under `tests/fixtures/ros_catalog/`, `tests/fixtures/ros_command/`, and new `tests/fixtures/ros_lease/` plus adversarial truncation/oversize/unknown-field/cycle inputs in `tests/ros_catalog.{rs,mjs}` with exact Rust↔WASM parity.
   - Regenerate and commit `rattle/ros_catalog/mir/` (`snek prove --write --affected ros_catalog`), update `quest.toml` paths and `rs/moq-ros-rattle/build.rs` watches, publish with `just upload`, and run `nix develop --command just ci --all`.

## Hosts

- linux - required for `snek prove --write` and `just upload`

## Related

- [Consolidate operator_key and MRPC into ros_bridge, prune demand.rt, and wire prefix_matches + snapshot bounds](/quest/m0/rattle-bridge-boundary.md) - touches `rattle/ros_bridge` and `rs/moq-ros-dds/src/bridge.rs`
- [Delete legacy .ros/cmd CommandKind::Publish and enforce .ros/pub + Foxglove write guards](/quest/m1/remove-legacy-cmd-publish.md) - removes `CommandKind::Publish` from `schemas/ros-command.v1.schema.json`
- [Delete dead moq-ros-dds mocks, split lib.rs, extract moq-ros-client, and feature-gate operator tools](/quest/m1/split-moq-ros-and-delete-mocks.md) - removes dead mock code in `rs/moq-ros-dds`

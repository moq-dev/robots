# [M] Delete dead moq-ros-dds mocks, split lib.rs, extract moq-ros-client, and feature-gate operator tools

## Goal

Eliminate ~1,600 lines of dead mock bridge/DDS/relay code in `rs/moq-ros-dds`, break up the 5,485-line `rs/moq-ros/src/lib.rs` god-file and 4 fragmented CLI parsers, extract a single shared `rs/moq-ros-client` crate (removing 7× duplicated client plumbing and the unverified `rpc/codec.rs` schema parser), and Cargo-feature-gate operator/cloud subcommands (`archive`/`cloud-store` for `dump`/`record`/`replay`/`export`, `foxglove`, `mcp`) while keeping robot-side `up --ring` and `join` playback working under `--no-default-features` and keeping the default `moq-ros` CLI a single binary.

Non-goals: splitting `moq-ros` into multiple published binaries, replacing `redb`/`moq-ros-mcap` (tracked in `/quest/m3/replace-redb-and-harden-bag.md`), or refactoring `rpc/proxy.rs`/`rpc/dispatch.rs` internals (tracked in `/quest/m1/rpc-async-dispatch-and-proxy-scaling.md`).

## Plan

Decided 2027-01-01 with the maintainer (`/quest-plan` audit):

- **Delete dead `moq-ros-dds` mocks, split `lib.rs`, extract `rs/moq-ros-client`, and Cargo-feature-gate cloud/operator subcommands inside one `moq-ros` binary.** ✅ Removes ~45% dead LOC in `moq-ros-dds`, stops merge collisions on `lib.rs`, eliminates 6–7× duplicated connect/catalog/lease/schema/video plumbing (including `rpc/codec.rs`'s RIHS01 verification hole and the passthrough `"video"` rollover bug), and lets `--no-default-features` robot builds omit `object_store` AWS/Azure/GCP, `axum`, `tokio-tungstenite`, `image`, and `mcap` without breaking `up --ring` or `join` playback (rejected: splitting into separate binaries; keeping monolithic `lib.rs` and dead mocks).

Implementation guidance:

1. **Delete ~1,600 lines of dead mock code in `rs/moq-ros-dds/` and tighten `schema.rs`:**
   - Delete ONLY the zero-caller mock symbols/modules:
     - `rs/moq-ros-dds/src/wire.rs` (`RtpsData`)
     - In `rs/moq-ros-dds/src/relay.rs`: delete `MockRelay`, `RelaySubscription`, `TopicFrame`, `CatalogEntry`, `RelayStats` — **keep** `RelayError`, `CmdVelFrame`, `CommandKind`, `CommandMessage`, `CommandTrack`, `LeaseSnapshot`, `MAX_CMD_VEL_CDR_BYTES` (and any other live types imported by `moq-ros`).
     - In `rs/moq-ros-dds/src/dds.rs`: delete fake in-memory `DdsParticipant`, `DdsWriter`, `DdsReader`, `DdsSample`, `DdsTopic` — **keep** `dds_type_name`, `open_rtps_participant`, `RawCdrAdapter`, `DdsConfig`, `Durability`, `Reliability`, and all live RustDDS helpers.
     - In `rs/moq-ros-dds/src/bridge.rs`: delete `UpBridge`, `JoinBridge`, `LocalMirror`, `CommandBridge` — **keep** `LiveCommandBridge` (including `LiveCommandBridge::operator_id`, `verified_rank`, `apply`, `tick`, `lease`), `operator_key`, `BridgeConfig`, `BridgeError`, `CommandResult`, and `zero_twist_payload`.
   - Remove unused `moq-net` and `moq-tokio` dependencies (`rs/moq-ros-dds/Cargo.toml`, `dds.rs:19-23`), `#![allow(unexpected_cfgs, dead_code, unused_imports)]` (`lib.rs:2`), and `unsafe_code = "allow"` (`Cargo.toml:10`).
   - Migrate any non-redundant lease/bridge behavioral assertions from `rs/moq-ros-dds/tests/bridge_scenarios.rs` onto `LiveCommandBridge` / `kio::clock::sim`, and delete mock-only tests.
   - In `rs/moq-ros-dds/src/schema.rs`: stop cloning the entire distro `BTreeMap<String, (PathBuf, String)>` on every lookup, avoid symlink cycles in `collect_files`, and handle `.idl` `sequence<pkg::msg::Foo>` references cleanly in `references_for`.
2. **Extract shared `rs/moq-ros-client` crate:**
   - Create `rs/moq-ros-client` (workspace member) owning the single canonical implementation of:
     - MoQ relay connect + URL/token auth (replacing 7 copies across `cli`, `rpc/cli`, `bag`, `foxglove`, `mcp`, `lib.rs`, without `#[cfg(test)] config.tls.insecure = Some(true)` baked into production code).
     - Bounded `ros/catalog` and `ros/lease` snapshot consumers and bounded fleet announcement discovery handling both `Present` and `Absent` (fixing `cli/mod.rs:509-528`'s unbounded `Present`-only `Command::Graph`).
     - RIHS01-verified, cached `SchemaRegistry` (`CatalogDefinition` -> `CompiledSchema` + `ros2msg` + `jsonschema::Validator`), deleting the unverified duplicate functions (`catalog_field_type`, `catalog_description_text`, `catalog_compiled_schema`, `action_result_codec`) in `rs/moq-ros/src/rpc/codec.rs` while **keeping** `action_result_default_payload`, and eliminating per-call recompilations in `foxglove/write.rs:643-645`, `foxglove.rs:495-496`, `mcp/fence.rs:235-239`, and `mcp/tools.rs:177-196`.
     - Shared Hang video track reader + `avcC`/`hvcC` -> Annex B converter + `CompressedVideo` encoder (deduplicating `bag/export.rs:274-331`, `foxglove.rs:437-527`, `lib.rs:2740-2890`, `mcp/resources/camera.rs:107-177` and fixing `next_camera_catalog` at `lib.rs:2552` so passthrough `"video"` tracks recover on restart).
     - Shared command/lease client used by `cli`, `foxglove`, and `mcp`.
3. **Split `rs/moq-ros/src/lib.rs` and unify CLI parsing:**
   - Split `rs/moq-ros/src/lib.rs` into cohesive modules (`config.rs`, `up.rs`, `join.rs`, `media_bridge.rs`, `command.rs`, `dds_util.rs`, alongside existing `graph.rs`), removing `use crate::*;` wildcards from `rpc/proxy.rs` and `rpc/cli.rs`.
   - Consolidate the 4 hand-rolled CLI parsers (`lib.rs`, `cli/mod.rs`, `bag/mod.rs`, `mcp/mod.rs`) into one shared argument parser so `MOQ_URL`/`MOQ_TOKEN`/`--token` work consistently across every subcommand (including `join`), and fix the concrete CLI bugs: `service list` error message typo (`lib.rs:568`), `topic echo --json` silently ignored (`cli/mod.rs:1005`), `topic info` hardcoding `"mode":"reliable"` (`cli/mod.rs:545`), `topic list --json` dumping the whole catalog (`cli/mod.rs:470-478`), and `catalog()` opening the `ros` broadcast twice (`cli/mod.rs:437-455`).
4. **Cargo-feature-gate operator/cloud subcommands without breaking `up --ring` or `join`:**
   - Move `bag::Ring`, `bag::Budget`, `bag::ring::watch`, and `bag::Playback` (plus any shared helpers used by `up` and `join`) out of the feature-gated archive module into core modules (`ring.rs` / `playback.rs`) so robot-side `up --ring` and `join` replay playback always compile and work under `--no-default-features`.
   - Define Cargo features `archive` (gating `dump`, `record`, `replay`, `export`, `moq-archive`, `moq-ros-mcap`, and `object_store/{aws,azure,gcp}`), `foxglove` (gating `foxglove` and `tokio-tungstenite`), and `mcp` (gating `mcp`, `axum`, `image`, and `jsonschema`), all enabled in `default` so `cargo build`, Nix packages, and releases ship the single full `moq-ros` binary.
   - Verify `cargo check -p moq-ros --no-default-features` compiles a lean `up` (including `--ring`)/`join`/CLI robot build without `object_store`, `moq-archive`, `mcap`, `axum`, `tokio-tungstenite`, `image`, or `jsonschema`, and returns a clear CLI error if a disabled subcommand is invoked.
5. **Verification:**
   - Run `cargo check --workspace --all-targets`, `cargo check -p moq-ros --no-default-features`, and `nix develop --command just ci`.

## Related

- [Replace redb/moq-ros-mcap with chunked merge-sort and harden bag cache/ring](/quest/m3/replace-redb-and-harden-bag.md) - removes `moq-ros-mcap` and `redb` from the `archive` feature
- [Delete legacy .ros/cmd CommandKind::Publish and enforce .ros/pub + Foxglove write guards](/quest/m1/remove-legacy-cmd-publish.md) - simplifies the command/lease client extracted here

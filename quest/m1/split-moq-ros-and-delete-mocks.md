# [S] Delete dead moq-ros-dds mocks and fix concrete CLI and camera catalog bugs

## Goal

Delete ~1,600 lines of dead mock bridge/DDS/relay code in `rs/moq-ros-dds`, tighten `rs/moq-ros-dds/src/schema.rs`, and fix the concrete CLI, catalog, and camera-catalog bugs (`next_camera_catalog` passthrough `"video"` rollover, `Command::Graph` `Absent` handling, `topic echo --json`, `topic info` hardcoded mode, `topic list --json`, duplicate `catalog()` open, `service list` typo, `heartbeat` immediate burst) without investing in throwaway Rust-only structural refactors (`rs/moq-ros-client`, 6-file `lib.rs` split, 4-parser Rust CLI rewrite, or Cargo feature-gating) that `/quest/m4/` is replacing with native Rattle crates.

Non-goals: creating a throwaway `rs/moq-ros-client` crate, splitting `rs/moq-ros/src/lib.rs` into 6 Rust modules, Cargo-feature-gating subcommands in `rs/moq-ros` (all superseded by `m4` Wave 1's `rattle/ros_catalog`, `rattle/ros_rpc`, `rattle/ros_config_media`, `rattle/ros_foxglove`, and `rattle/ros_mcp`), or touching `rpc/codec.rs`'s `.msg` reconstructor (deleted directly by `/quest/m0/rattle-type-description-and-idl.md`).

## Plan

Decided 2027-01-01 and rescoped 2027-01-02 with the maintainer (`/quest-plan` post-audit):

- **Shrink this quest to fast surgical cleanup (dead `moq-ros-dds` mock deletion + concrete CLI/`schema.rs`/`next_camera_catalog` bug fixes) and let `m4` Wave 1 absorb structural decomposition instead of building a throwaway `rs/moq-ros-client` crate.** ✅ Immediately removes ~45% dead LOC in `rs/moq-ros-dds` and fixes every user-visible CLI and passthrough-camera rollover bug without creating merge conflicts against active `m4` Wave 1 PRs or building a Rust crate that `m4/retire-rust-workspace-and-release-cutover.md` will delete (rejected: building `rs/moq-ros-client` and splitting `lib.rs` across 6 Rust modules during `m4`; dropping the dead-mock cleanup and CLI bug fixes completely).

Implementation guidance:

1. **Delete ~1,600 lines of dead mock code in `rs/moq-ros-dds/` and tighten `schema.rs`:**
   - Delete ONLY the zero-caller mock symbols/modules:
     - `rs/moq-ros-dds/src/wire.rs` (`RtpsData`)
     - In `rs/moq-ros-dds/src/relay.rs`: delete `MockRelay`, `RelaySubscription`, `TopicFrame`, `CatalogEntry`, `RelayStats` — **keep** `RelayError`, `CmdVelFrame`, `CommandKind`, `CommandMessage`, `CommandTrack`, `LeaseSnapshot`, `MAX_CMD_VEL_CDR_BYTES` (and any other live types imported by `moq-ros`).
     - In `rs/moq-ros-dds/src/dds.rs`: delete fake in-memory `DdsParticipant`, `DdsWriter`, `DdsReader`, `DdsSample`, `DdsTopic` — **keep** `dds_type_name`, `open_rtps_participant`, `RawCdrAdapter`, `DdsConfig`, `Durability`, `Reliability`, and all live RustDDS helpers.
     - In `rs/moq-ros-dds/src/bridge.rs`: delete `UpBridge`, `JoinBridge`, `LocalMirror`, `CommandBridge` — **keep** `LiveCommandBridge`, `operator_key`, `BridgeConfig`, `BridgeError`, `CommandResult`, and `zero_twist_payload`.
   - Remove unused `moq-net` and `moq-tokio` dependencies (`rs/moq-ros-dds/Cargo.toml`, `dds.rs:19-23`), `#![allow(unexpected_cfgs, dead_code, unused_imports)]` (`lib.rs:2`), and `unsafe_code = "allow"` (`Cargo.toml:10`).
   - Migrate any non-redundant lease/bridge behavioral assertions from `rs/moq-ros-dds/tests/bridge_scenarios.rs` onto `LiveCommandBridge` / `kio::clock::sim`, and delete mock-only tests.
   - In `rs/moq-ros-dds/src/schema.rs`: guard `collect_files` against symlink cycles and avoid unnecessary `BTreeMap` entry clones in `scan_prefixes`/`insert_msg` (lookup and dependency traversal now run on `rattle/ros_catalog/src/schema.rt`'s `SchemaIndex`).
2. **Fix concrete CLI, fleet discovery, and camera-catalog bugs (`rs/moq-ros/src/`):**
   - Fix `next_camera_catalog` (`rs/moq-ros/src/lib.rs:2730`) so passthrough `"video"` tracks recover on restart.
   - Fix `Command::Graph` fleet discovery (`rs/moq-ros/src/cli/mod.rs`) to handle both `Present` and `Absent` with a bounded map instead of unbounded `Present`-only accumulation.
   - Fix the concrete CLI bugs: `service list` error message typo (`lib.rs`), `topic echo --json` silently ignored (`cli/mod.rs`), `topic info` hardcoding `"mode":"reliable"` (`cli/mod.rs:540-545`), `topic list --json` dumping the whole catalog (`cli/mod.rs`), `catalog()` opening the `ros` broadcast twice (`cli/mod.rs:443`), and `cli/mod.rs:1505`'s `heartbeat` interval firing an immediate redundant tick with `Burst` missed-tick behavior.
   - Accept `MOQ_URL`/`MOQ_TOKEN`/`--token` consistently on `join` as well as other subcommands, and remove `#[cfg(test)] config.tls.insecure = Some(true)` from production connect helpers.
3. **Verification:**
   - Run `cargo check --workspace --all-targets` and `nix develop --command just ci`.

## Related

- [Compile REP-2011 TypeDescription and IDL directly in Rattle, retiring Rust/TS .msg reconstructors](/quest/m0/rattle-type-description-and-idl.md) - deletes `rpc/codec.rs`'s unverified schema parser and replaces `rattle/ros_catalog/src/schema.rt`'s `.msg` line scanner and `schema.rs`'s section helpers

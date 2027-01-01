# [M] Port MCAP codec, chunked merge-sort, ring budget, and playback state machines to native Rattle

## Goal

Build proven `#![never_panics]` `#![total]` sans-IO Rattle crates (`rattle/ros_mcap` and `rattle/ros_bag_core`) replacing the external `mcap` Rust crate and pure recording/export/playback logic in `rs/moq-ros/src/bag/{mcap,export,ring,cache}.rs`, and wire them into `rs/moq-ros` during the transition while preparing `moq-ros-mcap` for `snek`/`mir2rs` publishing.

Non-goals: implementing cloud HTTP/S3/GCS/Azure I/O or `moq-archive` transport (tracked in `/quest/m4/native-moq-media-and-archive-drivers.md`) or implementing Zstandard compression inside `moq-dev/robots` (consumes upstream `kixel-ai/snek#939` pure-Rattle Zstandard or a thin compression callback).

## Plan

Decided 2027-01-01 with the maintainer (`/quest-plan` Rattle/snek rewrite):

- **Move the MCAP binary codec, chunked merge-sort state machine, ring byte-budget policy, and replay playhead logic into proven native Rattle (`rattle/ros_mcap`, `rattle/ros_bag_core`).** ✅ Eliminates the third-party `mcap` Rust dependency, proves CRC32/chunk/record framing and byte-budget invariants once, and exposes a clean publishable `moq-ros-mcap` crate via `snek`/`mir2rs` (rejected: wrapping `mcap` via Rust until cutover; building MCAP only inside the monolithic binary crate).

Implementation guidance:

1. **Proven MCAP v0 writer and reader (`rattle/ros_mcap/`):**
   - Implement bounded MCAP v0 binary encoding and decoding: magic bytes (`0x89 MCAP 0x30 0x0d 0x0a`), `Header`, `Schema`, `Channel`, `Message`, `Chunk` (uncompressed natively, plus pluggable chunk-compression byte callback for `--zstd`), `MessageIndex`, `ChunkIndex`, `Statistics`, `SummaryOffset`, `DataEnd`, `Footer`, and pure-Rattle IEEE CRC32 (table-driven, `#![total]` `#![never_panics]`).
   - Support Foxglove-compatible ROS 2 (`ros2msg` + `cdr`), `/cam/*` (`CompressedVideo`), and `/moq/lease` (schemaless `json` with `schema_id = 0` and message encoding `"json"`, matching `rs/moq-ros/src/bag/mcap.rs:65-69`) channel/schema records matching `rs/moq-ros/src/bag/{mcap,export}.rs`.
   - Implement the bounded external chunked-run merge-sort coordinator (splitting sorted runs at a configured memory budget and k-way merging ordered by the exact 3-tuple key `(log_time, channel_id, sequence)` matching `rs/moq-ros/src/bag/mcap.rs:123` without `redb` or unbounded RAM growth).
   - Prove framing bounds, CRC consistency, monotonic `(log_time, channel_id, sequence)` merge order, and panic freedom.
2. **Proven ring retention, cache, and replay playhead cores (`rattle/ros_bag_core/`):**
   - Port `bag::Ring` and `bag::Budget` (`rs/moq-ros/src/bag/ring.rs`) enforcing the global byte budget across live groups, retained history, lease snapshots, and cameras: preserve the current pool-target design where pool byte accounting lives in the cache pool (`moq_net::cache::Pool` during transition, native `moq_host` `group_cache` after cutover) and a live replacement may briefly coexist with the sample it replaces before reclamation, proving that after each enforcement step either retained pool usage returns within budget or optional history is disabled while protected live traffic continues uninterrupted without underflow.
   - Port `bag::Playback` (`rs/moq-ros/src/bag/mod.rs`) shared-playhead time-origin calculation (earliest recorded sample/video frame, >60 s pre-recording outlier promotion, latched-topic initial state, lease-only fallback, and late-reader seek-to-playhead state).
   - Port the bounded read-through cache eviction and coalescing state machine from `rs/moq-ros/src/bag/cache.rs` (pure key/byte-budget state machine decoupled from `object_store` async I/O).
3. **Transition wiring and differential verification:**
   - Wire `rattle/ros_mcap` and `rattle/ros_bag_core` into `rs/moq-ros-rattle` and `rs/moq-ros/src/bag/` (keeping existing `mcap` crate only as a dev-dependency differential oracle in tests until Rust retirement).
   - Verify byte-for-byte / semantic MCAP parity against `mcap::MessageStream`, truncation/CRC-corruption rejection, and all existing `rs/moq-ros/src/bag/**/test.rs` cases in `tests/ros_mcap.{rs,mjs}` and `tests/ros_bag_core.{rs,mjs}`.
   - Prove with `snek prove --write --affected ros_mcap ros_bag_core` on Linux, publish via `just upload`, update `quest.toml`, and run `nix develop --command just ci --all`.

## Hosts

- linux - required for `snek prove --write` and `just upload`

## Related

- [Build native Rattle MoQ client, media hardware seam, and cloud archive drivers](/quest/m4/native-moq-media-and-archive-drivers.md) - integrates `ros_mcap` + `ros_bag_core` with native `moq_archive`, `file://`/S3/GCS/Azure, and zstd
- [Publish per-domain Rust crates via snek rs materialize and snek release](/quest/m4/snek-mir2rs-crate-publishing.md) - publishes `moq-ros-mcap` to `crates.io`

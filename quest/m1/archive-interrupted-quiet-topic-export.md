# [S] Handle quiet and input-only topics during interrupted archive MCAP export

## Goal

Ensure interrupted sealed archives containing announced quiet or input-only topics—or cameras added just before interruption—that have zero recorded frames and absent `.info` in the archive store export cleanly via `moq-ros export mcap`, while preserving fail-closed nonzero errors for missing `ros/catalog` or `ros/lease`, evicted/dropped tracks, missing or corrupt stored group objects, and genuine mid-track gaps.

Non-goals: masking missing `ros/catalog`/`ros/lease` or corrupt archive objects, silencing genuine mid-track read errors, or blocking this quest on upstream `moq-archive` changes.

## Plan

Decided 2027-01-02 (afk, `/quest-afk`): fix offline archive export for optional unrecorded topic tracks in `moq-dev/robots` right after `#116` (`m4/mcap-export-and-dump-throughput`) and track the `moq-archive` `.info` persistence bug separately upstream in [moq-dev/moq#15299](https://github.com/moq-dev/moq/issues/15299), without blocking this quest on `#15299` because `ros/catalog` vs `TRACKS` are independent streams and reader-only topics (`input_only == true` at `rs/moq-ros/src/lib.rs:3658-3661,3796-3807`) have no MoQ track at all.

Root cause verified on `main` (reproduced 6/36 in `rs/moq-ros/tests/up/restart.rs:251-285`): in `moq-archive 0.0.32` (`producer/track.rs:408-437`), `Finisher::finish()` during `track.subscribe()` returns `Ok(self.end)` at line 423 without writing `.info`, and `moq_archive::Consumer::open` exposes only tracks with `.info`. Because that race is in `moq-archive`'s generic track writer, it affects both ROS topic tracks and camera catalog/video tracks: on offline `moq-ros export mcap`, `read_topics` (`rs/moq-ros/src/bag/export.rs:489`) fails with `moq-ros: reading t/%2Fstatus: not found` (exit 2), `replay()` (`rs/moq-ros/src/bag/archive.rs:278`) fails in `moq_archive::Consumer::open` when an interrupted camera broadcast has no `.info`, and `camera()` (`rs/moq-ros/src/bag/export.rs:291`) fails when a camera rendition track has no `.info`.

Implementation guidance:

1. **Distinguish absent optional topic and camera tracks from archive corruption on offline export (`rs/moq-ros/src/bag/export.rs`, `rs/moq-ros/src/bag/archive.rs`):**
   - Treat strictly `moq_archive::Error::NotFound` from `Consumer::open` (`archive.rs:278`) as an unrecorded camera broadcast (skipping that camera in both `replay()` and `export.rs`'s `camera()` so it does not fail requesting the omitted broadcast), and strictly `StreamError::NotFound` at subscribe time (or absence from the replay broadcast's listed tracks) as an unrecorded empty track for optional ROS topic tracks and camera catalog/video rendition tracks (`export.rs` `camera()`), printing a clear skip warning on stderr (matching `Read::Silent`'s diagnostic style) and skipping absent tracks cleanly in `#116`'s `Shelf::reserve` without failing export.
   - **Fail closed on everything else:** NEVER reuse `Headers::open`'s broader `gone` predicate (which also suppresses `Dropped`, `Evicted`, `Old`, and `TooFarBehind`), NEVER swallow `NotFound` on `ros/catalog` or `ros/lease`, and NEVER swallow `Consumer::run()` object-store errors, corrupt-object decode failures, or missing stored group objects for a track that has `.info`.
2. **Coordinate with upstream `moq-archive` without blocking on it:**
   - Track [moq-dev/moq#15299](https://github.com/moq-dev/moq/issues/15299) (`moq-archive` `producer/track.rs:423` skipping `.info` when `Finisher::finish()` races `subscribe()`) as a defense-in-depth upstream fix, but keep offline export resilient locally because catalog-vs-`TRACKS` ordering and `input_only` topics still produce valid archives whose optional tracks have no `.info`.
3. **Add deterministic archive-interruption and negative corruption tests:**
   - Cover interruption before the first frame, interruption after `ros/catalog` publication but before topic or camera `.info` persistence (both missing camera broadcast `.info` and missing video rendition `.info`), `input_only` topics present in `ros/catalog`, interruption after a real frame is recorded, and `ros/.end` vs `ros/catalog` ordering.
   - Include negative assertions confirming that missing `ros/lease`, missing `ros/catalog`, evicted/dropped track errors, or a missing/corrupt stored group object still fail `moq-ros export mcap` nonzero.
   - Run `nix develop --command just ci`.

## Closes

- [#128](https://github.com/moq-dev/robots/issues/128)

## Related

- [Optimize MCAP export, dump pipeline parallelism, and proven CRC32 throughput](/quest/m4/mcap-export-and-dump-throughput.md) - rewrites `bag/export.rs` and `bag/archive.rs` in open PR `#116` (coordinate with / land after `#116`; linked as `Related` rather than `Required` because it lives in `m4` and is claimed by `#116`)
- [Unify join live/replay typestate and shared discovery, offload media work, and bound archive RAM](/quest/m1/join-typestate-and-media-bag-offload.md) - shares archive replay and `bag/mod.rs` track-absence semantics
- [Require an authoritative live edge for dump and MCP history reads](/quest/m1/authoritative-live-edge-for-dump-and-mcp.md) - sibling `bag/export.rs` correctness quest for live `dump`

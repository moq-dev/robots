# [M] Require an authoritative live edge for dump and MCP history reads

## Goal

Eliminate silent newest-message and E-stop truncation in `moq-ros dump` (`rs/moq-ros/src/bag/export.rs`) and `moq-ros mcp` (`rs/moq-ros/src/mcp/resources/{sample,camera}.rs`) by determining the live history end from an authoritative relay edge—never from a locally cached first history group—and proving the fix with deterministic group-before-edge tests.

Non-goals: relaxing exact-message or E-stop assertions, adding retries or longer timeouts to paper over the race, or re-implementing `moq-net` subscription state internals inside `moq-dev/robots`.

## Plan

Decided 2027-01-02 (afk, `/quest-afk` — unsure, held for `/quest-back` because it gates `v0.1.0`): fix the root cause upstream in [moq-dev/moq#15292](https://github.com/moq-dev/moq/issues/15292) and gate `v0.1.0` (`quest/m2/first-release-setup.md`) on this quest after `#116` (`m4/mcap-export-and-dump-throughput`), rather than shipping a brittle `moq-net 0.22.6` subscribe-reordering workaround (which risks regressing `bag/export.rs:167-168` backfill ordering and open-group frame truncation in [moq-dev/moq#15114](https://github.com/moq-dev/moq/issues/15114)) or shipping `v0.1.0` with silent newest-message and E-stop truncation on exit 0.

Root cause verified against `moq-net 0.22.6`: `ServeLoop::adopt` (`lite/subscriber.rs:6969-6986`) sets `EdgeSource::Answer { answered: false }` while `Feed::default()` is `Feed::Live`, and `flight::largest_live` (`model/track/flight.rs:359-405`) ignores `EdgeSource`. When `Window::drain` (`rs/moq-ros/src/bag/export.rs:137-218`) or MCP (`rs/moq-ros/src/mcp/resources/sample.rs:97-105,140-144`, `rs/moq-ros/src/mcp/resources/camera.rs:231-235`) opens a ranged history subscription before `track.subscribe(None).await?.largest().await`, an early history group `g1` poisons `cache.largest`, stopping the export or query at `g1:0` and silently dropping newer messages (including E-stop lease transitions) while exiting 0.

Implementation guidance:

1. **Adopt the upstream `moq-net` authoritative-edge fix (`Cargo.toml`, `rs/moq-ros/src/bag/export.rs`, `rs/moq-ros/src/mcp/resources/{sample,camera}.rs`):**
   - Upgrade to the `moq-net` release resolving [moq-dev/moq#15292](https://github.com/moq-dev/moq/issues/15292) so `flight::largest_live` waits for an authoritative `EdgeSource` answer before resolving `largest()`.
   - Audit and verify live-edge queries in `bag/export.rs` (`Window::drain`, `camera()`) and `mcp/resources/{sample,camera}.rs` so no code path treats a locally buffered history group as the authoritative live boundary.
2. **Handle open multi-frame groups, empty tracks, and fail-closed edges safely:**
   - Ensure open multi-frame groups (camera `catalog.json`, video GOPs, and future timed batched groups from `/quest/m1/moq-track-policy-compression-and-batching.md`; note [moq-dev/moq#15114](https://github.com/moq-dev/moq/issues/15114)) are bounded and drained without truncating trailing frames in the edge group.
   - Preserve `Read::Silent` for genuinely empty tracks such as `/idle` (`rs/moq-ros/tests/record.rs:241`) while failing loudly (nonzero exit / error) whenever `ros/lease` has no authoritative edge or any track with an answered edge fails to reach that edge. For an ordinary topic that delivers neither frames nor an edge answer before `Window::quiet` expires, keep the current `Read::Silent` skip warning (`empty or no live edge reported`) until [moq-dev/moq#15113](https://github.com/moq-dev/moq/issues/15113) lets `moq-net` distinguish an empty track from an unanswered edge (if `#15113` ships in the same `moq-net` release as `#15292`, turn unanswered ordinary topics into hard errors; otherwise do not block `v0.1.0` on `#15113`).
3. **Add deterministic group-before-edge regression tests:**
   - Exercise the race over a real relay or transport-level test harness where the first history group arrives before `SUBSCRIBE_START` / the live edge answer (not merely an in-process mocked `edge` as in `rs/moq-ros/src/bag/export/test.rs:260-296`).
   - Cover `ros/lease` (including an E-stop transition at the newest edge), regular ROS topics, camera catalog and video tracks, an empty `/idle` track, and MCP history/camera reads (`sample.rs`, `camera.rs`).
   - Run `nix develop --command just ci`.

## Waiting

- moq-dev/moq: https://github.com/moq-dev/moq/issues/15292 lands a `moq-net` fix so `flight::largest_live` waits for an authoritative `EdgeSource` answer before resolving `largest()`

## Closes

- [#122](https://github.com/moq-dev/robots/issues/122)

## Related

- [Optimize MCAP export, dump pipeline parallelism, and proven CRC32 throughput](/quest/m4/mcap-export-and-dump-throughput.md) - rewrites `bag/export.rs` in open PR `#116` (linked as `Related` rather than `Required` because it lives in `m4` and is claimed by `#116`)
- [Harden @moq/ros framing and WASM init, cockpit E-stop preemption, and moq-ros mcp bounds](/quest/m2/js-cockpit-estop-and-mcp-hardening.md) - touches overlapping `mcp/resources/{sample,camera}.rs` paths
- [Consolidate robot cameras and audio into the single ros broadcast as named Hang catalog tracks](/quest/m1/single-broadcast-media-catalog-tracks.md) - consolidates camera catalog/video tracks read by `dump` and `mcp`
- [Fix MoQ track compression, max_age expiry, timed group batching, datagram policy, 32 MiB cap, and unlisted raw media](/quest/m1/moq-track-policy-compression-and-batching.md) - introduces timed multi-frame groups whose open edge groups must not truncate
- [Handle quiet and input-only topics during interrupted archive MCAP export](/quest/m1/archive-interrupted-quiet-topic-export.md) - sibling `bag/export.rs` correctness quest for offline archive export

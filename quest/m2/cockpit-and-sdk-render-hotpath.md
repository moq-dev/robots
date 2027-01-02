# [S] Eliminate browser cockpit layout thrash and SDK main-thread buffer/hashing overhead

## Goal

Keep `<moq-ros>` (`js/cockpit`) and `@moq/ros` (`js/ros`) comfortably inside the 16.6 ms (60 Hz) browser main-thread frame budget under high-rate telemetry, multi-camera grids, and 10 MiB latched topics by eliminating per-rAF synchronous style/layout flushes, per-video-frame HUD DOM mutations, `O(N)` sparkline array shifts and spread allocations, and multi-million-iteration JS `DataView` hashing loops.

Non-goals: rewriting `<moq-ros>`'s visual layout or custom-element API, or moving CDR decoding out of `rattle/ros_cdr` WASM (WASM handle/codec optimization lives in `/quest/m0/ros-cdr-flat-schema-and-codec-physics.md`).

## Plan

Decided 2027-01-02 with the maintainer (`/quest-plan` root causes and physics limits):

- **Eliminate browser main-thread layout thrash, DOM churn, and large-frame allocation/hashing stalls in `js/cockpit` and `js/ros` directly alongside the Rattle WASM handle work.** ✅ Removes forced synchronous layout recalculations on every animation frame (`getComputedStyle` at 60 Hz), prevents multi-camera grids from mutating DOM text nodes 30–60×/sec per tile, and eliminates main-thread jank on 10 MiB `/map` latched frames ahead of browser fan-out benchmarking (rejected: capping topic/camera refresh rates as a workaround while leaving per-frame layout flushes intact).

Implementation guidance:

1. **Remove forced layout flush and per-frame allocations in `js/cockpit/src/inspect.ts`:**
   - Read `--_accent` once on mount and again once a second, so a theme change on any ancestor still reaches the sparklines, instead of calling `getComputedStyle(parent).getPropertyValue("--_accent")` on every animation frame.
   - Replace each sparkline's `history.shift()` (`O(N)`) and `Math.min(...history)` / `Math.max(...history)` (24 spread allocations per frame across 12 series) with a fixed-length `Float64Array` ring buffer and a zero-allocation scalar min/max scan; cache the `CanvasRenderingContext2D` per chart instead of calling `canvas.getContext("2d")` every frame.
   - Avoid rewriting `tree.textContent` when the formatted preview string is unchanged.
2. **Throttle video HUD DOM writes in `js/cockpit/src/cameras.ts`:**
   - Stop rewriting `hud.textContent` on every decoded video frame (`scope.watch(renderer.out.timestamp, update)` runs 30–60×/sec × N cameras). Update HUD text on a bounded cadence (e.g., 4 Hz alongside bitrate/stats or immediately on error/status/resolution change) and skip writes when the formatted string is identical.
3. **Eliminate 10 MiB main-thread hash stalls in `js/ros/src/topic.ts`:**
   - In `js/ros/src/topic.ts`, replace the byte/u32 JS `DataView` hashing loop over entire `transient_local` payloads (2.6M iterations on the main thread for a 10 MiB `/map`) with fast chunked/WASM hashing or exact group/frame sequence deduplication (verifying that repeated retained snapshots from multi-writer updates still deduplicate identically without blocking the main thread).
4. **Measure and verify:**
   - Add repeatable Bun microbenchmarks covering `preview`/sparkline tick cost, and 10 MiB `transient_local` deduplication (reporting median + range across ≥ 5 alternating pairs), and verify all tests pass with `nix develop --command just test-js-ros` and `just test-js-cockpit`.

## Related

- [Harden @moq/ros framing and WASM init, cockpit E-stop preemption, and moq-ros mcp bounds](/quest/m2/js-cockpit-estop-and-mcp-hardening.md) - replaces `payloadOf()`'s repeated buffer doubling and copying
- [Replace RSC\x01 with flat-indexed RSC\x02 compiled schema handle and push ros_cdr to physics limits](/quest/m0/ros-cdr-flat-schema-and-codec-physics.md) - eliminates WASM schema-copy and `Twist` JSON/WASM round-trip overhead in `js/ros`
- [Re-run x86_64 transport benchmark post-#56 and add browser fan-out](/quest/m3/livekit-benchmark.md) - exercises headless browser fan-out at 1, 5, and 20 viewers

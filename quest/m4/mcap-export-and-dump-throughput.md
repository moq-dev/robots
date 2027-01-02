# [M] Optimize MCAP export, dump pipeline parallelism, and proven CRC32 throughput

## Goal

Close the 13.6% Zstd MCAP export throughput regression tracked in `#99` (`298.45 -> 257.97 MiB/s` on Linux `aarch64`, where `rattle/ros_mcap`'s 4-table software CRC32 took 36% of user CPU vs 1.4% in hardware `crc32fast`) and push both `moq-ros dump` and `moq-ros export mcap` toward hardware network, multi-core compression, and disk bandwidth limits by removing `Window::assembling`'s global network serialization mutex, moving external sort/zstd/CRC32/`sync_all()` off Tokio threads with parallel chunk compression and large buffered I/O, and widening `rattle/ros_mcap`'s proven pure-Rattle IEEE CRC32 folding (slice-by-8/16) while tracking hardware `CRC32`/`PCLMULQDQ` support upstream in https://github.com/kixel-ai/snek/issues/992.

Non-goals: replacing `Export::video()`'s JSON round trip (handled in `/quest/m1/camera-pipeline-kodecs-and-zero-copy.md`), injecting an unverified/host `crc32fast` callback into `rattle/ros_mcap`, relaxing MCAP v0 CRC verification or deterministic `(log_time, channel_id, sequence)` ordering, weakening bounded scratch RAM or interrupted-archive recovery, or implementing hardware CRC32 compiler intrinsics inside `moq-dev/robots` (tracked upstream in `kixel-ai/snek#992`).

## Plan

Decided 2027-01-02 with the maintainer (`/quest-plan` root causes and physics limits):

- **Optimize `bag/export.rs` + `bag/mcap.rs` pipeline parallelism and `rattle/ros_mcap`'s pure-Rattle CRC32 folding locally, and track proven hardware `CRC32`/`PCLMULQDQ` upstream in https://github.com/kixel-ai/snek/issues/992 (no temporary host `crc32fast` callback).** ✅ Removes the global mutex serializing all 64 dump tracks to 1 frame in flight, moves heavy CPU/disk work off Tokio with multi-threaded chunk zstd, recovers pure-Rattle CRC32 speed without breaking pure-Rattle provenance or `m4` parity, and gives `kixel-ai/snek#992` clean ARM64 + x86-64 measurements for the final hardware-CRC32 jump (rejected: adding a temporary Rust `crc32fast` callback; optimizing CRC32 alone while leaving network/sort/zstd serialized).

Implementation guidance:

1. **Compute hardware ceilings and freeze paired `swole` harnesses (`benches/`):**
   - Benchmark (a) `100,002 × 384 B` (~38.4 MiB) Zstd and uncompressed MCAP export (matching `#99`'s workload, isolating export separately from `mcap` oracle readback as well as end-to-end), (b) multi-track live `dump` over a simulated high-BDP link (40–100 ms RTT), and (c) multi-camera `CompressedVideo` export.
   - Compute hardware ceilings (NVMe/page-cache write GB/s, multi-core Zstd GB/s, link rate × BDP, CRC32 cycles/byte) and keep only gains verified across ≥ 5 alternating A/B pairs under `quest gate` on Linux `aarch64` and `x86_64`.
2. **Un-serialize `moq-ros dump` and `export mcap` network/track reads (`rs/moq-ros/src/bag/export.rs`):**
   - Remove the global `Window::assembling()` `tokio::sync::Mutex<u64>` held across `frame.read_all().await` (which collapses 64 concurrent tracks to 1 frame in flight over the link).
   - Bound in-flight frame assembly bytes cleanly with an async byte-budget semaphore (permitting concurrent frames up to a bounded memory budget), and allow bounded multi-track concurrency during offline `export mcap` as well.
   - **Preserve `Window::quiet()` liveness across slow multi-second frame transfers:** `Window::quiet()` (`rs/moq-ros/src/bag/export.rs`) previously waited on the assembly mutex so an in-flight transfer never triggered `Read::Silent`. Track **per-chunk receive progress** (bumping an `AtomicU64` progress counter on every chunk received via `read_chunk()` and/or treating active in-flight assemblies with ongoing chunk progress as live activity) so a 10 MiB `/map` taking > 1 s (`BASELINE_WAIT`) never causes `quiet()` to return `Silent` and drop other waiting tracks; add a deterministic slow-large-frame regression test (> `BASELINE_WAIT`) confirming sibling topics still wait and export cleanly.
3. **Offload and parallelize sort, zstd compression, and buffered I/O (`rs/moq-ros/src/bag/mcap.rs`, `bag/mcap/writer.rs`):**
   - Move `Sort::push`, `Sort` spills, k-way merge, chunk encoding/CRC32, Zstandard compression, and `file.sync_all()` off Tokio worker threads onto dedicated blocking workers fed by a bounded channel, instead of holding `std::sync::Mutex<Export>` on async workers, so async network/object-store tasks never stall.
   - Replace serial `zstd::bulk::Compressor::new(0)` in `rs/moq-ros/src/bag/mcap/writer.rs` with pipelined multi-core chunk Zstd compression (compressing completed MCAP chunks in parallel while preserving exact deterministic chunk order and CRC/index layout on disk).
   - Replace default 8 KiB `BufWriter`s (`writer.rs`, `mcap.rs`) and per-sample multi-syscall scratch reads/writes with large (256 KiB–1 MiB) buffered I/O and single fixed-header stack reads/writes.
4. **Widen proven pure-Rattle CRC32 folding (`#99`, `rattle/ros_mcap/src/crc.rt`):**
   - Widen `rattle/ros_mcap/src/crc.rt`'s pure-Rattle IEEE CRC32 from slice-by-4 to slice-by-8 / slice-by-16 (testing L1 cache footprint vs throughput on both `aarch64` and `x86_64`), keeping all MIR proofs (`#![total]`, `#![never_panics]`, fallible allocation, exact framing, and table/folding equivalence against the bitwise oracle) green.
   - Report ARM64 and x86-64 plain and Zstd throughput + peak RSS (plus `perf` CRC32 CPU share) in PR `## Validation`, and post the updated post-slice-by-8/16 measurement on https://github.com/kixel-ai/snek/issues/992.
5. **Verification:**
   - Keep the bitwise CRC32 oracle, `mcap::MessageStream` differential readback, interrupted-recording recovery, Rust/WASM parity (`just test-crate ros_mcap`), and run `nix develop --command just ci`.

## Closes

- [#99](https://github.com/moq-dev/robots/issues/99) - recovers MCAP export throughput with wider proven CRC32 folding and parallel export pipeline

## Related

- [Switch camera pixel conversion to kodecs and eliminate JPEG/RGB/JSON hot-path overhead](/quest/m1/camera-pipeline-kodecs-and-zero-copy.md) - writes `CompressedVideo` CDR directly in `Export::video()`
- [Build native Rattle MoQ client, media hardware seam, and cloud archive drivers](/quest/m4/native-moq-media-and-archive-drivers.md) - consumes the faster `rattle/ros_mcap` core
- https://github.com/kixel-ai/snek/issues/992 - upstream proven hardware CRC32 primitive (`CRC32` / `PCLMULQDQ`) for closing the remaining software-vs-hardware gap

## Hosts

- linux - required for `snek prove --write`, `just upload`, `perf`, and ARM64/x86-64 `swole` measurements

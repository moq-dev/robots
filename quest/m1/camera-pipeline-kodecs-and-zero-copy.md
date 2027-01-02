# [M] Switch camera pixel conversion to kodecs and eliminate JPEG/RGB/JSON hot-path overhead

## Goal

Narrow the 2× robot CPU gap (`64.6%` vs LiveKit `32.3%` for 1 viewer in [`bench/RESULTS.md`](/bench/RESULTS.md)) and unnecessary per-frame latency in `moq-ros`'s camera and media pipeline by dogfooding `moq-dev/kodecs` (`kodecs-yuv` proven SIMD pixel conversions), replacing `jpeg-decoder` (which pulls `rayon` and wakes a 32-thread pool 30×/sec while doing YCbCr→RGB24→I420 double color conversion) with single-threaded SIMD `zune-jpeg` direct YCbCr→I420 decoding, and eliminating per-frame `Bytes::copy_from_slice`, CDR→JSON→`Value` round-trips, double `spawn_blocking` hops, and per-frame `discovered_readers()` scans — measuring every step against hardware bandwidth and frame-time ceilings.

Non-goals: switching the software H.264 encoder (handled in `/quest/m1/kodecs-h264-software-encoder.md`, which waits for a `moq-video` release), writing a custom H.264 encoder inside `moq-dev/robots` (H.264 encoding lives in `moq-dev/kodecs` / `moq-video`), weakening hardware encoder auto-selection (Jetson `libnvv4l2`, NVENC, VAAPI, V4L2 remain preferred whenever available), or changing `hang` wire formats.

## Plan

Decided 2027-01-02 with the maintainer (`/quest-plan` root causes and physics limits):

- **Dogfood `moq-dev/kodecs` (`kodecs-yuv` here, `kodecs-h264-encode` in `/quest/m1/kodecs-h264-software-encoder.md`) and single-threaded `zune-jpeg` YCbCr→I420, and file upstream `kodecs-yuv` gaps (`Packed::Bgr`, `Format::Uyvy`) on `moq-dev/kodecs` rather than adding parallel encoders or third-party YUV crates inside `robots`.** ✅ Removes `jpeg-decoder` + `rayon` 32-thread spin-wait, replaces scalar pixel loops and full-frame `bgr8` copies with `kodecs-yuv`'s AVX2/SSE2/NEON SIMD kernels (tracking `Packed::Bgr` + `Format::Uyvy` in https://github.com/moq-dev/kodecs/issues/1069), and keeps one codec core across the Rust bridge and `m4`'s native Rattle binary (rejected: keeping `openh264` or adding `libx264` directly in `robots`; keeping `jpeg-decoder`/`rayon` or scalar YUV loops).

Implementation guidance:

1. **Compute hardware limits and freeze a `swole` media benchmark (`benches/`):**
   - At 720p30 (33.3 ms frame budget), one I420 frame is 1.38 MiB (~0.03 ms DRAM copy at 50 GB/s) and one `rgb8`/`bgr8` frame is 2.76 MiB (~0.06 ms DRAM copy). Target <2 ms total JPEG/raw decode + YUV conversion on 1 core with zero extra full-frame allocations.
   - Measure 720p and 1080p `jpeg`, `rgb8`, `bgr8`, `rgba8`, `bgra8`, `yuyv`, `uyvy`, `nv12`, and H.264 passthrough ingest (`up`) + `CompressedVideo` emit (`join`) with `swole` + `perf` before editing, and verify end-to-end 1-viewer CPU and camera delay in `bench/` (`teleop-bufferbloat` / `fanout` / `latched-video`).
2. **Replace `jpeg-decoder` (`rayon` + RGB24→I420) with `zune-jpeg` direct YCbCr→I420 (`rs/moq-ros/Cargo.toml`, `rs/moq-ros/src/media.rs`):**
   - Remove `jpeg-decoder` from `rs/moq-ros/Cargo.toml` (dropping the `rayon` thread-pool dependency from the JPEG path) and reuse `zune-jpeg` (already in `Cargo.lock` via `moq-video`).
   - Decode JPEG with `raw_output().decode_into_planes(...)`, which writes each component at its native subsampling, directly into the `I420` planes for 4:2:0 (`ColorSpace::YCbCr` would interleave and upsample to a full 3-byte frame). Subsample 4:2:2 and 4:4:4 chroma and fill neutral chroma for grayscale, without allocating a 2.76 MiB RGB24 frame or performing YCbCr→RGB→YCbCr double color-space conversion. Handle 4:2:0, 4:2:2, 4:4:4, and grayscale JPEGs accurately and enforce `MAX_MEDIA_BYTES` pre-allocation dimension caps.
   - **Preserve exact color range and matrix (JFIF full-range BT.601 vs `moq-video` limited-range BT.709):** JFIF JPEGs carry full-range BT.601 YCbCr while `moq-video`'s `Color::infer(size)` defaults to limited-range BT.709 above 576 lines (and rejects mismatched `Surface` vs `Config::color` with `Error::ColorMismatch`). Either label the decoded `I420` surface as full-range BT.601 and configure `moq_video::encode::Config::color` to match (verified across `openh264`, NVENC, VAAPI, V4L2, and VideoToolbox), or convert the decoded planes to limited-range BT.709 directly in YUV space without an RGB round-trip; add a 720p color-accuracy test checking known saturated black/white/red/green/blue patches against the reference decoder so range crush or BT.601↔BT.709 hue shifts fail CI.
3. **Adopt `kodecs-yuv` SIMD conversions (`rs/moq-ros/Cargo.toml`, `rs/moq-ros/src/media.rs`):**
   - Replace `media.rs`'s hand-written scalar `packed_422_to_i420`, `nv12_to_i420`, and `I420::from_rgb`/`from_rgba`/`from_bgra` paths with `kodecs-yuv` (`from_rgb` for `Rgb`/`Rgba`/`Bgra`, `yuyv_to_i420`, `nv12_to_i420`).
   - For `bgr8` and `uyvy`: use `kodecs_yuv::Packed::Bgr` and `uyvy_to_i420` once https://github.com/moq-dev/kodecs/issues/1069 ships in a published `kodecs-yuv` release; until then, replace `bgr_to_i420`'s full-frame 2.76–6.2 MiB `vec![0u8; row * height]` allocation with a tiny L1-resident row-pair scratch buffer (`2 * width * 3` bytes) feeding `kodecs_yuv::from_rgb` (zero full-frame heap allocation) and mark the deletion trigger on `moq-dev/kodecs#1069`.
4. **Eliminate per-frame copies, JSON round-trips, double `spawn_blocking` hops, and reader scans (`rs/moq-ros/src/lib.rs`, `media.rs`, `foxglove.rs`, `bag/mcap.rs`):**
   - In `LiveTopic::forward` (`lib.rs`), convert `sample_payload` to `Bytes` **once** and pass a ref-counted `Bytes` clone to `media.send(...)` instead of `Bytes::copy_from_slice` (`lib.rs`).
   - Wire `media.rs` (`lib.rs`) and `join`/`foxglove`/`bag/mcap` (`lib.rs`, `foxglove.rs`, `bag/mcap.rs`) to the proven zero-JSON media header extraction and `foxglove_msgs/msg/CompressedVideo` CDR1 encoding exports added to `rattle/ros_cdr` by `/quest/m0/ros-cdr-flat-schema-and-codec-physics.md` (verified by RIHS01 type hash at topic setup, falling back to `CompiledSchema` only for non-standard/custom layouts — never adding hand-written Rust CDR codecs).
   - Merge the two sequential `spawn_blocking` jobs per frame (`lib.rs` + `media.rs`) into **one** blocking decode+convert job producing a ready `VideoFrame`.
   - In `media.rs`, preserve length-prefix-first disambiguation (`256..=511`-byte NAL units start with `00 00 01`, covered by `length_prefix_that_looks_like_a_start_code_is_reframed`): only optimize `annex_b()` by validating 4-byte length tiling in a zero-allocation scan before allocating/reframing, returning `payload.clone()` immediately when length tiling fails (never short-circuiting on `is_annex_b`).
   - Replace per-frame `graph.has_reader(...)` (`lib.rs`, which clones `participant.discovered_readers()`) with the shared discovery watcher from `/quest/m1/join-typestate-and-media-bag-offload.md`.
5. **Verification:**
   - Report paired `swole` measurements (median + range across ≥ 5 alternating pairs under `quest gate`) for JPEG→I420, `bgr8`/`yuyv`/`nv12`→I420, H.264 passthrough, and `CompressedVideo` emit, plus `bench/` 1-viewer CPU & camera delay before vs after.
   - Run `nix develop --command just ci`.

## Required

- [Replace RSC\x01 with flat-indexed RSC\x02 compiled schema handle and push ros_cdr to physics limits](/quest/m0/ros-cdr-flat-schema-and-codec-physics.md) - provides the proven `rattle/ros_cdr` zero-JSON media header and `CompressedVideo` CDR1 exports
- [Unify join live/replay typestate and shared discovery, offload media work, and bound archive RAM](/quest/m1/join-typestate-and-media-bag-offload.md) - provides the discovery watcher and the `LiveMedia` worker this optimizes

## Related

- [Switch the software H.264 encoder from openh264 to kodecs](/quest/m1/kodecs-h264-software-encoder.md) - closes the rest of the encoder CPU gap once `moq-video` releases it
- [Re-run x86_64 transport benchmark post-#56 and add browser fan-out](/quest/m3/livekit-benchmark.md) - re-measures `bench/RESULTS.md` once camera CPU and latency optimizations land
- [Port RPC rendezvous/proxy, media framing, motion/forwarder state, and CLI/TOML config cores to native Rattle](/quest/m4/ros-rpc-and-media-core.md) - ports the unified media validators and Annex-B/CompressedVideo framing into `rattle/ros_config_media`
- [Optimize MCAP export, dump pipeline parallelism, and proven CRC32 throughput](/quest/m4/mcap-export-and-dump-throughput.md) - rewrites the rest of the export pipeline around `Export::video()`

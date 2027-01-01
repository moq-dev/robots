# [S] Harden media bridge lifecycle, async offloading, audio fail-closed parsing, and NAL deduplication

## Goal

Fix concrete latency, memory-leak, fail-open, and CPU bugs in `rs/moq-ros/src/media.rs` and `LiveMedia` (`rs/moq-ros/src/lib.rs`): offload JPEG/I420/audio work off Tokio async workers, release idle frames and encoders at zero viewers (while keeping catalog-demand producer discovery intact), fail closed on unknown audio formats, delete redundant bitstream/resampler/gate code, and remove `observe_fastdds_transport`'s 20 ms allocation overhead.

Non-goals: adding new hardware encoder backends, delaying `RawVideoProducer` registration past catalog demand (which is required so raw/JPEG cameras remain discoverable in the `.hang` catalog), changing camera catalog schemas, or changing `moq-video` / `moq-mux` upstream APIs.

## Plan

Decided 2027-01-01 with the maintainer (`/quest-plan` audit):

- **Harden `media.rs` / `LiveMedia` and delete redundant wrappers (`OnDemandGate`, linear `AudioPcmFrame::resample`, hand-rolled NAL scanning).** ✅ Stops Tokio worker starvation, closes a 64 MiB idle-frame leak and fail-open audio interpretation, and reuses `moq-mux`/`moq-audio` instead of maintaining parallel codec parsers.

Implementation guidance:

1. **Fix `LiveMedia` zero-viewer teardown (`rs/moq-ros/src/lib.rs`):**
   - Clear `unshown: Option<MediaSample>` when `viewers.wanted_changed()` drops to `false` (`lib.rs:1430-1437`) so a 64 MiB raw frame is not retained while idle.
   - Drop `self.raw_video` and `self.audio` encoder state in `LiveMedia::idle` (`lib.rs:1508-1524`) instead of only calling `.discontinuity()`, fulfilling `VISION.md`'s zero-viewer encoder teardown invariant. Keep catalog-demand creation of `RawVideoProducer` (`lib.rs:1411-1413`) unchanged so raw/JPEG cameras stay discoverable (`RawVideoProducer::write` at `media.rs:1160-1166` already skips conversion and encoding until `"video"` is wanted).
   - Call `.finish()` on the previous passthrough track during codec switches (`lib.rs:1580-1595`).
2. **Offload CPU-heavy media transforms off Tokio async workers (`rs/moq-ros/src/media.rs`):**
   - Move `RawImageFrame::to_i420` (`media.rs:846-953`), `JpegDecoder::decode` (`media.rs:823`), and audio resampling off the Tokio async executor onto a bounded blocking worker (`spawn_blocking` / dedicated media thread) so image decoding cannot stall control tracks or lease ticks.
3. **Fail closed on audio formats and delete redundant code (`rs/moq-ros/src/media.rs`):**
   - Replace the fail-open `_ =>` catch-all in `decode_audio_pcm` (`media.rs:1068-1079`) with `Err(MediaError::Unsupported(...))` so unknown encodings (`pcm-s24`, `pcm-u8`, `flac`, etc.) are never misinterpreted as `f32`.
   - Delete `OnDemandGate` (`media.rs:955-981`, unused shadow counter), naive un-antialiased `AudioPcmFrame::resample` (`media.rs:1375-1413`, delegating to `moq-audio`'s resampler), and redundant H.264/H.265/AV1 bitstream/keyframe parsing (`media.rs:268-278,425-683`) already provided by `moq_mux::codec::{h264,h265,av1}`.
   - Fix `h264_sei_has_recovery_point` (`media.rs:451-498`): walk **all** SEI messages in the NAL without copying the entire NAL (streaming unescape in-place, or calling `moq_mux`'s `sei_has_recovery_point` directly) so intra-refresh H.264 streams packing a timing SEI ahead of a recovery point still register as keyframes. Add a regression test with another SEI message preceding the recovery point.
4. **Fix `observe_fastdds_transport` (`rs/moq-ros/src/lib.rs:2157`, `rs/moq-ros/src/graph.rs:175`):**
   - Short-circuit once `DiscoveryMonitor` has already warned (avoiding env reads and `Vec` allocations every 20 ms) and only classify genuine FastDDS SHM locators as `LocatorKind::SharedMemory` rather than every non-UDP locator.
5. **Verification:**
   - Add unit tests covering: `unshown` cleared + encoder dropped on `wanted_changed() == false`, unknown audio format rejected with `MediaError::Unsupported`, multi-SEI recovery-point detection without full-NAL copy, and `observe_fastdds_transport` locator classification.
   - Run `nix develop --command just ci`.

## Related

- [Delete dead moq-ros-dds mocks, split lib.rs, extract moq-ros-client, and feature-gate operator tools](/quest/m1/split-moq-ros-and-delete-mocks.md) - extracts `LiveMedia` into `media_bridge.rs`

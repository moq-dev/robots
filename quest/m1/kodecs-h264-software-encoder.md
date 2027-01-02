# [S] Switch the software H.264 encoder from openh264 to kodecs

## Goal

Replace the vendored C++ `openh264` software encoder in `rs/moq-ros` with the proven native Rattle `kodecs-h264` encoder through `moq-video`'s `kodecs-h264-encode` feature, and measure the CPU it saves at 720p30.

Non-goals: writing an encoder inside `moq-dev/robots`, or changing hardware encoder priority (Jetson `libnvv4l2`, NVENC, VAAPI, V4L2 and VideoToolbox stay preferred).

## Plan

Decided 2027-01-02 with the maintainer (`/quest-plan` root causes and physics limits):

- **Use `kodecs-h264-encode` from `moq-video` as the only software encoder.** ✅ Drops vendored C++ and keeps one codec core through `m4` (rejected: keeping `openh264`; adding `libx264` directly).

Implementation guidance:

1. Move `moq-video` in `rs/moq-ros/Cargo.toml` to the release that exposes `kodecs-h264-encode`, and swap it for `openh264`.
2. Check that color range and matrix still match what the encoder is told, using the color-accuracy test from the camera quest.
3. Report 720p30 encode CPU, delay and bitrate against `openh264` and `bench/RESULTS.md`, over at least 5 alternating pairs. File any measured encoder bottleneck on `moq-dev/kodecs` with `perf` data.
4. Run `nix develop --command just ci`.

## Required

- [Switch camera pixel conversion to kodecs and eliminate JPEG/RGB/JSON hot-path overhead](/quest/m1/camera-pipeline-kodecs-and-zero-copy.md) - adds the media benchmark and color test this is measured with

## Waiting

- moq-dev/moq: publish `moq-video` 0.22.12 or later with the `kodecs-h264-encode` feature, which is on `main` but not in 0.22.11 (check `https://crates.io/crates/moq-video/versions`)

## Related

- [Re-run x86_64 transport benchmark post-#56 and add browser fan-out](/quest/m3/livekit-benchmark.md) - re-measures the one-viewer CPU gap

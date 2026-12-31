# [M] Hardware video and audio bridge (moq-video and moq-audio)

## Goal

Integrate `moq-video` and `moq-audio` into `moq-ros` for both **direct hardware cameras** (`--camera front:/dev/video0` via V4L2 / NVIDIA Jetson `libnvv4l2` VIC zero-copy / NVENC / VAAPI) and **ROS 2 image/audio topics** (`sensor_msgs/Image`, `foxglove_msgs/CompressedVideo`, `ffmpeg_image_transport`, `sensor_msgs/CompressedImage`, `foxglove_msgs/RawAudio`, `CompressedAudio`), with on-demand encoding (0% GPU/CPU when unwatched), KBR uplink bitrate adaptation + simulcast rung shedding, dynamic resolution changes, and zero-copy H.264/H.265/AV1 passthrough (eliminating LiveKit `ros-portal`'s CPU JPEG transcode round-trips).

Non-goals: GStreamer pipeline strings or `libwebrtc` dependencies, browser WebCodecs playback UI (owned by `/quest/m2/web-cockpit.md`), or GPU point-cloud rendering.

## Plan

- **Direct hardware camera capture (`moq-ros up --camera <name>:<device>`):**
  - Publish each camera as `<prefix>/cam/<name>.hang` using `moq_video::encode::publish_capture` / `encode::Producer` wired to the session's shared `moq_net::bandwidth::Allocator` (so multiple cameras + audio + ROS telemetry divide uplink bandwidth cleanly under `kongest` KBR congestion control).
  - Default `on_demand = true`: advertise the `hang` catalog upfront, keep the camera and hardware encoder closed when 0 viewers subscribe, and start on a keyframe on the first subscriber.
  - Support multi-rung simulcast (`sd` + `hd` chained via `Options::lower`) so congested links shed HD automatically without stalling SD or `/cmd_vel`.
  - Exercise NVIDIA Jetson (`libnvv4l2` VIC NVMM), VAAPI, NVENC, and generic V4L2 M2M hardware backends through `moq-video`'s codec-agnostic API, plus `kodecs-h264` software fallback where no hardware encoder exists (e.g. Raspberry Pi 5 / Jetson Orin Nano / headless CI).
- **ROS 2 video topics (zero-copy first, hardware fallback):**
  - **Outbound:**
    - `foxglove_msgs/msg/CompressedVideo` and `ffmpeg_image_transport_msgs/msg/FFMPEGPacket` (H.264/H.265/AV1): extract Annex-B / AVCC access units and publish **zero-copy** directly into `<prefix>/cam/<topic>.hang` without decoding or re-encoding.
    - `sensor_msgs/msg/Image` (`rgb8`, `bgr8`, `rgba8`, `bgra8`, `mono8`, `yuyv`/`uyvy`/`nv12`) and JPEG `sensor_msgs/msg/CompressedImage`: decode/convert only while remote subscribers exist, feed `moq_video::encode::Producer` (hardware encode + bitrate adaptation), and recreate the encoder cleanly on mid-stream resolution changes (fixing LiveKit's frozen first-frame dimensions).
  - **Inbound (`moq-ros join`):**
    - Default to republishing compressed H.264/H.265/AV1 directly as `foxglove_msgs/msg/CompressedVideo` (zero decode/re-encode cost for Foxglove/RViz/GPU SLAM!).
    - Support `--decode-image` opt-in using `moq_video::decode::Consumer` (NVDEC / Jetson / VAAPI hardware decode) to output raw `sensor_msgs/msg/Image` directly into local DDS without LiveKit's decode → CPU JPEG Q90 → decode round-trip.
- **Audio topics (`moq-audio`):**
  - Bridge `foxglove_msgs/msg/RawAudio` and `CompressedAudio` onto Opus `hang` audio tracks at high priority (`100`), supporting mono and stereo and arbitrary standard sample rates (resampling cleanly rather than fixing 100 Hz steps or requiring restarts).
- **Catalog integration:** list all active camera/video/audio broadcasts in `ros/catalog` with source metadata (topic vs direct device, codec, resolutions) and stamp `<prefix>/cam/*.hang` frames on the same shared bridge clock epoch as `<prefix>/ros` (including `lease.changed_at`) so `@moq/ros`, `<moq-ros>`, `moq-ros mcp`, and MCAP exports align cameras with telemetry and E-stop transitions accurately.
- **Verification:**
  - Automated CI tests with synthetic raw `sensor_msgs/Image` (including mid-stream 320×240 → 640×480 resolution change), pre-encoded H.264 `CompressedVideo` verifying zero-copy byte identity end-to-end, on-demand idle test verifying 0 frames encoded at 0 subscribers, and `moq-audio` round-trip.
  - Documented hardware smoke target (`just test-video-hw`) for Jetson Orin NX / VAAPI / NVENC hosts.

## Required

- [Pure-Rust RTPS/DDS bridge and zero-config CLI (moq-ros up and join)](/quest/m1/dds-rtps-bridge.md) - integrates video/audio tracks into `moq-ros up`, `moq-ros join`, and `ros/catalog`

## Related

- [Instant embeddable web cockpit (moq-ros element)](/quest/m2/web-cockpit.md) - plays these `.hang` camera broadcasts via `<moq-watch>`
- [On-robot flight recorder and lossless MCAP export (moq-archive)](/quest/m3/flight-recorder-and-mcap.md) - archives these video tracks alongside CDR topics
- [Head-to-head bufferbloat and fan-out benchmark vs LiveKit and Zenoh](/quest/m3/livekit-benchmark.md) - benchmarks camera latency and Jetson GPU/CPU draw

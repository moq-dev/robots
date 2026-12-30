# [M] Instant embeddable web cockpit (moq-ros element)

## Goal

Ship `js/cockpit` (`@moq/ros-cockpit`), exposing a zero-install `<moq-ros>` custom element (plus standalone page entry) that opens any robot MoQ URL in a browser with an adaptive multi-camera WebCodecs grid, live topic tree and JSON inspector/plotter, auto-generated Service & Action forms, keyboard/gamepad `cmd_vel` teleop with dead-man E-stop, and a live ↔ DVR scrubber—all embeddable directly on `moq.dev` or `moq-dev/demos`.

Non-goals: replacing RViz/Foxglove's full 3D plugin ecosystem (handled by `/quest/m3/foxglove-bridge.md` and `moq-ros join`), SaaS accounts/billing UI, or heavy WebGL simulator scenes.

## Plan

- **Embed contract & browser hygiene:**
  - Export `./element` (`<moq-ros url="..." archive="..." compact>`) and headless `./embed` controller, borrowing an optional `Moq.Connection` without mutating it, staying completely idle (zero subscriptions) when off-screen/hidden/paused, releasing all handles cleanly on disconnect/unmount, and styling via `--_*` CSS custom-property aliases matching `moq.dev`'s Midnight Tide palette defaults.
  - Keep first-load JS/WASM bundle lean and lazy-load optional panels so camera playback starts immediately.
- **Core cockpit panels:**
  - **Multi-camera grid:** mounts `<moq-watch visible="20%">` for every `.hang` camera in `ros/catalog`, auto-pausing off-screen tiles and displaying per-camera codec, resolution, bitrate, and glass-to-glass latency HUD.
  - **Topic explorer & live plotter:** lists every topic from `ros/catalog` without subscribing until clicked; clicking subscribes lazily via `@moq/ros`, renders structured JSON trees, and plots numeric fields (`imu`, `odom`, `battery`) in lightweight live sparklines.
  - **Services & Actions drawer:** generates typed request/goal forms directly from `ros/catalog`'s JSON Schemas, streams live Action feedback, and wires a Cancel button to `AbortSignal`.
  - **Teleop bar:** keyboard (WASD/arrows) and HTML5 Gamepad API publishing `/cmd_vel` via `robot.teleop()`, showing exclusive lease owner, latency, and a prominent spacebar / click E-stop that latches stop on the reliable `lease` stream and displays the robot's echoed E-stop acknowledgement.
  - **Live ↔ DVR scrubber:** rewinds cameras (`<moq-watch archive="...">`) and timed ROS tracks (`Start::Time`) in lockstep across the robot's in-RAM `max_age` ring or a `moq-archive` URL, snapping back to live with one click.
- **Verification:**
  - Headless-Chromium + local `moq-relay` + `moq-ros up` smoke test verifying: zero topic subscriptions while idle/unclicked, camera canvas frame paint, topic click → decoded JSON render, Service call + Action feedback/cancel, teleop `cmd_vel` delivery + E-stop on disconnect, and embed lifecycle cleanup.

## Required

- [TypeScript and WASM SDK (@moq/ros)](/quest/m2/js-ros-sdk.md) - provides catalog, CDR decoding, teleop leases, and Service/Action APIs
- [Hardware video and audio bridge (moq-video and moq-audio)](/quest/m1/hardware-video-bridge.md) - provides live `.hang` camera tracks played in the cockpit grid

## Related

- [Static binary, OCI image, and npm release pipeline](/quest/m2/release-packaging.md) - publishes `@moq/ros-cockpit` alongside `@moq/ros` and `moq-ros`
- [On-robot flight recorder and lossless MCAP export (moq-archive)](/quest/m3/flight-recorder-and-mcap.md) - supplies long-horizon `moq-archive` streams for the DVR scrubber

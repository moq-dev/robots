# [S] Zero-ROS remote CLI (topic list, echo, pub, hz)

## Goal

Add remote inspection and publishing subcommands to the `moq-ros` binary (`topic list`, `topic info`, `topic echo`, `topic pub`, `topic hz`, and `graph`) that talk directly to a robot's MoQ broadcast—decoding live CDR tracks to JSON via `rattle/ros_cdr` and encoding JSON commands to CDR—so operators can inspect, debug, and drive remote robots from macOS, Linux, or CI with **zero ROS 2 installation**.

Non-goals: Services and Actions CLI subcommands (owned by `/quest/m1/services-and-actions.md`), recording/MCAP export (owned by `/quest/m3/flight-recorder-and-mcap.md`), or replacing local `ros2` CLI inside a local ROS graph (`moq-ros join` already lets standard `ros2` commands work transparently).

## Plan

- **Subcommands (`rs/moq-ros/src/cli/`):**
  - `moq-ros topic list <url> [--types] [--qos] [--json]` — reads `<prefix>/ros` `catalog` snapshot (no per-topic subscribe, instant output).
  - `moq-ros topic info <url> <topic>` — prints ROS type, RIHS01 hash, QoS profile, MoQ track priority/mode, and JSON Schema.
  - `moq-ros topic echo <url> <topic> [--once] [--raw-cdr] [--pretty] [--max-delay <dur>]` — subscribes to the topic track, decodes each CDR frame via `rattle/ros_cdr`, and streams NDJSON/YAML to stdout (respecting `--max-delay` for live skipping).
  - `moq-ros topic hz <url> <topic> [--window <n>]` — subscribes using `moq-lite` metadata-only (`broadcast.meta`) where available (falling back to normal subscription), reporting message rate, frame size, and arrival jitter without wasting payload bandwidth when only measuring cadence.
  - `moq-ros topic pub <url> <topic> <type> <json> [--rate <hz>] [--once] [--lease] [--command-path <path>]` — validates and encodes JSON → CDR via `rattle/ros_cdr` against `ros/catalog` (or local `--msg-path`) and publishes on the caller's authorized command broadcast (with priority `120` datagram/stream setpoints and reliable top-priority `lease` heartbeats when `--lease` is set).
  - `moq-ros graph <url>` — summarizes connected robot broadcasts discovered via `ANNOUNCE`/`SYNCED` under a fleet prefix (e.g. `moq-ros graph https://relay.example.com/fleet`).
- **Agent-first ergonomics:** every command supports `--json` structured output, deterministic exit codes, and `MOQ_URL` / `MOQ_TOKEN` environment defaults.
- **Verification:** end-to-end tests against a local `moq-relay` + `moq-ros up` verifying `topic list`, `topic info`, `topic echo`, `topic hz`, `topic pub` round-trip, and `graph` discovery without any ROS 2 binary on `PATH`.

## Required

- [Proven Rattle bidirectional CDR/XCDR codec (ros_cdr)](/quest/m0/ros-cdr-codec.md) - decodes wire CDR to JSON for `echo` and encodes JSON to CDR for `pub`
- [Pure-Rust RTPS/DDS bridge and zero-config CLI (moq-ros up and join)](/quest/m1/dds-rtps-bridge.md) - provides the `moq-ros` CLI binary and `ros/catalog` + topic tracks

## Related

- [ROS 2 Services and Actions over moq-socket](/quest/m1/services-and-actions.md) - adds `service list|call` and `action list|send_goal` alongside these commands

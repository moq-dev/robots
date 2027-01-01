# [M] Build native Rattle moq-ros binary and port integration test suites

## Goal

Assemble the complete native Rattle `moq-ros` executable (`rattle/moq_ros`) composing all Wave 1 and Wave 2 Rattle crates (`ros_schema`, `ros_cdr`, `ros_bridge`, `ros_catalog`, `ros_rpc`, `ros_config_media`, `ros_foxglove`, `ros_mcp`, `ros_mcap`, `ros_bag_core`, `ros_dds`, `ros_zenoh`, `ros_moq_io`, `ros_archive_io`, `ros_media_io`), port every integration test suite from `rs/moq-ros/tests/*.rs` and `rs/moq-ros/examples/bench_operator.rs` to native Rattle / black-box CLI suites, and prove feature-for-feature and performance parity against the Rust `moq-ros` binary before retiring `rs/`.

Non-goals: deleting `rs/` or cutting over Nix/release pipelines yet (tracked in `/quest/m4/retire-rust-workspace-and-release-cutover.md`), or publishing Rust crates to `crates.io` (tracked in `/quest/m4/snek-mir2rs-crate-publishing.md`).

## Plan

Decided 2027-01-01 with the maintainer (`/quest-plan` Rattle/snek rewrite):

- **Build one complete event-driven native Rattle `moq-ros` executable (`rattle/moq_ros`) with zero Tokio/Rust runtime dependencies and verify full end-to-end parity across CLI, `up`, `join`, `foxglove`, `mcp`, `record`/`replay`/`dump`/`export`, `@moq/ros`, `@moq/ros-cockpit`, and `tests/ros_interop.sh` before deleting `rs/`.** ✅ Guarantees an instant, low-risk, revertible cutover with verified latency/CPU/safety parity against the shipped Rust binary (rejected: deleting `rs/` incrementally before the native binary passes the full end-to-end test matrix).

Implementation guidance:

1. **Event-driven native Rattle `moq-ros` executable (`rattle/moq_ros/`):**
   - Implement `main.rt` and subcommand drivers (`up`, `join`, `topic`, `service`, `action`, `graph`, `dump`, `record`, `replay`, `export`, `foxglove`, `mcp`, `--version`, `--help`) over one non-blocking `epoll` (Linux) / `kqueue` (macOS) reactor plus `std::signal::Signals` (`SIGINT`/`SIGTERM` graceful zero-Twist teleop stop, detached action `CancelGoal` drain within the 5 s shutdown budget, and `record` archive flush/seal).
   - Wire `up` and `join` with event-driven command/lease/demand wakeups (zero 20 ms poll sleep, preserving zero local readers for idle volatile topics, always-on `transient_local` latched retention, `Observation::disconnects` fail-safe E-stop, single-active join RPC proxying, and bidirectional `join --allow-write` / `--allow-teleop`).
   - Wire `foxglove` (loopback-by-default WebSocket listener over `snek#953` driving `rattle/ros_foxglove`) and `mcp` (stdio newline-delimited JSON-RPC + loopback Streamable HTTP/SSE over `snek#953` driving `rattle/ros_mcp`, with slowloris read timeouts and bounded active TCP connections).
   - Support a lean robot build profile (omitting cloud-archive, Foxglove, and MCP drivers while keeping `up --ring`, `join`, and core CLI) alongside the default full single binary, and register `rattle/moq_ros` in `scripts/policy-check.sh`'s explicit executable `#![partial]` allowlist (keeping `#![never_panics]` and fail-closed `Allows.antt`).
2. **Port integration suites and benchmark harness support (`tests/`, `justfile`, `bench/`):**
   - Port all scenarios from `rs/moq-ros/tests/{cli,up,join,foxglove,mcp,record}.rs` and `rs/moq-ros-dds/tests/bridge_scenarios.rs` into native Rattle integration suites (`snek#935`/`#936`) and black-box process/interop harnesses (removing `rs/moq-ros/tests/common/process.rs` dependency).
   - Update `justfile` (`test-js-ros`, `test-js-cockpit`) to honor caller-injected `RIG_BRIDGE`/`RIG_PEER`, `tests/ros_interop.sh`, `tests/ros_rpc_interop.sh`, and `tests/zenoh_interop.py` to honor `MOQ_ROS_BIN` (removing silent `target/debug/moq-ros` fallbacks when injected), and `bench/run.py` to honor `--binary`, skipping `cargo build` when injected and failing loudly if the specified binary is missing so native parity runs never silently execute `target/debug/moq-ros`.
   - Replace `rs/moq-ros/examples/bench_operator.rs` with native `moq-ros join --allow-teleop` (or a tiny native Rattle `bench_operator` binary if still needed by `bench/run.py`).
3. **End-to-end and performance parity verification:**
   - Run `just test-js-ros` and `just test-js-cockpit` with the injected native Rattle `moq-ros` and `ros_peer` binaries (`RIG_BRIDGE`, `RIG_PEER`), verifying the Rust binary is never invoked.
   - Run **all three** live ROS 2 interop suites with `MOQ_ROS_BIN` set to the native Rattle `moq-ros` binary:
     1. `tests/ros_interop.sh` (cross-distro ROS 2 Jazzy ↔ Humble DDS topics, latched topics, teleop)
     2. `tests/ros_rpc_interop.sh` (live ROS 2 Services and Actions interop)
     3. `tests/zenoh_interop.py` (live `rmw_zenohd` + browser interop)
   - Run a serialized (`--jobs 1`, `n >= 3`) same-host comparison via `bench/run.py --binary ...` comparing the Rust and native Rattle `moq-ros` binaries head-to-head across `idle-fleet`, `teleop-bufferbloat`, `fanout`, and `latched-video` to prove no `/cmd_vel` latency, idle CPU, or fan-out regression.

## Required

- [Bridge local-to-remote topic publications and leased /cmd_vel in moq-ros join](/quest/m3/join-bidirectional-publish.md) - defines the bidirectional `join --allow-write` / `--allow-teleop` behavior wired into `rattle/moq_ros`
- [Verify and harden moq-ros across live relay restarts](/quest/m3/relay-restart-resilience.md) - defines the `Observation::disconnects` fail-safe E-stop and relay-restart behavior wired into `rattle/moq_ros`
- [Port Foxglove WebSocket and MCP Streamable HTTP/JSON-RPC protocol cores to native Rattle](/quest/m4/foxglove-and-mcp-protocol-core.md) - provides proven Foxglove and MCP protocol state machines
- [Build native Rattle RTPS/DDS and rmw_zenoh I/O drivers](/quest/m4/native-dds-and-zenoh-drivers.md) - provides native `ros_dds`, `ros_zenoh`, and `ros_peer`
- [Build native Rattle MoQ client, media hardware seam, and cloud archive drivers](/quest/m4/native-moq-media-and-archive-drivers.md) - provides native `ros_moq_io`, `ros_archive_io`, and `ros_media_io`

## Waiting

- kixel-ai/snek: https://github.com/kixel-ai/snek/issues/955 (hosted Linux/macOS networking, event-loop, and signal syscalls), https://github.com/kixel-ai/snek/issues/953 (native HTTP/WS server), and https://github.com/kixel-ai/snek/issues/935 / https://github.com/kixel-ai/snek/issues/936 (native Rattle test runner)

## Hosts

- linux - required for proving, hosted `x86_64`/`aarch64` execution, `tests/ros_interop.sh`, and `test-js-cockpit`
- macos - verifies hosted `aarch64-darwin` CLI, `join`, `foxglove`, `mcp`, and `dump`/`export`

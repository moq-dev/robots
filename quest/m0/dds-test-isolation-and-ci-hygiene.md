# [S] Isolate DDS test domains across Rust and JS and fix CI and policy gaps

## Goal

Eliminate the shared fixed-DDS-domain collisions behind open test flakes (`#82`, `#90`, `#97`) by giving Rust tests a shared UDP-port-reserved domain allocator below domain 100 matching `js/ros/test/rig.ts`, fix `tests/ros_interop.sh`'s default ROS image (`#76`), un-ignore live `tests/foxglove.rs` in CI, and close concrete `quest.toml`, `rs/moq-ros-rattle/build.rs`, `scripts/policy-check.sh`, and `README.md` drift.

Non-goals: rewriting test fixtures to native Rattle (handled in `/quest/m4/native-moq-ros-binary.md`) or investigating RustDDS 0.15.1's reader-side sample-hiding bug (`Atostek/RustDDS#475`) beyond removing shared-domain interference.

## Plan

Decided 2027-01-02 with the maintainer (`/quest-plan` post-audit):

- **Replace every hardcoded Rust test DDS domain across all unit and integration tests with a shared UDP-port-reserved domain allocator in `10..99` (matching `js/ros/test/rig.ts`) and close the audited CI/policy blind spots in one focused `m0` quest.** ✅ Stops concurrent Rust tests (including collisions on domains 96, 102, 110–112, etc.), concurrent `just ci` JS rigs (`10..99`), and Linux ephemeral ports (`32768..60999`, collided by every domain `>= 101`) from stepping on each other, runs live Foxglove E2E in CI alongside MCP, and stops unrelated `m4` crates from rebuilding WASM/Chromium on every PR (rejected: deferring test isolation; expanding ad-hoc hardcoded domain numbers).

Implementation guidance:

1. **Shared UDP-reserved DDS domain allocator for Rust tests (closes `#82`):**
   - Implement a small test helper (`claim_dds_domain() -> ClaimedDomain` holding an exclusive `127.0.0.1` UDP socket bound to `7400 + 250 * domain + 10 + 2 * 119` for `domain in 10..100`, randomized start offset, exactly mirroring `js/ros/test/rig.ts:25-41`) so Rust unit tests, Rust integration tests, and JS rigs all share **one** mutual-exclusion pool strictly below Linux's ephemeral port range (`32768..60999`).
   - Replace **every** hardcoded DDS domain across all Rust unit and integration tests—both named `domain_id: <N>` fields and positional helper arguments such as `participant(N)`, `motion(N)`, `up(&relay, N)`, `Rig::new(N)`, and `Rig::listen(N, ..)` across `rs/moq-ros/tests/{up,join,foxglove,mcp,record}.rs` and `rs/moq-ros/src/{graph_test,media_writer_test,motion_test,rpc/test,rpc/proxy_test,rpc/dispatch/test}.rs`—with `claim_dds_domain()`.
2. **Fix `tests/ros_interop.sh` defaults (closes `#76`):**
   - Switch default Jazzy and Humble container images in `tests/ros_interop.sh` from `ros-core` (which lacks `tf2_msgs`) to `ros-base`, and check that the background publisher process stayed alive before waiting on samples so missing packages fail immediately with clear stderr instead of hanging.
3. **Un-ignore live Foxglove E2E and tighten `quest.toml`, `build.rs`, `policy-check.sh`, and `README.md`:**
   - Remove `#[ignore = "requires moq-relay 0.22.6 on PATH or MOQ_RELAY_BIN"]` from `rs/moq-ros/tests/foxglove.rs:260` (matching `rs/moq-ros/tests/mcp.rs`, since `flake.nix` already puts `moq-relay 0.22.6` on `PATH` in `devShells.default`).
   - In `quest.toml`:
     - Add `"tests/**/*.json"` to `[tests.format].paths` so edited JSON fixtures cannot bypass `biome check`.
     - Add `"snek.toml"` to `[tests.policy].paths` so PRs editing only root `snek.toml` run the new `[external.*]` pin check in `scripts/policy-check.sh`.
     - Narrow `[setup.sdk].inputs` (and JS crate inputs where appropriate) from `"rattle/**"` to `"rattle/ros_schema/**"`, `"rattle/ros_cdr/**"`, `"rattle/ros_bridge/**"` (the three crates compiled by `js/ros/scripts/core.ts:13`) so Wave 1 `m4` crates (`zenoh_wire`, `rtps`, `ros_mcap`, etc.) don't trigger unnecessary WASM + Chromium E2E runs.
   - Remove the stray `emit_watch_path(Path::new("../../tests/fixtures/ros_rpc"));` line in `rs/moq-ros-rattle/build.rs:17` that forces full `snek fetch` + `snek rs emit` rebuilds on fixture edits.
   - Extend `scripts/policy-check.sh` to verify that every `[external.*]` entry in `snek.toml` uses a full 40-hex-character `rev` pin (no floating branches/tags) and that every `rattle/*` library crate has a corresponding `[tests.<crate>]` gate in `quest.toml`.
   - Update `README.md:56` to include `zenoh_wire` and `ros_zenoh_core` alongside the other `rattle/` crates.
4. **Verification:**
   - Run `nix develop --command just ci --all` (confirming `tests/foxglove.rs` runs unignored and passes concurrently alongside `js_ros` and `js_cockpit`), `scripts/policy-check.sh`, and verify zero hardcoded DDS domain numbers remain in `rs/moq-ros/` tests (covering `domain_id:`, `participant(`, `motion(`, `up(`, `Rig::new(`, `Rig::listen(`, and `ROS_DOMAIN_ID`).

## Closes

- [#82](https://github.com/moq-dev/robots/issues/82)
- [#76](https://github.com/moq-dev/robots/issues/76)

## Related

- [#90](https://github.com/moq-dev/robots/issues/90) - removes shared-domain and ephemeral-port interference on domain 104
- [#97](https://github.com/moq-dev/robots/issues/97) - removes ephemeral-port interference on domain 109

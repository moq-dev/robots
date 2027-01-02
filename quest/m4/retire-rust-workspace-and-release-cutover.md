# [M] Cut over Nix/OCI/GitHub Releases to native Rattle and delete the rs/ Rust workspace

## Goal

Switch `flake.nix`, `nix/`, `release/`, `.github/workflows/release.yml`, `justfile`, `bench/`, `tests/`, and `quest.toml` to build and ship the native Rattle `moq-ros` binary across Linux `x86_64`/`aarch64` (portable glibc 2.31+ floor with headless-safe runtime `dlopen` for GPU encoders) and macOS `aarch64-darwin`, then delete the hand-written Rust Cargo workspace (`rs/moq-ros`, `rs/moq-ros-dds`, `rs/moq-ros-zenoh`, `rs/moq-ros-rattle`, root `Cargo.toml`, `Cargo.lock`, and `rust-toolchain.toml`)—retaining only `tests/*.rs` parity harnesses and a minimal Nix-provided `rustc`/`cargo` for `just test-crate` and `snek rs verify-package`—while updating remaining open quests and docs (`README.md`, `CONTRIBUTING.md`, `VISION.md`, `AGENTS.md`, `rattle/AGENTS.md`) with maintainer agreement.

Non-goals: dropping `@moq/ros` / `@moq/ros-cockpit` npm publishing, dropping `snek`/`mir2rs` crates.io publishing (kept active via `/quest/m4/snek-mir2rs-crate-publishing.md`), deleting `tests/*.rs` Rust↔WASM parity suites for published `mir2rs` crates, or weakening the glibc 2.31 / JetPack 5 / headless-safe binary compatibility contract.

## Plan

Decided 2027-01-01 with the maintainer (`/quest-plan` Rattle/snek rewrite):

- **Cut over all Nix, OCI, tarball, installer, and CI release artifacts to the native Rattle `moq-ros` executable and delete the `rs/` Cargo workspace (`rs/`, `Cargo.toml`, `Cargo.lock`, `rust-toolchain.toml`) in one clean, revertible final step, keeping a minimal Nix `rustc`/`cargo` solely for `just test-crate` (`tests/*.rs` parity) and `snek rs verify-package`.** ✅ Retires the hand-written Rust workspace (`cargo-zigbuild`, 70 `.rs` files in `rs/`) only after full end-to-end parity and `snek`/`mir2rs` crates.io publishing are verified, without breaking Rust↔WASM parity verification for published crates (rejected: keeping a shadow Rust workspace after cutover; removing `rustc` and dropping `tests/*.rs` / `snek rs verify-package`; cutting over before portable glibc 2.31 + `dlopen` Linux release builds work).
- **Close `#119` here once `rs/` and `rustdds 0.15.1` are deleted from the shipped binary (Decided 2027-01-02, afk, `/quest-afk`).** ✅ Keeps `#119` open until `rustdds 0.15.1`'s `EDEADLK` discovery-thread teardown race is actually gone from `moq-ros` and live tests, rather than closing it prematurely when `rattle/ros_dds` first lands alongside `rs/`.

Implementation guidance:

1. **Switch Nix and release packaging to native Rattle (`flake.nix`, `nix/`, `release/`, `.github/workflows/release.yml`):**
   - Replace `rustPlatform.buildRustPackage` + `cargo-zigbuild` in `nix/binary.nix` with `snek`'s Nix builder (`snek#956` `buildRattlePackage`) invoking hosted `mir2llvm` builds with the minimum `glibc 2.31` symbol floor (`snek#976`) + runtime `dlopen` (`snek#959`) on Linux `x86_64`/`aarch64` and macOS 14+ `aarch64-darwin` signing on Darwin.
   - Update `nix/moq-ros.nix`, `nix/image.nix`, `nix/tarball.nix`, `release/binary.sh`, `release/bridge.sh`, and `release/version.sh` (reading the shared `X.Y.Z` release version from root `snek.toml` instead of `Cargo.toml` while keeping exact parity with `js/ros/package.json` and `js/cockpit/package.json`).
   - Add an automated ELF symbol-floor check in `release/binary.sh` / `nix/binary.nix` verifying that Linux release binaries require no `GLIBC_*` version newer than `2.31` and start cleanly (`moq-ros --version`) in a minimal container with zero GPU libraries installed.
2. **Delete the Rust workspace and update every workspace-dependent script, gate, and quest (`rs/`, `Cargo.toml`, `Cargo.lock`, `rust-toolchain.toml`, `quest.toml`, `justfile`, `bench/run.py`, `tests/{ros_interop.sh,ros_rpc_interop.sh,zenoh_interop.py}`, `scripts/policy-check.sh`, `quest/`):**
   - Delete `rs/` (`rs/moq-ros`, `rs/moq-ros-dds`, `rs/moq-ros-zenoh`, `rs/moq-ros-rattle`), root `Cargo.toml`, `Cargo.lock`, and `rust-toolchain.toml`.
   - Update `bench/run.py`, `tests/ros_interop.sh`, `tests/ros_rpc_interop.sh`, `tests/zenoh_interop.py` (removing `target/debug/moq-ros` fallbacks in favor of the native binary / `MOQ_ROS_BIN`), `justfile` (`test-js-ros`, `test-js-cockpit`, `test-video-hw`), and `flake.nix` so they default to building/running the native Rattle `moq-ros` and `ros_peer` executables with zero Cargo workspace invocation.
   - Remove the workspace `[tests.rust]` (`cargo clippy`/`cargo test --workspace`) gate from `quest.toml`, while **explicitly keeping** a minimal Nix-provided `rustc`/`cargo` (plus `rustfmt` for `tests/*.rs`) for:
     - All `just test-crate <crate>` Rust↔WASM parity suites (`tests/ros_*.rs`, `tests/rtps.rs`, `tests/zenoh_wire.rs`, etc.),
     - `snek rs verify-package` for the 7 published `mir2rs` crates,
     - Alongside `snek prove --check`, `snek upload --check`, `snek fmt --check`, native Rattle integration suites, `js_ros`, `js_cockpit`, and `nix_package`.
   - Update `scripts/policy-check.sh` to forbid re-introducing `rs/` or a root `Cargo.toml` workspace (and remove its stale `rs/moq-ros-rattle build.rs` message).
   - Audit every remaining open quest in `quest/` (such as parked `/quest/m3/kixel-native-transport.md` and `/quest/m3/multipath-bonding.md` if still open) and rewrite any `rs/` paths or Cargo instructions to target `rattle/moq_ros` / `rattle/ros_moq_io` (or delete superseded quests) in this PR so no surviving quest references deleted `rs/` files.
3. **Update docs and repo rules (with maintainer agreement on this PR):**
   - Update `README.md`, `CONTRIBUTING.md` (release version lives in `snek.toml` + `js/*/package.json`, no `Cargo.toml`), `VISION.md`, `AGENTS.md`, and `rattle/AGENTS.md` (removing the deleted `rs/moq-ros-rattle/build.rs` watch instruction) to reflect the native Rattle architecture (`rattle/` + `snek` native binary + `snek`/`mir2rs` published crates + `js/` browser WASM).
4. **Verification:**
   - Run `nix develop --command just ci --all` across Linux `x86_64`, Linux `aarch64`, and macOS `aarch64-darwin` (verifying `just test-crate` parity suites, `snek rs verify-package`, native integration tests, `js_ros`, `js_cockpit`, and `nix_package`).
   - Run `nix develop --command just release-dry-run` on Linux and macOS and verify: (a) `moq-ros --version` and ELF glibc `<= 2.31`, (b) OCI image `ghcr.io/moq-dev/robots` starts without GPU libs and bridges a containerized ROS 2 graph, (c) `js/ros` + `js/cockpit` tarballs and tests pass, and (d) `snek rs verify-package` passes for all 7 published crates.

## Required

- [Build native Rattle moq-ros binary and port integration test suites](/quest/m4/native-moq-ros-binary.md) - delivers the verified native Rattle `moq-ros` executable and native test suites
- [Publish per-domain Rust crates via snek rs materialize and snek release](/quest/m4/snek-mir2rs-crate-publishing.md) - preserves crates.io publishing after `rs/moq-ros-rattle` is deleted

## Waiting

- kixel-ai/snek: https://github.com/kixel-ai/snek/issues/976 (minimum glibc 2.31 floor for portable dynamic Linux `mir2llvm` executables alongside https://github.com/kixel-ai/snek/issues/959 `dlopen`) and https://github.com/kixel-ai/snek/issues/956 (Nix `buildRattlePackage` helpers)
- Maintainer: confirm updating `VISION.md`, `AGENTS.md`, and `rattle/AGENTS.md` to retire the Rust workspace wording when landing this final cutover PR

## Hosts

- linux - required for Linux `x86_64`/`aarch64` glibc-floor binary, OCI image, and full `just ci --all` verification
- macos - verifies macOS `aarch64-darwin` native Rattle release tarball and signing

## Closes

- [#119](https://github.com/moq-dev/robots/issues/119)

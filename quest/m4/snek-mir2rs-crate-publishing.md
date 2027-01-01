# [M] Publish per-domain Rust crates via snek rs materialize and snek release

## Goal

Add first-class `snek rs materialize` + `snek release` publishing for all seven reusable per-domain Rust library crates—`moq-ros-schema`, `moq-ros-cdr`, `moq-ros-bridge`, `moq-ros-catalog`, `moq-ros-rtps`, `moq-ros-zenoh`, and `moq-ros-mcap`—so external Rust users can depend on `moq-dev/robots` crates from `crates.io` with zero `snek` build dependency, while leaving `rs/moq-ros-rattle` intact until `/quest/m4/retire-rust-workspace-and-release-cutover.md` retires the Rust workspace.

Non-goals: deleting `rs/moq-ros-rattle` or the `rs/` workspace here (still required by `rs/moq-ros` and `rs/moq-ros-dds` until `/quest/m4/retire-rust-workspace-and-release-cutover.md`), publishing `moq-ros` itself as a Rust binary crate on `crates.io` (the binary ships as a native Rattle executable via GitHub Releases, Nix, and OCI), or publishing Foxglove/MCP binary-internal protocol crates unless pulled by an external Rust consumer.

## Plan

Decided 2027-01-01 with the maintainer (`/quest-plan` Rattle/snek rewrite):

- **Publish 7 per-domain materialized Rust crates (`moq-ros-schema`, `moq-ros-cdr`, `moq-ros-bridge`, `moq-ros-catalog`, `moq-ros-rtps`, `moq-ros-zenoh`, `moq-ros-mcap`) directly from `rattle/` via `snek rs materialize` + `snek release`, keeping `rs/moq-ros-rattle` alive strictly until `retire-rust-workspace-and-release-cutover.md` deletes `rs/`.** ✅ Lets Rust consumers pull only the domain crate they need with shared cross-crate types (`snek#960`), idiomatic `Display`/`Error` impls (`snek#948`/`#934`), and zero `build.rs` `snek` shell-outs without breaking the in-transition Rust workspace (rejected: keeping a monolithic `moq-ros-rattle` umbrella crate on `crates.io`; deleting `rs/moq-ros-rattle` before the native binary replaces `rs/moq-ros`; publishing binary-internal Foxglove/MCP crates).

Implementation guidance:

1. **Configure `[rs]` and `[release]` manifests in `snek.toml` and per-crate `rattle/*/snek.toml`:**
   - Declare clean, minimal public `[rs]` export surfaces (with `Display`/`Error` and doc-comment emission via `snek#948`/`#934`) for the seven publishable Rattle library crates:
     - `rattle/ros_schema` -> `moq-ros-schema`
     - `rattle/ros_cdr` -> `moq-ros-cdr` (linking `moq-ros-schema` via `snek#960` cross-crate `mir2rs` deps, exposing `CompiledSchema` ergonomics directly from Rattle without a hand-written Rust wrapper)
     - `rattle/ros_bridge` -> `moq-ros-bridge`
     - `rattle/ros_catalog` -> `moq-ros-catalog` (linking `moq-ros-schema`, `moq-ros-cdr`, `moq-ros-bridge`)
     - `rattle/rtps` -> `moq-ros-rtps` (linking `moq-ros-catalog`)
     - `rattle/ros_zenoh_core` (plus `zenoh_wire` via `library.toml` or direct dependency) -> `moq-ros-zenoh`
     - `rattle/ros_mcap` -> `moq-ros-mcap`
   - Configure `[release]` in root `snek.toml` (`snek#945` pure-Rattle `snek release` without a checked-in Cargo workspace) with semver ceilings, dependency ordering, and `.github/workflows/release.yml` OIDC / crates.io publish automation.
2. **Automate `snek rs verify-package` gate:**
   - Add a `quest.toml` gate running `snek rs materialize` + `snek rs verify-package` for all seven crates in a clean environment without `snek` on `PATH`, proving every packaged `.crate` tarball builds cleanly on stable Rust, stays well under crates.io's 10 MiB limit, and passes its Rust parity test suite.
3. **Verify zero `src/generated` commits and clean policy checks:**
   - Confirm `scripts/policy-check.sh` and `.gitignore` continue forbidding checked-in `src/generated/**` artifacts while allowing `snek release` to materialize transiently during packaging and publishing.
   - Run `nix develop --command just ci --all` and `snek release plan --no-check`.

## Required

- [Port ros/catalog, command/lease envelopes, DDS naming, and workspace schema resolution to native Rattle](/quest/m4/ros-catalog-and-command-core.md) - provides `rattle/ros_catalog`
- [Build proven sans-IO RTPS 2.3/DDS protocol core in Rattle (rattle/rtps)](/quest/m4/rtps-wire-core.md) - provides `rattle/rtps`
- [Build proven sans-IO Zenoh 1.x client and rmw_zenoh protocol core in Rattle](/quest/m4/zenoh-wire-core.md) - provides `rattle/zenoh_wire` and `rattle/ros_zenoh_core`
- [Port MCAP codec, chunked merge-sort, ring budget, and playback state machines to native Rattle](/quest/m4/mcap-and-bag-core.md) - provides `rattle/ros_mcap`

## Waiting

- kixel-ai/snek: https://github.com/kixel-ai/snek/issues/945 (`snek release` publishing pure-Rattle `snek.toml`-only crates without a checked-in Cargo workspace), https://github.com/kixel-ai/snek/issues/960 (`mir2rs` cross-crate dependency linking across published crates), and https://github.com/kixel-ai/snek/issues/948 / https://github.com/kixel-ai/snek/issues/934 (`Display`/`Error`/doc-comment emission; plus https://github.com/kixel-ai/snek/issues/972 if `moq-ros-zenoh` bundles `zenoh_wire` + `ros_zenoh_core` via `library.toml`)

## Hosts

- linux - required for `snek prove`, `snek rs materialize`, and `snek rs verify-package`

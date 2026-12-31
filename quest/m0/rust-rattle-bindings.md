# [S] Shared build-time Rust bindings for Rattle crates (moq-ros-rattle)

## Goal

Add a shared `rs/moq-ros-rattle` Cargo workspace crate that generates and compiles `mir2rs` bindings from fetched Rattle MIR at build time (`build.rs` + `snek fetch` / `snek rs emit` into `OUT_DIR`), prevent generated `src/generated/` trees from being committed to git, and fix `.githooks/pre-push` so `quest start` claim pushes from another branch succeed cleanly.

Non-goals: modifying Rattle crate logic (owned by `/quest/m0/ros-schema-hardening.md`, `/quest/m0/ros-bridge-api-cleanup.md`, and `/quest/m0/ros-cdr-codec.md`) or wiring RTPS/DDS transport (owned by `/quest/m1/dds-rtps-bridge.md`).

## Plan

Decided 2026-12-30 with the maintainer (`/quest-plan` after 24h audit):

- **Generate `mir2rs` bindings at build/dev time via one shared Rust crate (`rs/moq-ros-rattle`), never committing generated `mir.rs` files to git.** ✅ Enforces `CONTRIBUTING.md`'s rule against committing build output, eliminates ~79k-line generated diffs in PRs, and gives `moq-ros-dds`, `moq-ros`, and future `ros_cdr` consumers one canonical Rust entry point (rejected: committing `src/generated/` inside one shared crate or per-crate directories as in open PR #8).

Implementation guidance:

- **Shared `rs/moq-ros-rattle` workspace crate:**
  - Add `rs/moq-ros-rattle` to the Cargo workspace exporting `pub mod ros_schema;` and `pub mod ros_bridge;` (structured so `ros_cdr` plugs in cleanly once `/quest/m0/ros-cdr-codec.md` lands).
  - Implement `rs/moq-ros-rattle/build.rs` to invoke `snek fetch <crate>` and `snek rs emit <crate> --out <OUT_DIR>/<crate>` (reusing `~/.cache/snek/rs` whenever MIR hashes are unchanged), emitting `cargo:rerun-if-changed` directives for `snek.toml`, `rattle/<crate>/snek.toml`, and `rattle/<crate>/mir/`.
  - Honor `snek`'s `materialize` publish convention: if `src/generated/<crate>/lib.rs` exists (for a temporary `snek rs materialize` + `cargo publish` workflow), compile it without invoking `snek`; otherwise generate into `OUT_DIR`.
  - Scope clippy/rustc lint allows strictly to the generated `include!` modules so the workspace's `unsafe_code = "forbid"` and `-D warnings` remain enforced on all handwritten Rust code (keep `unsafe_code = "allow"` localized only to `rs/moq-ros-rattle` if generated `mir2rs` code requires it).
- **Gitignore, migration, & CI cache wiring:**
  - Add `**/src/generated/` to `.gitignore` so generated `mir2rs` output cannot be committed accidentally.
  - If any workspace crate (such as `rs/moq-ros-dds` if an in-flight branch lands first) already contains a committed `src/generated/` tree when this quest runs, migrate its imports to `moq-ros-rattle` and delete the committed `src/generated/` directory so zero generated `mir.rs` files remain tracked in git.
  - Update `[tests.rust].paths` in `quest.toml` to include `snek.toml`, `rattle/*/snek.toml`, and `rattle/*/mir/**` so workspace clippy and tests automatically re-run whenever proven MIR changes.
- **Fix `.githooks/pre-push` (closing issue #6):**
  - Allow pure quest-claim pushes (docs/quest-only diffs against `origin/main`) to pass `quest check` even when the pushed commit SHA differs from `HEAD`, or remove `.githooks/pre-push` if the shared merge queue is already live.
- **Verification:**
  - Add unit tests in `rs/moq-ros-rattle` exercising both `ros_schema` and `ros_bridge` re-exports.
  - Run `nix develop --command just ci` and verify both `cargo clippy --locked --workspace --all-targets -- -D warnings` and `cargo test --locked --workspace` pass cleanly on Linux and macOS (fetching published MIR via `snek fetch`) with zero tracked `mir.rs` files in git.

## Closes

- [#6](https://github.com/moq-dev/robots/issues/6) - fixes or retires `.githooks/pre-push` so `quest start` claim pushes succeed

## Related

- [Harden ros_schema, prune fixtures, and prove cycle-freedom](/quest/m0/ros-schema-hardening.md) - refines `ros_schema`'s exported Rust API
- [Clean up ros_bridge path, lease, and policy APIs](/quest/m0/ros-bridge-api-cleanup.md) - refines `ros_bridge`'s exported Rust API
- [Proven Rattle bidirectional CDR/XCDR codec (ros_cdr)](/quest/m0/ros-cdr-codec.md) - plugs into `rs/moq-ros-rattle` once landed
- [Pure-Rust RTPS/DDS bridge and zero-config CLI (moq-ros up and join)](/quest/m1/dds-rtps-bridge.md) - primary Rust consumer replacing committed `src/generated/` bindings

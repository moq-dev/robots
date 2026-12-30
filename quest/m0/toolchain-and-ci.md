# [S] Bootstrap snek/Rattle toolchain, Nix dev shell, workspaces, and CI

## Goal

Give `moq-dev/robots` a working `flake.nix`, root `snek.toml`, Rust 2024 workspace (`Cargo.toml`), Bun workspace (`package.json`), `justfile`, `quest.toml`, temporary `.githooks/pre-push`, and `.github/workflows/queue.yml` so `nix develop --command just ci` proves a minimal `.rt` smoke crate on Linux, emits and tests both Rust (`mir2rs`) and WASM (`snek js`) outputs, and runs all format/lint checks cleanly across `linux/x86_64`, `linux/aarch64`, and `macos/aarch64`.

Non-goals: implementing ROS schema/CDR/bridge logic (owned by sibling `m0` quests), adding release packaging (owned by `/quest/m2/release-packaging.md`), or editing organization-wide GitHub rulesets (`dotfiles`'s `quest-land.toml` / `repo-settings` registers the merge queue separately once `queue.yml` lands).

## Plan

- **Nix flake (`flake.nix`):**
  - Pin `kixel-ai/quest` (`nixpkgs.follows = "quest/nixpkgs"`) and `kixel-ai/snek` (`inputs.quest.follows = "quest"`), matching `moq-dev/metrics`'s flake layout so `mbx` shares build artifacts across repos.
  - Provide `devShells.default` (Rattle `snek` + LLVM + `binaryen` + Rust + Bun + Node 24 + `just` + `cargo-nextest` + `pkg-config`), `devShells.check` (fast format/lint/quest shell without the Rattle toolchain), and `devShells.lint`.
- **Rattle smoke crate (`snek.toml` + `rattle/ros_smoke/`):**
  - Root `snek.toml` with `repository = "moq-dev/robots"` and `mir-url = "https://mir.moq.dev"`.
  - Minimal `rattle/ros_smoke/` crate with `#![never_panics]`, `#![total]`, fail-closed `specs/Allows.antt`, `<!-- proven -->` README table, a tiny round-trip function, and Rust + Node/WASM parity tests under `tests/`.
- **Rust & JS workspaces:**
  - Root `Cargo.toml` (edition 2024, resolver 3, workspace lints, `deny.toml`, `rust-toolchain.toml`) with a minimal `rs/moq-ros` binary stub (`--help`, `--version`).
  - Root `package.json`, `bun.lock`, `biome.jsonc`, and `tsconfig.json` wiring `js/*` workspace packages.
- **Checks, pre-push hook, and merge-queue workflow:**
  - `justfile` + `quest.toml` defining `just check`, `just prove`, `just test`, `just test-crate`, and `just ci` (format checks for `rustfmt`, `nixfmt`, `taplo`, `shfmt`, `biome`; `actionlint`/`zizmor`; `quest check`; `snek prove --check`; `snek upload --check`; crate parity tests; Cargo clippy/test; Bun check/test).
  - Temporary `.githooks/pre-push` running `just ci` (or `quest check` for docs/quest-only pushes) until `moq-dev/robots` is added to the shared merge queue.
  - `.github/workflows/queue.yml` + `queue-build.yml` + `nix-cache.yml` matching `moq-dev/metrics`'s self-hosted Linux runner policy (no CI on PR branches; merge queue runs `just ci --fail-fast`).
- **Verification:** `nix develop --command just ci --all` passes on x86-64/ARM64 Linux, and `nix develop --command just check` + `just test` pass on Apple Silicon macOS against published MIR.

## Related

- [Proven Rattle ROS schema parser and RIHS01 hasher (ros_schema)](/quest/m0/ros-schema-and-rihs01.md) - first real Rattle crate built on this toolchain
- [Proven sans-IO ROS-over-MoQ bridge core (ros_bridge)](/quest/m0/ros-bridge-core.md) - second parallel Rattle crate built on this toolchain

## Hosts

- linux - initial Rattle MIR proof generation and `snek upload` require x86-64 or ARM64 Linux

# [S] Upgrade snek pin to snek-v0.3.0

## Goal

Upgrade `flake.nix` and `flake.lock` to the published `snek-v0.3.0` release (`d365086ff6a24bdb2ec04ad92686643d0d7663aa`), regenerate and publish `rpkg` v3 MIR (`rattle/*/mir/`) for `ros_smoke`, `ros_bridge`, `ros_schema`, and `ros_cdr`, and verify all proof, Rust, and WASM gates pass while preserving the vendored `rattle/sha256/` crate.

Non-goals: switching vendored `rattle/sha256/` to `[external.sha256]` (split into `/quest/m0/external-sha256-crate.md` pending `kixel-ai/snek#877`), or enabling `macos/aarch64` in `[tests.prove]` / changing `CONTRIBUTING.md`'s macOS fetch-only note before Apple Silicon proving is separately verified on a macOS host.

## Plan

Decided 2026-12-31 with the maintainer (`/quest-import`):

- **Pin `flake.nix` input `snek.url` to `"github:kixel-ai/snek/snek-v0.3.0"` (locking `flake.lock` to `d365086ff6a24bdb2ec04ad92686643d0d7663aa`) while keeping `[tests.prove]` Linux-only and keeping vendored `rattle/sha256/` untouched.** ✅ Unblocks `snek-v0.3.0` adoption immediately with deterministic tag pinning without risking unverified macOS CI proving or blocking on upstream `kixel-ai/snek#877` (rejected: single quest blocked on `kixel-ai/snek#877`; enabling `macos/aarch64` in `[tests.prove]` immediately; keeping branch-tracking `github:kixel-ai/snek` in `flake.nix`).

Implementation guidance:

1. **Pin `snek` to `snek-v0.3.0` in `flake.nix` and `flake.lock`:**
   - Update `flake.nix:12-15` (`url = "github:kixel-ai/snek";` -> `url = "github:kixel-ai/snek/snek-v0.3.0";`).
   - Run `nix flake lock --update-input snek` and verify `flake.lock` (`nodes.snek.locked.rev`, currently `36ab6e76df19ed67652219c5fa1d58d37a0e6118` at `flake.lock:90-117`) resolves to exact commit `d365086ff6a24bdb2ec04ad92686643d0d7663aa`.
   - Confirm existing repository prerequisites remain intact: `snek.toml:1-4` already sets `mir-url = "https://mir.moq.dev"` and omits `[rattle]`, `.gitattributes:1-2` already sets `rattle/** -text`, and `rs/moq-ros-rattle/build.rs` already emits generated bindings to `OUT_DIR`.
   - Keep `quest.toml:163-167` (`[tests.prove]` `platforms = ["linux/x86_64", "linux/aarch64"]`), `CONTRIBUTING.md:17-19` (macOS fetch-only note), and vendored `rattle/sha256/` unchanged.
2. **Regenerate and publish `rpkg` v3 MIR for all four committed Rattle crates:**
   - Run `nix develop --command snek toolchain` to verify the `snek-v0.3.0` toolchain resolves cleanly.
   - Run `nix develop --command snek prove --write` on Linux to regenerate `rpkg` v3 MIR for `rattle/ros_smoke/mir/`, `rattle/ros_bridge/mir/`, `rattle/ros_schema/mir/`, and `rattle/ros_cdr/mir/` (`snek-v0.3.0` introduces `rpkg` v3 preserving `#[non_exhaustive]`, updates the bundled stdlib with always-available `rattle/arena`, fixes `mir2rs` codegen/borrowing, and adds crash-safe `snek prove` + `SNEK_SEED_CACHE`).
   - Commit all four updated `rattle/*/mir/` directories and publish the updated packages with `nix develop --command just upload`.
3. **Check Rust and WASM consumers against `snek-v0.3.0` codegen:**
   - Check whether `snek-v0.3.0` `mir2rs` `#[non_exhaustive]` or codegen changes affect any Rust match arms or generated bindings in `rs/moq-ros-rattle/`, `rs/moq-ros/`, `rs/moq-ros-dds/`, or `tests/`, and update any affected call sites cleanly if needed.
4. **Verification:**
   - Verify exact `flake.lock` rev `d365086ff6a24bdb2ec04ad92686643d0d7663aa` and `nix develop --command snek toolchain`.
   - Run `nix develop --command snek prove --write`, `nix develop --command just upload`, and `nix develop --command just ci --all` (covering `snek upload --check`, `just prove`, Rust clippy/tests, and WASM `bun test` / Node parity tests).

## Hosts

- linux - required for `snek prove --write` and `just upload`

## Related

- [#32](https://github.com/moq-dev/robots/issues/32) - tracks the `snek-v0.3.0` upgrade and subsequent `[external.sha256]` migration
- [Replace vendored rattle/sha256 with external.sha256](/quest/m0/external-sha256-crate.md) - follow-up migration once `kixel-ai/snek#877` lands
- [Separate exhausted memory from invalid schemas in ros_schema and ros_cdr](/quest/m0/ros-schema-typed-errors.md) - also updates `rattle/ros_schema/mir/` and `rattle/ros_cdr/mir/`; whichever lands second merges `main` and regenerates MIR once

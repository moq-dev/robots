# [S] Replace vendored rattle/sha256 with external.sha256

## Goal

Replace the vendored `rattle/sha256/` fork with a commit-pinned `[external.sha256]` dependency on `kixel-ai/snek` in `snek.toml`, remove local `rattle/sha256` watch and test paths from `rs/moq-ros-rattle/build.rs` and `quest.toml`, and regenerate and publish `ros_schema` and `ros_cdr` MIR with full Rust and WASM parity.

Non-goals: changing RIHS01 hashing semantics, altering `ros_schema`'s exported ABI, or upgrading the `snek` toolchain past `snek-v0.3.0` unless the pinned `kixel-ai/snek` commit containing `#877` requires a newer `snek` release to prove (in which case choose a commit that proves under `snek-v0.3.0`, or bump the toolchain pin together with it).

## Plan

Decided 2026-12-31 with the maintainer (`/quest-import`):

- **Split the `[external.sha256]` migration out of `/quest/m0/snek-v0-3-0-upgrade.md` into this upstream-gated quest owning `Closes #32`.** ✅ Lets `snek-v0.3.0` adoption land immediately while waiting on upstream `kixel-ai/snek#877` to land a zero-alloc borrowed SHA-256 entry point and `no_more` `Allows.antt` so `ros_schema` preserves its zero-allocation hashing contract (rejected: single quest blocked on `kixel-ai/snek#877`; switching to an allocating upstream `sha256` API).

Implementation guidance:

1. **Verify upstream clearance and configure `[external.sha256]` in `snek.toml`:**
   - Check `gh issue view 877 -R kixel-ai/snek` and inspect `rattle/sha256/src/lib.rt` and `rattle/sha256/specs/Allows.antt` at the chosen 40-character commit SHA to verify zero-alloc `sha256_borrowed(&[u8]) -> [u8; 32]` (or equivalent borrowed API) and fail-closed `("", no_more)` allowance.
   - Add `[external.sha256]` to root `snek.toml` with `git = "https://github.com/kixel-ai/snek"`, exact 40-char `rev = "<commit-sha>"`, and `path = "rattle/sha256"`. Under `snek-v0.3.0`, `snek` verifies `rev-parse HEAD == from.rev` and every Git blob SHA-1, and records `COMMIT:PATH` in `mir/sources.sha256`.
   - Keep `rattle/ros_schema/snek.toml:1` (`deps = ["sha256"]`) and update the sole call site `rattle/ros_schema/src/rihs01.rt:16-19` (`sha256::sha256_borrowed(text.as_bytes())`) only if the upstream borrowed API name or signature differs.
2. **Delete vendored `rattle/sha256/` and clean up build and test-path watches:**
   - Delete `rattle/sha256/` completely (currently holding `src/lib.rt:30-57` `sha256_borrowed`, `specs/Allows.antt:1-9`, `specs/Lib.antt`, `proofs/`, and `README.md`).
   - In `rs/moq-ros-rattle/build.rs:17-19`, remove `emit_watch_path(Path::new("../../rattle/sha256"))` and its comment; otherwise Cargo reruns `build.rs` on every build because the watched directory no longer exists (`../../snek.toml` is already watched at `build.rs:12`).
   - In `quest.toml:215`, remove `"rattle/sha256/**"` from `[tests.ros_schema].paths` (`snek.toml` is already listed in `published`, `prove`, `rust`, `ros_schema`, and `ros_cdr`).
   - Leave `[tests.policy]` (`quest.toml:109-151`) unchanged — it only scans local `rattle/*` subdirectories, so deleting `rattle/sha256/` needs no policy-script edits.
3. **Regenerate MIR, publish, and verify:**
   - Run `nix develop --command snek prove --write --affected ros_schema ros_cdr` on Linux, confirm both `rattle/ros_schema/mir/sources.sha256` and `rattle/ros_cdr/mir/sources.sha256` record the pinned `COMMIT:PATH` entries, and commit both updated `mir/` directories.
   - Publish the updated packages with `nix develop --command just upload`.
   - Run `nix develop --command just ci --all` (covering `snek upload --check`, `just prove`, `ros_schema` + `ros_cdr` Rust/WASM parity, and workspace `cargo clippy`/`cargo test`).
   - Verify two consecutive `cargo check --workspace` runs do not rerun `rs/moq-ros-rattle/build.rs` (e.g., `cargo check --workspace -vv` reports `Fresh moq-ros-rattle` on the second run).

## Waiting

- kixel-ai/snek: https://github.com/kixel-ai/snek/issues/877 lands zero-alloc `sha256_borrowed(&[u8]) -> [u8; 32]` (or equivalent borrowed API) and `specs/Allows.antt` `no_more` in upstream `rattle/sha256`, verifiable by checking `gh issue view 877 -R kixel-ai/snek` and inspecting `rattle/sha256/src/lib.rt` + `rattle/sha256/specs/Allows.antt` at the pinned 40-char commit SHA.

## Required

- [Upgrade snek pin to snek-v0.3.0](/quest/m0/snek-v0-3-0-upgrade.md) - upgrades toolchain to `snek-v0.3.0` with `[external.*]` blob-verified commit pinning and `rpkg` v3

## Hosts

- linux - required for `snek prove --write --affected ros_schema ros_cdr` and `just upload`

## Closes

- [#32](https://github.com/moq-dev/robots/issues/32)

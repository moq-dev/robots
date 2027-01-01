# [XS] Gate Nix package builds in the merge queue

## Goal

Add a targeted `quest.toml` merge-queue gate that runs `nix build --no-link .#moq-ros` (plus `.#tarball`, and `.#image` on Linux, reusing the same `binary` derivation) whenever dependency-graph or Nix packaging inputs change, so broken Nix/release package builds fail in the merge queue instead of up to a week later in the scheduled `.github/workflows/release.yml` run.

Non-goals: building Nix packages on ordinary `rs/**` source edits, duplicating full 3-platform + Podman + npm release verification inside the merge queue (that stays in weekly `.github/workflows/release.yml`), or changing how `nix/binary.nix` compiles `moq-ros`.

## Plan

Decided 2027-01-01 (maintainer `/quest-import` triage of `#63`):

- **Gate `nix build --no-link` for `.#moq-ros`, `.#tarball`, and (on Linux) `.#image` in `quest.toml` on dependency-graph and Nix packaging inputs only.** Reuses the single `binary` derivation (`flake.nix`) so `.#tarball` and `.#image` add minimal work on top of `.#moq-ros` (~70 s cold build only when deps or Nix files change), keeps ordinary `rs/**` PRs fast in the merge queue, and leaves full 3-platform + Podman + npm validation in weekly `.github/workflows/release.yml` (rejected: closing `#63` as covered by weekly `release.yml`, which leaves up to a 7-day broken-`main` window; adding a post-merge `main`-only workflow, which allows broken `main` before alerting; triggering the Nix build on all `rs/**` changes, which adds unneeded merge-queue latency to every Rust PR).

Implementation guidance:

1. **Add the targeted Nix package gate in `quest.toml`:**
   - Add a `tier = "gate"` task (e.g. `[tests.nix_package]`) with `paths` scoped strictly to:
     - `Cargo.lock`
     - `nix/**`
     - `flake.nix`
     - `flake.lock`
     - `rust-toolchain.toml`
     - `snek.toml`
     - `rattle/*/mir/**`
   - Run `nix build --no-link .#moq-ros .#tarball`, plus `.#image` on Linux (`flake.nix` exports `packages.image` only when `pkgs.stdenv.hostPlatform.isLinux`). Because `.#moq-ros`, `.#tarball`, and `.#image` all depend on the same `binary` derivation, one Rust/zigbuild compilation covers every Nix package output.
   - Keep `rs/**` out of `paths` so normal Rust code PRs skip the cold Nix package build.
2. **Verify runner environment and task-cache behavior before landing:**
   - `.github/workflows/queue-build.yml` runs `nix develop .#check --command just ci --fail-fast` on `[self-hosted, public-linux-arm64]`. Verify `nix build --no-link` runs cleanly inside that environment: confirm `nix` is available in `devShells.check`, fixed-output `nix/mir.nix` fetches from `https://mir.moq.dev` succeed, and configured substituters (`https://nix.kixel.quest`) are accessible or cleanly handled without failing the build.
   - Verify `quest` task caching when `rs/**` is omitted from `paths`: check whether `cache = false` is required so a cached pass keyed only on `paths` cannot mask a later incompatibility when the gate runs, and verify `quest check` reports zero task-cache warnings.
3. **Verification:**
   - Exercise the new gate locally inside `nix develop .#check` (confirming `.#moq-ros`, `.#tarball`, and `.#image` on Linux build cleanly via `nix build --no-link`).
   - Confirm a `rs/**`-only change does not select the gate while a `Cargo.lock` or `nix/**` touch does, and run `nix develop .#check --command just check` + `nix develop --command just ci`.

## Closes

- [#63](https://github.com/moq-dev/robots/issues/63)

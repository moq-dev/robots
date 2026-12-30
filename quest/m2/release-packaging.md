# [S] Static binary, OCI image, and npm release pipeline

## Goal

Ship reproducible packaging and tag-triggered release automation (`v*`) so any robotics engineer can install `moq-ros` in one command (`curl` / GitHub Releases / Nix / Docker) on `x86_64` Linux, `aarch64` Linux (including NVIDIA Jetson Orin), and Apple Silicon macOS, and install `@moq/ros` + `@moq/ros-cockpit` from npm (and `esm.sh`).

Non-goals: per-ROS-distro `.deb` / `rosdistro` bloom packages (unnecessary by design because `moq-ros` is a single distro-agnostic binary), or Windows native binaries in v1.

## Plan

- **Nix packaging (`flake.nix`, `nix/`):**
  - Export `packages.moq-ros` / `packages.default` building the `moq-ros` binary reproducibly from `Cargo.lock` + fetched/verified Rattle MIR.
- **Release binaries & OCI image (`.github/workflows/release.yml`):**
  - On `v*` tags, build and upload `moq-ros` release tarballs + SHA-256 checksums for `linux-x86_64`, `linux-aarch64` (dynamic-link safe for Jetson `libnvv4l2` / VAAPI / NVENC dlopen, static musl/minimal-glibc fallback for headless robots), and `darwin-aarch64`, plus a one-line `install.sh`.
  - Publish a minimal multi-arch (`linux/amd64`, `linux/arm64`) OCI image `ghcr.io/moq-dev/robots` containing only `moq-ros` and CA certificates, verifying `docker run --rm --network host ghcr.io/moq-dev/robots up ...` works with zero ROS distro tag (`:latest` / `:vX.Y.Z`, no `:humble`/`:jazzy` matrix).
- **npm publishing:**
  - Pack and publish `@moq/ros` and `@moq/ros-cockpit` (including their `.wasm` artifacts) via OIDC trusted publishing, gated by a `dry-run` pack check verifying clean ESM imports, TypeScript `.d.ts` declarations, and browser WASM loading.
- **Verification:**
  - `just release-dry-run` checks Nix package build, OCI image smoke (`moq-ros --version`), and `npm pack --dry-run` + tarball smoke import in CI.

## Required

- [Pure-Rust RTPS/DDS bridge and zero-config CLI (moq-ros up and join)](/quest/m1/dds-rtps-bridge.md) - produces the `moq-ros` binary being packaged
- [TypeScript and WASM SDK (@moq/ros)](/quest/m2/js-ros-sdk.md) - first npm package published by this pipeline
- [Instant embeddable web cockpit (moq-ros element)](/quest/m2/web-cockpit.md) - second npm package published by this pipeline

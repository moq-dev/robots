# [XS] First release registry, environment, and post-tag verification

## Goal

Complete the one-time npm bootstrap, GitHub `npm` environment and `v*` tag-ruleset configuration, and GHCR visibility setup for the first `v*` release of `moq-ros`, `@moq/ros`, and `@moq/ros-cockpit`, then verify signed-out multi-arch (`amd64` + `arm64`) execution of `ghcr.io/moq-dev/robots` and clean browser WASM loading via `https://esm.sh/@moq/ros`.

Non-goals: redesigning `.github/workflows/release.yml`, changing the strict `X.Y.Z` single-version policy in `release/version.sh`, or adding new distribution channels (such as Homebrew or ROS `.deb` packages).

## Plan

Decided 2027-01-01 (maintainer `/quest-import` triage of `#62`, updated in maintainer `/quest-plan` vision audit):

- **Track the one-time registry bootstrap and post-tag verification as an `[XS]` quest in `m2`, gated on pre-`v0.1.0` breaking wire/packaging/reliability fixes and `Maintainer (action):` steps.** ✅ Keeps post-tag verification (signed-out multi-arch GHCR execution and browser `esm.sh` WASM loading, plus any packaging/export fix if `esm.sh` surfaces a snag) tracked in the quest tree while ensuring `v0.1.0` does not cut before breaking lease-fencing (`#69`), `.ros/cmd` publish removal, `operator_key` FNV-1a fix, `@moq/ros-cockpit` tarball fix, action-feedback (`#73`), and join-restart (`#74`) fixes land (rejected: keeping `#62` as a GitHub-only checklist issue; leaving `first-release-setup` ungated ahead of breaking wire and safety fixes).

Sequencing and verification guidance (referencing the `CONTRIBUTING.md` "First release" workflow and `.github/workflows/release.yml` introduced by PR `#59`):

1. **Bootstrap `@moq/ros` and `@moq/ros-cockpit` on npm (maintainer action):**
   - Neither package exists on npm yet, so OIDC trusted publishing cannot create them. An `@moq` scope owner must run `nix develop --command release/npm.sh .tmp/release` and manually publish `moq-ros-<version>.tgz` and then `moq-ros-cockpit-<version>.tgz` with `npm publish --access public`.
   - Because `release/npm.sh` calls `release/version.sh` (strict `X.Y.Z` matching across `Cargo.toml`, `js/ros/package.json`, and `js/cockpit/package.json`, currently `0.1.0`) and npm rejects republishing an existing version, either publish `0.1.0` by hand and bump all three manifests (plus `cargo update --workspace` and `bun install --lockfile-only`) to `0.1.1` before tagging `v0.1.1`, or bootstrap a lower strict-semver version (e.g. `0.0.1`) by hand so `v0.1.0` is the first tagged release.
2. **Lock down GitHub environment/tags and attach npm trusted publishers BEFORE pushing the first `v*` tag (maintainer action):**
   - On npm, add a trusted publisher to both `@moq/ros` and `@moq/ros-cockpit`: GitHub repository `moq-dev/robots`, workflow `release.yml`, environment `npm`, allowed to publish.
   - In `moq-dev/robots` GitHub settings, restrict the `npm` environment to `v*` tags and add a tag ruleset restricting who may create `v*` tags before pushing any `v*` tag.
3. **Cut the first `v*` tag and publish GHCR visibility (maintainer action):**
   - Push the first `v*` tag from `main` so `.github/workflows/release.yml` builds and publishes the release tarballs, `ghcr.io/moq-dev/robots`, and both npm packages via OIDC.
   - Once `release.yml` pushes `ghcr.io/moq-dev/robots`, change the package visibility on GitHub Packages to public.
4. **Agent-executable post-tag verification (once all `## Waiting` items clear):**
   - Confirm the published `ghcr.io/moq-dev/robots:latest` manifest includes both `linux/amd64` and `linux/arm64` (e.g. `docker manifest inspect ghcr.io/moq-dev/robots:latest`), and verify `docker run --rm ghcr.io/moq-dev/robots --version` succeeds signed out (no GHCR auth).
   - Verify `https://esm.sh/@moq/ros` loads its WASM cleanly in a real browser (headless Chromium importing `https://esm.sh/@moq/ros` and calling an exported WASM-backed schema/CDR helper with zero console or fetch errors). If a packaging or export snag surfaces (for example WASM asset URL resolution under `esm.sh`), fix it in `js/ros/` and add a regression test.
   - Delete this quest once both verifications pass.

## Required

- [Consolidate operator_key and MRPC into ros_bridge, prune demand.rt, and wire prefix_matches + snapshot bounds](/quest/m0/rattle-bridge-boundary.md) - fixes `operator_key`'s truncated FNV-1a constant on `ros/lease` before `v0.1.0`
- [Fence teleop lease releases by per-claim grant ID](/quest/m1/fenced-lease-release.md) - breaking `ros-command.v1` and Rattle lease ABI change that should ship in `v0.1.0` rather than immediately after
- [Delete legacy .ros/cmd CommandKind::Publish and enforce .ros/pub + Foxglove write guards](/quest/m1/remove-legacy-cmd-publish.md) - removes legacy `publish` from `ros-command.v1.schema.json` before `v0.1.0`
- [Fix @moq/ros bulk blobs, int8[], bounds/leaks, @moq/ros-cockpit tarball bloat & UX bugs, and release polish](/quest/m2/js-sdk-and-cockpit-fixes.md) - fixes `@moq/ros` `Int8Array` decoding, removes `dist/page/` from `@moq/ros-cockpit`'s npm tarball, and fixes `release.yml`/`nix/image.nix` before publishing immutable `0.1.0`

## Waiting

- Maintainer (action): as an `@moq` scope owner, run `nix develop --command release/npm.sh .tmp/release` and manually `npm publish --access public` on `@moq/ros` and then `@moq/ros-cockpit`, ensuring the version on `main` (`Cargo.toml`, `js/ros/package.json`, `js/cockpit/package.json`, plus lockfiles) is a higher strict-semver `X.Y.Z` than the bootstrapped npm version before tagging (verify: `npm view @moq/ros version` and `npm view @moq/ros-cockpit version` both return the bootstrapped version, and `release/version.sh` on `main` prints a newer `X.Y.Z`)
- Maintainer (action): before pushing the first `v*` tag, add npm trusted publishers (`moq-dev/robots`, workflow `release.yml`, environment `npm`, publish allowed) to both `@moq/ros` and `@moq/ros-cockpit`, restrict the GitHub `npm` environment to `v*` tags, and add a GitHub ruleset restricting `v*` tag creation (verify: `gh api repos/moq-dev/robots/environments/npm/deployment-branch-policies` lists `v*`, `gh api repos/moq-dev/robots/rulesets` shows the `v*` tag ruleset, and both npm packages list `moq-dev/robots` / `release.yml` / `npm` under Trusted Publishers)
- Maintainer (action): once `/quest/m3/action-feedback-demuxer.md` (PR `#73`) and `/quest/m3/join-publisher-restart.md` (PR `#74`) have also merged to `main`, push the first `v*` tag from `main` so `.github/workflows/release.yml` completes and, once the OCI image is pushed, change `ghcr.io/moq-dev/robots` package visibility to public (verify: `test ! -e quest/m3/action-feedback-demuxer.md && test ! -e quest/m3/join-publisher-restart.md`, the `v*` `Release` workflow run succeeded, `npm view @moq/ros version` and `npm view @moq/ros-cockpit version` match the tag, and an unauthenticated `docker manifest inspect ghcr.io/moq-dev/robots:latest` succeeds)

## Closes

- [#62](https://github.com/moq-dev/robots/issues/62)

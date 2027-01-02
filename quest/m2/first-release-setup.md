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

- [Echo grant_id in LeaseSnapshot and CmdVelFrame and switch operator_key to SHA-256](/quest/m0/rattle-lease-grant-and-sha256-keys.md) - finalizes `grant_id` lease/datagram wire format and SHA-256 `operator_key` before `v0.1.0`
- [Compile REP-2011 TypeDescription and IDL directly in Rattle, retiring Rust/TS .msg reconstructors](/quest/m0/rattle-type-description-and-idl.md) - fixes IDL `char` (`type_id = 13`) and RIHS01 verification across Rust, Foxglove, MCAP export, and `@moq/ros` before `v0.1.0`
- [Fix Zenoh proxy panics, separate E-stop control plane, drain shutdowns, and harden RPC dispatch](/quest/m1/bridge-control-plane-and-rpc-safety.md) - fixes Zenoh proxy panics, E-stop HOL blocking, and shutdown lease/Zenoh flushing before `v0.1.0`
- [Harden @moq/ros framing and WASM init, cockpit E-stop preemption, and moq-ros mcp bounds](/quest/m2/js-cockpit-estop-and-mcp-hardening.md) - fixes cockpit E-stop stall during release and removes `@moq/ros` top-level-await WASM init before the first npm publish
- [Move Foxglove and MCP to topic publish tracks and delete the TopicPublish request](/quest/m1/publish-track-clients.md) - changes the publish wire format, which would break clients after `v0.1.0`
- [Fix MoQ track compression, max_age expiry, timed group batching, datagram policy, 32 MiB cap, and unlisted raw media](/quest/m1/moq-track-policy-compression-and-batching.md) - adds optional `datagram` topic metadata in `ros-catalog.v1.schema.json` and fixes MoQ track framing/caps before `v0.1.0`
- [Move REP-2011 TypeDescriptions out of ros/catalog onto content-addressed schema tracks](/quest/m1/content-addressed-schema-tracks.md) - splits REP-2011 `TypeDescription` trees out of `ros/catalog` onto `schema/<RIHS01>` tracks before `v0.1.0`
- [Consolidate robot cameras and audio into the single ros broadcast as named Hang catalog tracks](/quest/m1/single-broadcast-media-catalog-tracks.md) - locks the 1-broadcast-per-robot `cam/*.hang.json` / `audio/*.hang.json` wire model before `v0.1.0`

## Waiting

- Maintainer (action): as an `@moq` scope owner, run `nix develop --command release/npm.sh .tmp/release` and manually `npm publish --access public` on `@moq/ros` and then `@moq/ros-cockpit`, ensuring the version on `main` (`Cargo.toml`, `js/ros/package.json`, `js/cockpit/package.json`, plus lockfiles) is a higher strict-semver `X.Y.Z` than the bootstrapped npm version before tagging (verify: `npm view @moq/ros version` and `npm view @moq/ros-cockpit version` both return the bootstrapped version, and `release/version.sh` on `main` prints a newer `X.Y.Z`)
- Maintainer (action): before pushing the first `v*` tag, add npm trusted publishers (`moq-dev/robots`, workflow `release.yml`, environment `npm`, publish allowed) to both `@moq/ros` and `@moq/ros-cockpit`, restrict the GitHub `npm` environment to `v*` tags, and add a GitHub ruleset restricting `v*` tag creation (verify: `gh api repos/moq-dev/robots/environments/npm/deployment-branch-policies` lists `v*`, `gh api repos/moq-dev/robots/rulesets` shows the `v*` tag ruleset, and both npm packages list `moq-dev/robots` / `release.yml` / `npm` under Trusted Publishers)
- Maintainer (action): push the first `v*` tag from `main` so `.github/workflows/release.yml` completes and, once the OCI image is pushed, change `ghcr.io/moq-dev/robots` package visibility to public (verify: the `v*` `Release` workflow run succeeded, `npm view @moq/ros version` and `npm view @moq/ros-cockpit version` match the tag, and an unauthenticated `docker manifest inspect ghcr.io/moq-dev/robots:latest` succeeds)

## Closes

- [#62](https://github.com/moq-dev/robots/issues/62)

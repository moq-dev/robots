# [M] Fix @moq/ros bulk blobs, int8[], bounds/leaks, @moq/ros-cockpit tarball bloat & UX bugs, and release polish

## Goal

Fix the verified runtime, security, packaging, and UX bugs in `@moq/ros` (PR `#36`/`#39`), `@moq/ros-cockpit` (PR `#57`), and the Nix/release pipeline (PR `#59`) before the first `v0.1.0` publish (enforced as a `## Required` prerequisite of `/quest/m2/first-release-setup.md`): wire 64 MiB bulk blob encoding and `Int8Array` decoding in `js/ros`, enforce peer frame bounds and group cleanup, strip the re-bundled `dist/page/` app from `@moq/ros-cockpit`'s npm tarball, fix cockpit E-stop/scrubber/rAF/sparkline bugs, and harden `nix/image.nix` and `release.yml`.

Non-goals: adding new cockpit panels or widgets, running the manual first npm/GHCR publish (tracked in `/quest/m2/first-release-setup.md`), or moving MRPC/`operatorKey` into Rattle (tracked in `/quest/m0/rattle-bridge-boundary.md`).

## Plan

Decided 2027-01-01 with the maintainer (`/quest-plan` audit):

- **Fix the verified `@moq/ros`, `@moq/ros-cockpit`, and release packaging defects prior to `v0.1.0` and gate `first-release-setup.md` on them.** ✅ Closes hostile-frame OOM in `topic.ts`, fixes `OccupancyGrid` `int8[]` sign corruption and unused 64 MiB blob encoding, stops shipping duplicate WASM + bundled deps in `@moq/ros-cockpit`'s npm tarball, keeps `Space` E-stop safe while driving, and fixes OCI DNS/retry/tag-check bugs (rejected: leaving `int8[]` as `Uint8Array` or shipping `dist/page/` inside the immutable `0.1.0` npm package).

Implementation guidance:

1. **Fix `@moq/ros` (`js/ros/`):**
   - Wire `MessageType.encode()` (`js/ros/src/message.ts:154-156`) to `Core.encodeWithBlobs()` so `Uint8Array`/`Int8Array`/`ArrayBuffer` fields pass through `ros_cdr.json_to_cdr_with_blobs` up to 64 MiB instead of expanding via `Array.from()` into 4× JSON number arrays.
   - Decode `int8[]` and `int8[N]` fields directly as `Int8Array` (deleting the `#signed` projector workaround at `js/ros/src/message.ts:104,144` and updating `js/ros/test/parity.test.ts:162`), so `nav_msgs/msg/OccupancyGrid` `-1` decodes as `-1` rather than `255`.
   - Fix `js/ros/src/message.ts:128` so referenced types outside `/msg/` are not silently dropped.
   - In `js/ros/src/topic.ts:237`, read frames via `group.nextFrame()` and enforce the maximum payload size *before* calling `readAll()` (matching `live.ts:139` and `rpc.ts:346`), fix same-microsecond sample dropping (`topic.ts:144`), and isolate iterator errors per subscriber (`topic.ts:154`).
   - In `js/ros/src/rpc.ts:279-301`, register `frames` (`firstGroup(input)`) in `cleanup` / `finally` so it closes cleanly on abort, timeout, or error.
   - Validate `prefix` via `ros_bridge` inside `Core.parseCommandPath()` (`js/ros/src/core.ts:157-169`).
   - In `js/ros/src/teleop.ts`: include `expected_broadcast_identity` in `commandFrame()` (`460-463`) on `claim`, `heartbeat`, `release`, and `clear_estop` **only** — keep `estop` explicitly unfenced by broadcast identity so E-stops still latch across a robot restart! Fail fast when a robot restart resets `lease_epoch` below `expected` on `claim()` (`318-320`) instead of waiting 5 s for `TIMEOUT`. Keep `estop({ signal })` resending until echoed (do **not** exit `"stopping"` on signal abort; only document that the caller's signal ends the wait).
   - In `js/ros/src/lease.ts:31-76`, reject JSON string values for numeric `u64` fields while continuing to ignore unknown extra properties (preserving forward compatibility with newer robots, matching Rust's `LeaseSnapshot`); in `js/ros/src/catalog.ts:189`, honor `additionalProperties: false` even when `properties` is absent and expand `tests/fixtures/ros_catalog/` golden parity cases.
   - In `js/ros/package.json:20-22`, declare explicit `"types"` on `"#core"` (`{ "types": "./dist/core/index.d.mts", "default": "./dist/core/index.mjs" }`).
2. **Fix `@moq/ros-cockpit` packaging and UX/perf bugs (`js/cockpit/`):**
   - Split the standalone Vite demo build out of `dist/` (e.g. `build:page` -> `outDir: "page"`, exclude `src/page.ts` from `tsconfig.build.json`) so `"files": ["dist"]` in `js/cockpit/package.json:23-29` ships only the library (`./element`, `./embed`) without `dist/page/`'s bundled `@moq/ros` and duplicate Rattle `.wasm` files. Update all four dependent paths together: point `js/cockpit/index.html:21` at `./src/page.ts`, point `js/cockpit/test/live.test.ts:86` and `js/cockpit/README.md:41` at the new output directory, and add `js/cockpit/page/` to `.gitignore` so `biome check js` skips it. Assert in `js/cockpit/scripts/tarballs.ts` that no `.wasm` or demo page bundle appears inside `@moq/ros-cockpit`'s tarball.
   - In `js/cockpit/src/drive.ts:154-174`, **keep `Space` as E-stop whenever control is active or being claimed** (so clicking a timeline slider or form field while driving never disables E-stop); protect typing in text controls (`input[type=text|search|url|number|...]` / `textarea` / `select` / `contentEditable`) by releasing active drive control when a text field gains focus (and ignoring `Space` in text inputs only when drive control is inactive). Send `cmd_vel` immediately on keydown/keyup state change rather than waiting up to 100 ms (`drive.ts:183`).
   - In `js/cockpit/src/element.ts:273-291`, reset `editing = false` on pointerup/blur/cancel so dragging the scrubber back to its starting value never freezes it, and pause the rAF update loop when in live mode with no active replay.
   - In `js/cockpit/src/inspect.ts:44-73`, reuse existing `<canvas>` elements and hoist `getComputedStyle` out of the per-series loop instead of recreating 12 canvases on every sample.
   - In `js/cockpit/src/cameras.ts:24-33,107`, remove closed `effect` from `active` and clean up error `<small>` nodes on mount failure/retry, and guard `now - last === 0` against `NaN kb/s`.
   - In `js/cockpit/src/forms.ts:41-55`, prefill fixed-size arrays (`minItems > 0`) with valid zero/placeholder defaults or size hints and render readable type names instead of raw `#/$defs/...` JSON pointers. Add unit tests for `forms.ts`, `inspect.ts`, and `element.ts` scrubber state in `js/cockpit/test/cockpit.test.ts`.
3. **Polish Nix, release scripts, and docs (from PR `#59`):**
   - Add `dockerTools.fakeNss` and a `/tmp` directory to `nix/image.nix:1-23` so `/etc/hosts` and temp files work in minimal containers.
   - In `.github/workflows/release.yml`: extract tag refs cleanly from `git ls-remote --tags --refs` (`cut -f2 | sed 's|^refs/tags/||' | grep -E '^v[0-9]+\.[0-9]+\.[0-9]+$'`, line 36), verify the tagged commit is reachable from `main`, and make `gh release create` (`line 189`) idempotent on rerun (`gh release view` / `upload --clobber`).
   - In `release/binary.sh:31`, keep `trap cleanup EXIT` and add `trap 'exit 1' INT TERM` beside it (matching `release/install.sh:53`) so signal termination exits immediately and runs `cleanup`; fix `release/version.sh:12` to parse `package.json` with JSON rather than fragile `sed`; use `shasum -a 256` fallback in `release/install.test.sh:21`; assert exact `.tgz` filenames (`moq-ros-${version}.tgz`, `moq-ros-cockpit-${version}.tgz`) in `js/cockpit/scripts/tarballs.ts:19`; make `just release-dry-run` work on macOS (skip Linux-only `nixpkgs#chromium`); simplify `justfile:128-153` (`test-js-cockpit`) to avoid duplicate `bun install`; and update `README.md:58` (remove "planned" from `<moq-ros>`).
4. **Verification:**
   - Run `nix develop --command just ci` (including `js_ros`, `js_cockpit`, `tarballs.ts`, `installer`, and `workflows`).

## Related

- [Fence teleop lease releases by per-claim grant ID](/quest/m1/fenced-lease-release.md) - also updates `js/ros/src/teleop.ts`
- [Consolidate operator_key and MRPC into ros_bridge, prune demand.rt, and wire prefix_matches + snapshot bounds](/quest/m0/rattle-bridge-boundary.md) - moves `operatorKey` and `mrpc.ts` into Rattle WASM
- [Set up npm, the npm environment, and GHCR for the first release](/quest/m2/first-release-setup.md) - requires this quest before cutting `v0.1.0`

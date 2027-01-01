# [S] Delete dead scaffolding, unused configs, and untested Jetson scripts

## Goal

Remove dead m0 scaffolding (`rattle/ros_smoke/`, `js/smoke/`), orphaned `deny.toml`, noisy prose-comment policy checks, unexercised `src/generated/` build-script code, and the untested `bench/jetson.sh` + `bench/tegrastats.py` scripts (marking `bench/RESULTS.md` stale pending its post-#56 re-run) so CI, MIR uploads, lockfiles, and repo docs stay lean and honest.

Non-goals: changing any runtime behavior of `moq-ros`, `@moq/ros`, or the active Rattle crates (`ros_schema`, `ros_cdr`, `ros_bridge`), or re-running the benchmark suite itself (handled in `/quest/m3/livekit-benchmark.md`).

## Plan

Decided 2027-01-01 with the maintainer (`/quest-plan` audit):

- **Delete `rattle/ros_smoke/`, `js/smoke/`, `deny.toml`, and untested `bench/jetson.sh` + `bench/tegrastats.py` immediately.** ✅ `ros_schema`, `ros_cdr`, and `ros_bridge` already exercise the full `snek` + Rust + WASM + Bun pipeline, `deny.toml` has zero callers, and `bench/jetson.sh` + `bench/tegrastats.py` have never run on a Jetson and carry an active `summarize` JSON-parse race (rejected: keeping `ros_smoke`/`js/smoke` as a separate gate; keeping untested Jetson scripts in-tree before hardware verification).

Implementation guidance:

1. **Delete `ros_smoke` and `js/smoke`:**
   - Remove `rattle/ros_smoke/`, `tests/ros_smoke.rs`, `tests/ros_smoke.mjs`, and `js/smoke/`.
   - Remove `[tests.smoke]` from `quest.toml:187-203`, the `cp js/smoke/package.json "$out/js/smoke"` stub copy and `smoke` directory creation from `justfile:132,138`, the `ros_smoke` examples in `CONTRIBUTING.md:23-24`, and refresh `bun.lock` (`bun install`).
2. **Delete orphaned `deny.toml` and clean up `quest.toml` + `rs/moq-ros-rattle/build.rs`:**
   - Delete `deny.toml`.
   - Extract the 90-line inline `[tests.policy]` bash script (`quest.toml:71-159`) into a checked-in script (e.g. `scripts/policy-check.sh`) so `shfmt` formats and checks it, add `"scripts/policy-check.sh"` to `[tests.policy].paths` so edits to the script always trigger the policy gate, and drop the `<!-- proven -->` README HTML-comment checks (`quest.toml:101-108,148-154`).
   - Remove redundant `"justfile"` / `"quest.toml"` entries from `[tests.ros_bridge]` and `[tests.ros_cdr]` (`quest.toml:236,276-277`, already covered by `invalidate_all`).
   - Delete the unexercised `src/generated/` materialization branch in `rs/moq-ros-rattle/build.rs:28-40,68-82`.
3. **Park untested Jetson benchmark scripts and mark `bench/RESULTS.md` stale:**
   - Delete `bench/jetson.sh` and `bench/tegrastats.py`, the `bench-jetson` recipe in `justfile:12-14`, the `Tegrastats` test class and `import tegrastats` in `bench/test_bench.py:14,122-146`, and update `bench/README.md:9,58` and `bench/analyze.py:125` accordingly.
   - Add a clear top-of-file notice to `bench/RESULTS.md` stating that the current `teleop-bufferbloat` numbers predate PR `#56` (`topic_forward.rs` expiry fix) and ran 3 cells concurrently at `n = 1`, pending the serialized re-run tracked in `/quest/m3/livekit-benchmark.md`.
4. **Verification:**
   - Run `nix develop .#check --command just check` and `nix develop --command just ci` (confirming `bun install --frozen-lockfile`, `shfmt`, `policy`, `bench`, `rust`, `js_ros`, and `js_cockpit` all pass).

## Related

- [Re-run transport benchmark post-#56 and add browser fan-out + Jetson numbers](/quest/m3/livekit-benchmark.md) - re-runs `bench/RESULTS.md` and re-introduces tested Jetson sampling once measured on Orin NX

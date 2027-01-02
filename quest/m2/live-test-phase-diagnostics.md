# [XS] Add phase diagnostics and per-step deadlines to live SDK drive test

## Goal

Building on PR `#124`'s steady-rate `drive()` helper in `js/ros/test/live.test.ts` (and extending `js/ros/test/rig.ts` to expose child-process status and buffered stderr/stdout), add phase-labeled progress, independent per-step deadlines, and a shared overall deadline just under Bun's 5 s limit across every wait in `drives the robot, which then only takes the operator's calls` (`js/ros/test/live.test.ts:74-96`) so any stall names the exact failing step, elapsed budget, last sent/received event and lease state, and child-process status/output before Bun kills the test—without raising Bun's 5 s timeout or masking lost commands—then run a bounded repeated Linux `aarch64` matrix under queue-like concurrency to localize any remaining stall or record classification evidence on `#131`.

Non-goals: raising Bun's 5 s test timeout, adding retries or sleeps that hide dropped commands, or closing `#131` without reproducing and fixing a failing phase.

## Plan

Decided 2027-01-02 (afk, `/quest-afk`): add phase-labeled per-step deadlines and diagnostics on top of PR `#124` without closing `#131` unless a failing phase reproduces and is fixed (the merge-queue timeout in `runs/53288376205` killed all 3 child processes with no phase markers and did not reproduce in 78/78 local `aarch64` runs, so diagnostics alone must leave `#131` open for classification).

Implementation guidance:

1. **Instrument every wait in `drives the robot, which then only takes the operator's calls` (`js/ros/test/live.test.ts`, `js/ros/test/rig.ts`):**
   - Wrap every unbounded wait after PR `#124`'s `drive()` helper—`claim`, `/arm`, `mallory` connect/catalog/refusal, `estop` + zero-velocity echo, `clearEstop`, and `close` + zero-velocity echo—with explicit phase labels, independent per-step deadlines, **and** one shared overall deadline just under Bun's 5 s test limit (or step deadlines clamped to remaining test budget) so cumulative slowness across earlier steps still trips the diagnostic before Bun kills the test at 5 s.
   - Extend `js/ros/test/rig.ts` (keeping compatibility with `js/cockpit/test/live.test.ts`, which shares `Rig`) to expose live/exit status for `#relay`, `#bridge`, and `#peer` and retain a bounded tail of `#bridge` (and `#relay`) stdout/stderr (currently piped and unread) so any timeout reports the stalled phase, elapsed duration, last sent/received event and lease snapshot state, and child-process status/recent output before teardown kills them.
   - Keep Bun's 5 s overall test timeout intact and do not mask lost commands with blind retries.
2. **Run a bounded repeated Linux `aarch64` matrix and update `#131`:**
   - Build `moq-ros` and `ros_peer` once and export `RIG_RELAY`, `RIG_BRIDGE`, and `RIG_PEER` (matching `justfile`'s `test-js-ros` recipe; `rig.ts` throws without them), then run a bounded repeated `bun test js/ros/test/live.test.ts` matrix on Linux `aarch64` under queue-like CPU concurrency (`quest gate`), or repeat `just test-js-ros`.
   - If a specific phase stalls, fix the root cause (or file/link a focused fix) and re-verify; otherwise record the matrix results and diagnostic coverage on `#131` and **do not close `#131`** (keep it open until a failing phase reproduces and is fixed or repeated runs classify it).
   - Run `nix develop --command just ci`.

## Required

- [Harden @moq/ros framing and WASM init, cockpit E-stop preemption, and moq-ros mcp bounds](/quest/m2/js-cockpit-estop-and-mcp-hardening.md) - adds the steady-rate `drive()` helper to `js/ros/test/live.test.ts` (`#124`)

## Related

- [#131](https://github.com/moq-dev/robots/issues/131) - keep open until a failing phase reproduces and is fixed or repeated `aarch64` runs classify it

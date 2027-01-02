# [XS] Add phase diagnostics and per-step deadlines to live SDK drive test

## Goal

Building on PR `#124`'s steady-rate `drive()` helper in `js/ros/test/live.test.ts`, add phase-labeled progress and independent per-step deadlines across every wait in `drives the robot, which then only takes the operator's calls` (`js/ros/test/live.test.ts:74-96`) so any stall names the exact failing step, last sent/received event and lease state, and child-process teardown state—without raising Bun's 5 s timeout or masking lost commands—then run a bounded repeated Linux `aarch64` matrix under queue-like concurrency to localize any remaining stall or record classification evidence on `#131`.

Non-goals: raising Bun's 5 s test timeout, adding retries or sleeps that hide dropped commands, or closing `#131` without reproducing and fixing a failing phase.

## Plan

Decided 2027-01-02 (afk, `/quest-afk`): add phase-labeled per-step deadlines and diagnostics on top of PR `#124` without closing `#131` unless a failing phase reproduces and is fixed (the merge-queue timeout in `runs/53288376205` killed all 3 child processes with no phase markers and did not reproduce in 78/78 local `aarch64` runs, so diagnostics alone must leave `#131` open for classification).

Implementation guidance:

1. **Instrument every wait in `drives the robot, which then only takes the operator's calls` (`js/ros/test/live.test.ts`):**
   - Wrap every unbounded wait after PR `#124`'s `drive()` helper—`claim`, `/arm`, `mallory` connect/catalog/refusal, `estop` + zero-velocity echo, `clearEstop`, and `close` + zero-velocity echo—with explicit phase labels and independent per-step deadlines well under Bun's 5 s test timeout.
   - On any step deadline expiry, fail with a structured diagnostic naming the stalled phase, elapsed duration, last sent/received event and lease snapshot state, and the live/exit status of all 3 child processes (`moq-relay`, `moq-ros`, `ros_peer`) before teardown kills them.
   - Keep Bun's 5 s overall test timeout intact and do not mask lost commands with blind retries.
2. **Run a bounded repeated Linux `aarch64` matrix and update `#131`:**
   - Run a bounded repeated `bun test js/ros/test/live.test.ts` matrix on Linux `aarch64` under queue-like CPU concurrency (`quest gate`) to attempt reproduction.
   - If a specific phase stalls, fix the root cause (or file/link a focused fix) and re-verify; otherwise record the matrix results and diagnostic coverage on `#131` and **do not close `#131`** (keep it open until a failing phase reproduces and is fixed or repeated runs classify it).
   - Run `nix develop --command just ci`.

## Required

- [Harden @moq/ros framing and WASM init, cockpit E-stop preemption, and moq-ros mcp bounds](/quest/m2/js-cockpit-estop-and-mcp-hardening.md) - adds the steady-rate `drive()` helper to `js/ros/test/live.test.ts` (`#124`)

## Related

- [#131](https://github.com/moq-dev/robots/issues/131) - keep open until a failing phase reproduces and is fixed or repeated `aarch64` runs classify it

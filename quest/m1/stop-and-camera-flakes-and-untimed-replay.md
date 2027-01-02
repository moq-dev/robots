# [S] Fix the missed zero Twist and latched camera timeouts, and explain untimed replay

## Goal

Find and fix the root causes of the missed zero `Twist` in `a_lost_relay_stops_the_robot` (`#90`) and the latched-camera timeout after `video.g2` in `a_returning_viewer_gets_the_latched_image` (`#97`), and print an actionable diagnostic when timed `join` replay meets a `moq-lite-05/06` track without timestamps (`#101`).

Non-goals: isolating DDS test domains or changing the `tests/ros_interop.sh` images (handled in `/quest/m0/dds-test-isolation-and-ci-hygiene.md`), loosening test deadlines, adding retry loops, or redesigning `moq-lite-06` timestamps.

## Plan

Decided 2027-01-02 with the maintainer (`/quest-plan` root causes and physics limits):

- **Trace both failures to a root cause after the DDS domains are isolated, and fix them without wider timeouts.** ✅ Separates interference between tests from real runtime bugs, so a stop that really goes missing is not dismissed as a flake (rejected: wider deadlines; closing the issues on domain isolation alone).

Implementation guidance:

1. **Trace and fix `#90` and `#97` (`rs/moq-ros/tests/up.rs`):**
   - On failure, record the matched writer GUID and sequence numbers for the moving and zero `Twist` samples (`#90`), and the observed catalog track names, demand transitions, encoder releases, and keyframe arrivals (`#97`).
   - Reproduce both under parallel contention without relaxing the original 4 s and returning-viewer deadlines.
   - For `#90`, account for RustDDS 0.15.1 hiding an acknowledged sample once its writer unmatches, and check whether any runtime gap remains after the relay-loss stop in `/quest/m3/relay-restart-resilience.md`.
   - For `#97`, check whether relay demand retention, encoder teardown, or latched-image replay drops the returning viewer's keyframe.
2. **Explain untimed replay (`#101`):**
   - When `moq-ros join` attempts timed replay on a track without trusted media timestamps (`moq-net` discards the advertised scale on `moq-lite-05/06`), say that timed replay needs a relay supporting `moq-lite-07`. Keep refusing to invent timestamps, and keep live media working on `moq-lite-06`.
   - Cover the diagnostic and live `moq-lite-06` forwarding with deterministic forced-version tests.
3. **Verification:**
   - Report repeated runs of both `up` tests under parallel load before and after, the forced `moq-lite-06` tests, and `nix develop --command just ci`.

## Required

- [Isolate DDS test domains across Rust and JS and fix CI and policy gaps](/quest/m0/dds-test-isolation-and-ci-hygiene.md) - removes interference between tests, so what still fails is a real bug

## Closes

- [#90](https://github.com/moq-dev/robots/issues/90) - finds why the zero Twist goes missing
- [#97](https://github.com/moq-dev/robots/issues/97) - finds why a returning viewer misses the latched image
- [#101](https://github.com/moq-dev/robots/issues/101) - explains why timed replay needs `moq-lite-07`

## Related

- [Verify and harden moq-ros across live relay restarts](/quest/m3/relay-restart-resilience.md) - changes the stop on relay loss
- [Re-run x86_64 transport benchmark post-#56 and add browser fan-out](/quest/m3/livekit-benchmark.md) - needs reliable `up` tests

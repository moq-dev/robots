# [S] Verify and harden moq-ros across live relay restarts

## Goal

Exercise `moq-tokio`'s built-in reconnect loop against real mid-session relay drops and restarts for `moq-ros up` (with `--ring` and active teleop), `join`, `foxglove`, `mcp`, and `record`, and fix the concrete gaps exposed: trigger immediate fail-safe teleop stop on link loss via `Connection::monitor()` without rotating `broadcast_identity` or discarding `--ring` history, verify operator sessions recover cleanly, and enforce `record`'s fail-closed single-prefix archive contract without silent post-outage data loss.

Non-goals: wrapping a second redial/backoff loop around `moq-tokio` (`Client::connect` already retries with 200 ms–5 s backoff by default), resuming `moq-ros record` into a sealed or restarted-clock archive prefix (which silently drops post-outage samples), QUIC multipath bonding (tracked in `/quest/m3/multipath-bonding.md`), or changing `rattle/` crates or wire schemas.

## Plan

Decided 2027-01-01 with the maintainer (`/quest-plan` vision audit, refined during review):

- **Build on `moq-tokio`'s built-in reconnect loop and trigger `proven::disconnect` (zero `Twist` + latched `estop: true`) whenever `Observation::disconnects` advances during an active lease.** ✅ `moq-tokio 0.22.6` already keeps the local graph, `origin` routes, and `--ring` history alive across transient relay drops, and `Observation::disconnects` catches every real transport drop (excluding hitless handovers) even when disconnect and reconnect coalesce between monitor polls—eliminating silent stale-lease motion without inventing a duplicate retry layer or corrupting `moq-archive` prefixes (rejected: building a duplicate 30 s redial loop; checking only `Phase::Disconnected`; releasing without latching E-stop or waiting on the 5 s TTL; rotating `broadcast_identity` on reconnect, which breaks `--ring` dumps and MCP `live()`; appending resumed `record` sessions into a sealed/used store prefix).

Implementation guidance:

1. **Immediate fail-safe stop on relay loss in `moq-ros up` (`rs/moq-ros/src/lib.rs`):**
   - Watch `connection.monitor()` (`state_changed`) inside `run_up`'s event loop and track the last observed `Observation::disconnects` counter (not only `Phase::Disconnected`, because `moq-tokio` coalesces a fast `Disconnected → Connected` cycle between polls).
   - Whenever `Observation::disconnects` advances while a teleop lease is active (even if the current `Phase` is already `Connected` again), call `LiveCommandBridge::shutdown` (`proven::disconnect`) inside `rpc_gate.transition(...)` so the robot emits one zero `Twist` immediately (reusing the bounded local-reader ack wait from PR `#72`) and cancels active RPC actions instead of waiting up to the 5 s lease TTL.
   - Keep `broadcast_identity`, `origin` routes, local `graph::Graph`, and `--ring` retention workers **unchanged** across the reconnect so pre-incident `--ring` history stays dumpable on the same `ros` route and `moq-tokio` re-announces the existing routes once the relay returns.
   - Preserve `proven::disconnect`'s latched `estop: true` invariant (at the owner's rank): after the relay reconnects and `ros/lease` is republished, teleop remains safely E-stopped until an operator of sufficient rank explicitly calls `clear_estop` and takes a fresh `claim` (preventing blind motion resumption after an outage).
2. **Verify and fix operator/recorder recovery across a live relay restart:**
   - **`moq-ros join` (`rs/moq-ros/tests/join.rs`), `foxglove` (`tests/foxglove.rs`), and `mcp` (`tests/mcp.rs`):** add live integration tests that stop and restart the MoQ relay mid-session. Confirm `moq-tokio` reconnects automatically, `consumer.follow(...)` tears down stale per-generation tasks/fences while offline, and topics/RPC/cameras resume cleanly once the relay and `up` return; fix any route-rebind or stale-state bug uncovered.
   - **`moq-ros record` (`tests/record.rs`):** verify behavior when the relay drops and restarts mid-recording. Preserve `Recording::add`'s fail-closed single-prefix contract (`rs/moq-ros/src/bag/archive.rs`): never append to a sealed (`.end`) or clock-reset prefix. If the `ros` broadcast ends on relay drop, flush already-buffered objects and exit with a clear error so the caller/supervisor starts a fresh prefix cleanly (documenting this explicitly if behavior differs from `README.md`).
3. **Verification:**
   - Add live relay-restart tests verifying:
     1. Dropping the relay under an active lease triggers immediate zero `Twist` and latched `estop: true` via `Observation::disconnects` (well before the 5 s TTL), **including a test where `Disconnected → Connected` completes between monitor polls** so the coalesced transition still fires the fail-safe stop.
     2. After the relay restarts, `moq-ros up` resumes on the same `broadcast_identity`, `--ring` samples captured before and during the outage are dumpable via `moq-ros dump`, and teleop rejects `claim` until `clear_estop` is issued and succeeds afterward.
     3. `join`, `foxglove`, and `mcp` survive a relay restart without exiting or leaking stale tasks/fences.
     4. `record` never silently drops post-outage samples into a sealed or restarted-clock prefix.
   - Run `nix develop --command just ci`.

## Related

- [Make moq-ros up event-driven for commands, announcements, and local graph samples](/quest/m1/event-driven-up-loop.md) - drives `run_up`'s `tokio::select!` where `connection.monitor()` plugs in

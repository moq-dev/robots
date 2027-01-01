# [S] Single-active DDS RPC proxy ownership for moq-ros join

## Goal

Ensure at most one `moq-ros join` DDS server is active per Service or Action endpoint on a given `(DDS domain, prefix)`—staying passive with zero DDS server endpoints bound while a native ROS server or another bridge already owns the endpoint, draining any simultaneous-start active requests or goals cleanly on collision, and resuming automatically when the active server leaves—so unowned `GetResult` and `CancelGoal` requests always receive a single terminal reply without racy multi-proxy status consensus.

Non-goals: changing topic forwarding (`forward_remote_topic`), replacing or conflating `Proxies::lease` (`rs/moq-ros/src/rpc/proxy.rs:58-61`, which caches the remote robot's teleop `LeaseSnapshot` for outbound `CausalFence` headers), or changing the MoQ-side `RpcTransport` protocol.

## Plan

Decided 2026-12-31 with the maintainer (`/quest-import`):

- **Per-endpoint single-active RPC proxy ownership with passive standby, collision drain, and automatic resume.** ✅ Eliminates [#24](https://github.com/moq-dev/robots/issues/24)'s dual-yield hang and phantom duplicate DDS endpoints by guaranteeing a single sole responder per Service/Action without racy cross-topic `GoalStatusArray` inspection or whole-process teardown when only one endpoint overlaps (rejected: active-active `GoalStatusArray` peer inspection; whole-`join` fail-loud exit on duplicate `(domain, prefix)`; whole-`join` passive standby).

Implementation guidance:

1. **Replace active-active per-request yielding with an explicit per-endpoint ownership state machine (`rs/moq-ros/src/rpc/proxy.rs`):**
   - Model each Service proxy (`rr{local}Reply`) and Action proxy (`rr{local}/_action/send_goalReply`) with a small, unit-testable state machine: `Passive ↔ Active ↔ Draining → Passive` (including `Draining → Active` when every competing `local_reply` owner departs before the drain finishes, so new requests are never stranded behind a long-running drained goal).
   - Delete `RequestRoute::{New, Goal { owned }}`, `RequestRoute::yield_to_peer`, and active-active peer yielding in `skip_request` (`proxy.rs:392-431,486,536,573,753`). Keep bridge-origin request filtering (`!bridges.contains(&id.identity.writer_guid.prefix)`) so a proxy still ignores requests emitted by another bridge participant, and re-evaluate live ownership from `participant.discovered_writers()` immediately before accepting every new Service request or `SendGoal` (never relying solely on a periodic poll tick).
   - Keep `Proxies::lease` (`proxy.rs:58-61`) strictly for outbound `CausalFence` headers; local DDS proxy ownership is driven solely by RTPS/DDS discovery on the local `DomainParticipant`.
2. **Passive standby before binding DDS endpoints (`proxy.rs:156-254,433-455,701-743`):**
   - Do not bind DDS server endpoints (`create_action_proxy` or Service `rq`/`rr` topics, readers, and writers) unconditionally inside `forward_local_action_proxy` / `forward_local_service_proxy`.
   - Start each endpoint task in `Passive` with zero DDS server endpoints bound. Observe `participant.discovered_writers()` across a short bounded initial discovery settle window (so a second `join` starting after an existing native server or peer `join` sees its `local_reply` writer before attempting promotion) and continue watching discovery periodically (or via participant discovery events if exposed).
   - While any other participant (native server or peer bridge) advertises a writer on `local_reply`, stay `Passive` and emit a single concise warning on stderr noting whether the endpoint is yielding to a native server or a peer bridge (resetting the once-per-yield log gate only after returning to `Active`).
   - When `Passive` and no other participant owns `local_reply`, bind the DDS server endpoints, publish their writer GUIDs to `marker` (`BRIDGE_MARKER_DDS_TOPIC`, `rs/moq-ros/src/lib.rs:1155,2287-2302`), and enter `Active`.
3. **Collision detection, SEDP marker-race safety, and clean `Draining`:**
   - While `Active` (both on periodic discovery checks and immediately before accepting any new Service request or `SendGoal`), inspect `participant.discovered_writers()` for competing writers on `local_reply` (with `peer != local`):
     - **Lower-GUID peer (`peer < local`):** transition `Active → Draining` immediately and ignore the new request, regardless of whether `peer` has published `BRIDGE_MARKER_DDS_TOPIC` yet (both a native server and a lower-GUID peer bridge win the tie-break, so immediate yield never causes mutual withdrawal).
     - **Higher-GUID peer (`peer > local`) in `bridges`:** ignore it; that peer is a bridge and will yield to us.
     - **Higher-GUID peer (`peer > local`) not yet in `bridges`:** because SEDP can announce a peer bridge's `rr` writer before its `BRIDGE_MARKER_DDS_TOPIC` writer (`lib.rs:2287-2312`), do **not** withdraw immediately on first sight—wait a bounded marker-confirmation window (e.g., 200 ms) and **hold** incoming new Service / `SendGoal` requests (bounded by `MAX_RPC_CONCURRENCY`) until the peer is classified so a late-starting native server and the proxy can never both execute the same request. If `peer` publishes `BRIDGE_MARKER_DDS_TOPIC` or disappears within that window, stay `Active` and dispatch the held requests; if it remains present without a bridge marker past the window, confirm it as a native ROS server (which always takes precedence), drop the held requests, and transition `Active → Draining`.
   - In `Draining` (log a single warning once):
     - If all competing `local_reply` owners (native servers and lower-GUID bridges) disappear from discovery before draining completes, transition immediately back `Draining → Active` and resume serving new requests.
     - **Service proxy:** ignore new incoming DDS requests; finish all in-flight `calls` and send their replies; once `calls.is_empty()`, wait for RTPS acknowledgments with a bounded timeout (`async_wait_for_acknowledgments`, matching `rs/moq-ros/src/lib.rs:1438-1441` and `rs/moq-ros/src/rpc/dispatch.rs:369-372`) before dropping the Service DDS readers/writers/topics and entering `Passive` (0 ms wait if idle with no reply sent).
     - **Action proxy:** ignore new `SendGoal` requests and do not answer unowned `GetResult` or idle `CancelGoal` requests; continue serving already-accepted/in-flight `goals` (feedback, `CancelGoal`, `GetResult`, and `status`) until `calls.is_empty()` and `goals.is_empty()` (bounded by `MAX_CALL` — `MAX_DDS_ACTION_WAIT + HANDSHAKE`, ~10 min 15 s at `rs/moq-ros/src/rpc/socket.rs:16` and `rs/moq-ros/src/lib.rs:1139` — for running goals plus up to 5 s `MAX_DDS_RPC_WAIT` at `lib.rs:1138` for post-completion result retention, or 0 ms when idle), then drop `LocalActionProxy` (removing all DDS endpoints from SEDP discovery) and enter `Passive`.
4. **Sole-owner `GetResult` and `CancelGoal` replies while `Active` (`proxy.rs:265-272,538-590`):**
   - When `Active` with no competing peer bridge `local_reply` writer in discovery (the steady state), answer every native `GetResult` and `CancelGoal` request directly without yielding:
     - `GetResult` for an unknown or expired UUID → `STATUS_UNKNOWN = 0` with default result payload.
     - `CancelGoal([0; 16])` (cancel all) with no active goals → `ERROR_NONE = 0` with an empty `goals_canceling` list (not `ERROR_UNKNOWN_GOAL_ID = 2`).
     - `CancelGoal(uuid)` for an unknown or expired UUID → `ERROR_UNKNOWN_GOAL_ID = 2` with an empty `goals_canceling` list.
     - `CancelGoal(uuid)` for a retained goal already in a terminal state (`status` in `4..=6`) → `ERROR_GOAL_TERMINATED = 3`; for a goal already canceling (`status == 3`), return `ERROR_NONE = 0` with that goal rather than `ERROR_UNKNOWN_GOAL_ID = 2`.
   - **During a transient collision drain** (while a higher-GUID draining peer bridge's `local_reply` writer is still present in `participant.discovered_writers()`): do **not** immediately reject unowned `GetResult(uuid)` or `CancelGoal(uuid)` requests as unknown, or the client will receive a spurious `STATUS_UNKNOWN` / `ERROR_UNKNOWN_GOAL_ID` before the draining peer's real reply. Hold unowned control requests (bounded by `MAX_RPC_CONCURRENCY`) while that peer bridge writer remains present, opening a temporary `TRANSIENT_LOCAL` reader on `rt{local}/_action/status` (filtering out the local status writer GUID) only for the duration of the drain overlap: drop any held request whose UUID appears in the peer's status (the draining peer owns and answers it), and answer any remaining unowned request once the draining peer's `local_reply` writer departs (or a bounded deadline such as `MAX_DDS_RPC_WAIT` passes), then close the temporary reader.
5. **Signal-driven clean exit and automatic standby promotion (`rs/moq-ros/src/lib.rs:2314-2420`, `rs/moq-ros/src/cli/mod.rs:794`):**
   - Expose and select on the existing `shutdown_signal()` (`Ctrl-C` / `SIGTERM`, `cli/mod.rs:794`) inside the `Command::Join` loop (`lib.rs:2314-2420`) so operator interrupts and systemd restarts break out of the loop cleanly, aborting tasks and dropping `Proxies` and the `DomainParticipant` (emitting immediate SEDP disposals rather than leaving a dead writer until the multi-period DDS participant lease expires).
   - When an owning `join` exits cleanly or a native server stops, SEDP removes its `local_reply` writer; the `Passive` standby detects the unowned reply topic and promotes `Passive → Active` automatically without restarting `join`.
6. **Verification (`rs/moq-ros/src/rpc/proxy_test.rs`, integration tests, and `tests/ros_rpc_interop.sh`):**
   - Replace `joining_mid_goal_only_changes_election_for_new_requests` (`proxy_test.rs:86-94`) with deterministic unit tests for the `Passive ↔ Active ↔ Draining → Passive` ownership state machine, including lower/higher GUID tie-breaking, `Draining → Active` resumption when a competing owner disappears, native-server precedence, and the SEDP marker-arrival race (verifying held requests and zero mutual withdrawal).
   - Add real multi-participant RustDDS integration tests covering:
     1. Sequential two-`join` startup on the same `(DDS domain, prefix)`: second stays passive (no duplicate DDS server endpoints), and unknown/expired UUID `GetResult` / `CancelGoal` plus idle `CancelGoal([0; 16])` each receive exactly one terminal reply.
     2. Second `join` starting mid-goal: stays passive; the active goal receives feedback, cancels or completes cleanly on the owner; `GoalStatusArray` is never split across two writers.
     3. Simultaneous two-`join` startup collision: lower-GUID winner serves new goals; loser drains an accepted in-flight goal; `GetResult` and `CancelGoal` for the draining goal each receive exactly one reply (no premature `STATUS_UNKNOWN` / `ERROR_UNKNOWN_GOAL_ID` from the winner); loser drops to passive without mutual deadlock or flapping.
     4. Owner exit/restart (including sending `SIGTERM` to a real `moq-ros join` process): standby automatically promotes to `Active` promptly without waiting for a DDS lease timeout, and answers both unknown-UUID requests and new Service/Action calls.
     5. Native ROS Service/Action server overlap: `join` stays passive when a native server is already present, holds requests during marker confirmation and drains without duplicate execution if a native server arrives late (even with a higher `GuidPrefix`), resumes immediately (`Draining → Active`) if the native server exits during a drain, and promotes (`Passive → Active`) once the native server departs.
   - Extend `tests/ros_rpc_interop.sh` (per `rs/AGENTS.md`) with a second `moq-ros join` on the same prefix and a native `rclpy` client/server to exercise unknown-UUID / idle cancel-all replies, native-server precedence, and `SIGTERM` failover end-to-end against a real `moq-relay` and ROS 2 container.
   - Run `nix develop --command just ci`.

## Closes

- [#24](https://github.com/moq-dev/robots/issues/24)

## Related

- [Native kixel-00 DIAL and MoqPush transport upgrade](/quest/m3/kixel-native-transport.md) - swaps only the MoQ-side `RpcTransport`; local DDS proxy ownership stays orthogonal

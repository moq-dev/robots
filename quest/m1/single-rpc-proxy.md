# [M] Serve each joined Action and Service from one proxy at a time

## Goal

When several `moq-ros join` processes expose the same Action or Service on one DDS domain, one of them serves it and the others stand by. Every `GetResult` and `CancelGoal` request then gets an answer, including for an expired or unknown goal and for an idle cancel-all, where today every proxy yields and the client waits forever.

Non-goals: handing a running goal to another join, or electing among native ROS servers.

## Plan

Decided 2026-12-31 while importing the issue:

- **Stand by instead of routing each request.** `RequestRoute::Goal { owned: false }` in `rs/moq-ros/src/rpc/proxy.rs` yields to any other reply writer, which is silence when that one yields too. With one server there is nobody to yield to, so an unknown goal is answered at once (rejected: electing a responder per request from the peers' status history, as a proxy that hasn't received the owner's status yet would answer "unknown" for a live goal).
- **The incumbent keeps serving once a later join has discovered it.** A join that starts serving before then is a simultaneous start, which may move new work but never a goal: each stays with its owner until it ends (rejected: ordering by start time, which needs synchronized clocks).
- **A native server wins over every proxy**, whenever it appears.

Implementation guidance:

1. **Role:** before creating endpoints, a proxy looks for a reply writer of the same name in another participant. If there is one it stands by with no endpoints, and serves once discovery reports the last one lost. Drive this from discovery changes rather than a timer. Put the role in one helper that Actions and Services share, as a pure reducer over discovery and goal events.
2. **Retiring:** a proxy that serves retires when a native server's reply writer appears, or that of another proxy with a lower GUID, as when both started before they discovered each other. It takes no new work from then on, finishes the goals and calls that it owns, and removes its endpoints. If the other server leaves first, it serves again. A native server also answers "unknown" for the proxy's goals, as it does today, since the bridge can't silence it.
3. **Requests while another proxy retires:** the survivor holds a control request that matches no goal of its own, at most `MAX_RPC_CONCURRENCY` of them. It answers once the other has retired, or after `MAX_DDS_RPC_WAIT` if the other's latest status history lacks the goal (for cancel-all, any active goal). If the history has it, the owner answers and the survivor drops the request. At the bound, answer "unknown" rather than drop the request. The retiring proxy leaves requests for goals that it doesn't own to the survivor.
4. **Delete** `RequestRoute` and the peer election in `skip_request`. Keep its filter for requests that come from another bridge participant.
5. **Clean exit:** `moq-ros join` handles no signals, so after Ctrl-C a standby would wait for the 50 s participant lease of RustDDS. Catch SIGINT and SIGTERM, as `shutdown_signal` in `rs/moq-ros/src/cli/mod.rs` does, and drop the proxies and the participant so that DDS announces their end. Only a crash waits for the lease.
6. **Verification:**
   - Explore the reducer exhaustively for two and three proxies over start, discovery in any order, accept, expiry, a native server that arrives and leaves, retirement and crash. Each request gets an answer unless its owner crashed, a live owned goal is never reported unknown by a proxy outside of the bounds above, and the overlap ends.
   - Test two joined participants and a client over RustDDS: an expired result, an unknown UUID, idle cancel-all, a second join mid-goal with a cancellation after it, an owner that restarts, and a native server that arrives while a proxy serves, which then gets every new request alone.
   - Extend `tests/ros_rpc_interop.sh` with a second `join` on the same prefix and a native `rclpy` client. Stop the serving `join` with SIGTERM and check that the standby answers well before the lease expires.
   - Replace `joining_mid_goal_only_changes_election_for_new_requests`, which asserts today's silence, and keep its native-server case.

## Hosts

- linux - `tests/ros_rpc_interop.sh` runs ROS 2 in a container with host networking

## Closes

- [#24](https://github.com/moq-dev/robots/issues/24)

## Related

- [Hardware video and audio bridge (moq-video and moq-audio)](/quest/m1/hardware-video-bridge.md) - extends the same `join` process

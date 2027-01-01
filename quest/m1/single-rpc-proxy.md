# [M] Serve each joined Action and Service from one proxy at a time

## Goal

When several `moq-ros join` processes expose the same Action or Service on one DDS domain, one of them serves it and the others stand by. Every `GetResult` and `CancelGoal` request then gets an answer, including for an expired or unknown goal and for an idle cancel-all, where today every proxy yields and the client waits forever.

Non-goals: handing a running goal to another join, or electing among native ROS servers.

## Plan

Decided 2026-12-31 while importing the issue:

- **Stand by instead of routing each request.** `RequestRoute::Goal { owned: false }` in `rs/moq-ros/src/rpc/proxy.rs` yields to any other reply writer, which is silence when that one yields too. With one server there is nobody to yield to, so an unknown goal is answered at once (rejected: electing a responder per request from the peers' status history, as a proxy that hasn't received the owner's status yet would answer "unknown" for a live goal).
- **The incumbent keeps serving.** A later join never takes over, whatever its GUID, so active goals stay with their owner. A native server still wins over every proxy.

Implementation guidance:

1. **Role:** before creating endpoints, a proxy looks for a reply writer of the same name in another participant. If there is one it stands by with no endpoints, and serves once discovery reports the last one lost. Drive this from discovery changes rather than a timer. Put the role in one helper that Actions and Services share, as a pure reducer over discovery and goal events.
2. **Simultaneous start:** two proxies can create endpoints before they discover each other. The lower GUID then stays. The other takes no new work, finishes the goals and calls that it owns, and retires its endpoints.
3. **Requests during that overlap:** the survivor holds a control request for a goal that it doesn't own, at most `MAX_RPC_CONCURRENCY` of them, and answers it when the other has retired. If the other owned the goal it has replied already, and ROS clients ignore the second reply to a sequence number. Once the bound is reached, answer "unknown" rather than drop the request. The retiring proxy leaves requests for goals that it doesn't own to the survivor.
4. **Delete** `RequestRoute` and the peer election in `skip_request`. Keep its filter for requests that come from another bridge participant.
5. **Verification:**
   - Explore the reducer exhaustively for two and three proxies over start, discovery in any order, accept, expiry, retirement and crash. Each request gets an answer unless its owner crashed, a live owned goal is never reported unknown outside of the bound above, and the overlap ends.
   - Test two joined participants and a client over RustDDS: an expired result, an unknown UUID, idle cancel-all, a second join mid-goal with a cancellation after it, an owner that restarts, and a standby that takes over.
   - Extend `tests/ros_rpc_interop.sh` with a second `join` on the same prefix and a native `rclpy` client.
   - Replace `joining_mid_goal_only_changes_election_for_new_requests`, which asserts today's silence.

## Hosts

- linux - `tests/ros_rpc_interop.sh` runs ROS 2 in a container with host networking

## Closes

- [#24](https://github.com/moq-dev/robots/issues/24)

## Related

- [Hardware video and audio bridge (moq-video and moq-audio)](/quest/m1/hardware-video-bridge.md) - extends the same `join` process

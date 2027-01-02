# [S] Prove the wire format and admission rules for topic publish tracks

## Goal

Add the bounded codecs, path builders and admission state machine for long-lived topic publish tracks to `rattle/ros_bridge`, with shared Rust and WASM fixtures. Nothing uses them yet.

Non-goals: robot or client IO, changes to `/cmd_vel`, Services or Actions, and removal of the `TopicPublish` request.

## Plan

Decided 2027-01-02 with the maintainer (`/quest-plan`):

- **Give every sender one long-lived MoQ track per topic, and every sender one numbered results track from the robot, replacing the `TopicPublish` request.** ✅ One path serves single messages and fast streams. Today each message is its own rendezvous, and a topic takes one at a time, so the rate over a long link is capped by the round trip (rejected: unconfirmed tracks for streams beside the old request for single messages, which keeps the allowlist and fence in two places).
- **The robot and the sender each set a max delay per topic, and the shorter one wins. The robot defaults to 5 s.** ✅ A remote user can ask for fresher delivery but never make the robot act on older commands than its owner allows (rejected: robot only, sender only).

Design, settled here:

1. **Broadcasts and grants.**
   - Each sender (one process, or one Foxglove client) picks a random 128-bit ID. Several senders can share an operator and a topic, as they can today.
   - A sender announces a hidden broadcast at `.ros/pub/<escaped-topic>/<operator>/<sender>` with one timed track, `samples`. Keeping the topic and operator in the path preserves the relay's per-topic grants. One broadcast holding every topic would weaken them.
   - The robot announces `.ros/pub/.results/<operator>/<sender>` with one track, `results`, only while that sender is live.
   - Operator names with a leading `.` are refused here, so reserved segments cannot collide.
2. **Sample frame.** One group per message. The group sequence is the message number, so it is not repeated in the frame. A sender that closes and reopens a topic continues its numbering, or picks a new sender ID, so a late result never matches a newer message.
   - Little-endian header: format version `u8`, RIHS01 digest (32 bytes), robot broadcast identity (length-prefixed, at most 256 bytes), lease epoch `u64`, deadline `u64` in microseconds on the robot's clock. Then raw CDR.
   - The whole frame keeps today's 4 MiB RPC limit.
3. **Two age limits, because one is not enough.**
   - Superseded messages: the sender's track sets MoQ `max_age` to its own delay, and the robot subscribes with `Start::Live { max }` at its own limit. MoQ clamps the two to the shorter one and skips late messages before they use the link. A sender delay of zero means newest only.
   - The newest message: MoQ never expires the latest group, however old it is. The frame's deadline covers that, so one old goal cannot arrive after an outage.
   - The robot's limit is always positive. It bounds the deadline, so zero would refuse everything.
   - The sender estimates the robot's clock from the newest robot timestamp on the results track plus 999/1000 of the time since it arrived. The timestamp trails by the downlink delay, and the slower rate absorbs clock drift up to 1000 ppm. The estimate therefore never runs ahead, and an error makes a message expire early. No clock sync is needed.
   - The robot sends a clock record every 10 s while a sender is live, so an idle sender's estimate stays within about 10 ms plus the downlink delay.
   - The deadline is the estimate plus the smaller of the robot's limit and the sender's delay plus the round trip measured at opening. Without the round trip, a delay shorter than it would expire every message on a healthy link. A zero delay uses the robot's limit.
   - A robot limit shorter than the round trip cannot work. The sender reports that as an error and sends nothing.
   - The robot refuses a deadline beyond its own clock plus its limit.
4. **Admission.** `admit_publish` takes the robot clock, lease snapshot, sender, topic policy, highest number dispatched and the header. It returns dispatch or one typed refusal: not publishable, type mismatch, stale fence, E-stop, expired, deadline too far, duplicate. Motion topics and both Twist types stay refused, whatever the allowlist says.
5. **Results.** Each record names the topic and an inclusive number range with one code.
   - `written`: handed to the local middleware. This is the final state on Zenoh.
   - `acknowledged`: every reliable DDS reader confirmed it.
   - `unacknowledged`: a reliable DDS reader did not confirm it within the 5 s the request path allows today. This is final.
   - `skipped`: superseded past the max delay, or never received.
   - The refusals above, plus `no_reader`.
   - Adjacent equal records merge, so a fast stream costs a bounded rate and not one record per message. Every record carries a robot timestamp.
   - An opening record gives the robot's clock, limit and readiness, so a sender can start after one round trip and measure it.

Prove on MIR:

- Decoding is total, panic-free and bounded.
- Only a live deadline within the robot's limit, the current fence, no E-stop and a number above the last one dispatched can dispatch.
- Dispatched numbers strictly increase.
- The sender's clock estimate never exceeds the robot's clock while relative drift stays within 1000 ppm.
- Result ranges never overlap, and merging loses no number.

Add golden frames to `tests/fixtures/` and run them, with malformed and truncated inputs, in Rust and WASM. Check admission against a simple oracle over random clocks, drift, lease changes and reordering.

## Hosts

- linux - required for `snek prove --write` and `just upload`

## Related

- [Bridge local-to-remote topic publications and leased /cmd_vel in moq-ros join](/quest/m3/join-bidirectional-publish.md) - a high-rate sender that needs these tracks

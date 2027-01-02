# [M] Accept topic publish tracks on the robot and use them in topic pub

## Goal

`moq-ros up` accepts the publish tracks from `/quest/m1/publish-track-core.md` on DDS and `rmw_zenoh`, reports every message's outcome on the sender's results track, and `moq-ros topic pub` uses them. Foxglove and MCP keep the `TopicPublish` request until the next quest.

Non-goals: changes to `/cmd_vel`, its lease, Services or Actions.

## Plan

The design is settled in `/quest/m1/publish-track-core.md`. Guidance:

1. **Robot receiver.**
   - Discover senders the way command paths are discovered today, including route handover and restart. Take the operator from the announced path only.
   - Subscribe to `samples` only when the topic is in `publish_topics`, is not a motion topic and has a local reader outside the bridge. No reader means no uplink. Report `no_reader` or the refusal on the results track so the sender does not wait in silence.
   - Keep one long-lived local writer per topic. Deliver reliable topics in order, and newest-first when the sender's delay is zero.
   - Call `admit_publish` and perform only a bounded, non-blocking in-memory enqueue inside `FenceGate::dispatch`, as the request path does now; never call synchronous Zenoh `.wait()` (`Publisher::matched`, `Publisher::write`, where `#88`'s `CongestionControl::Drop` publisher can still block 51 ms+ on fragmented drops) or other middleware waits while holding the gate. The off-gate writer must recheck the fence immediately before each middleware write and drop all still-queued publishes on E-stop or lease/epoch change so queued commands can never reach ROS after E-stop. Record `written` only after the off-gate write returns `Ok`; report any write error (such as Zenoh outgoing-budget exhaustion) as a failure result instead of `written`.
   - Track DDS acknowledgements without blocking later messages.
   - Bound senders per operator, operators, buffered bytes and result records. A stalled results reader costs only its own records, and the sender then sees them as unknown.
2. **Config.** Add `publish_max_delay_ms` to `[topics.*]` and the top level of `moq-ros.toml`, default 5000. Refuse zero with an error that names the sender's `--max-delay 0` for newest-only delivery. It is separate from `max_age_ms`, which covers telemetry. Publish the limit in `ros/catalog` only if the results track's opening record turns out not to be enough.
3. **CLI.**
   - `topic pub --once` waits for its result: `acknowledged` on DDS, `written` with today's warning on Zenoh. Any other result, or 15 s without one, is a nonzero exit with the reason.
   - `--rate` no longer waits a round trip per message. It prints skipped and refused counts and exits nonzero on a refusal.
   - Add `--max-delay`, with the same syntax as `topic echo`.
   - A takeover still stops a running publisher, because the fence is fixed when it starts.
4. **Tests.**
   - On DDS and Zenoh, over a real relay: order, allowlist and motion refusals, a stale epoch, E-stop latched midway, reader leaving and returning, robot restart, and sender restart.
   - Cut the link longer than the max delay with one message waiting. It must never be delivered. Show that the test fails with only MoQ's own limit in place.
   - Two senders with the same operator publish to one topic at the same time, and each gets its own results.
   - Carry over the stalled-Zenoh `< 51 ms` E-stop regression test (`#117`) when the robot adopts publish tracks so a stalled Zenoh publish stream cannot delay E-stop, verifying that queued publishes are dropped on E-stop/lease change and that a failed off-gate write is never reported as `written`.
   - A sender idle for 10 minutes, with its clock running fast and slow, still gets its next message through. Use simulated time.
   - A `--max-delay` shorter than the round trip still delivers on a healthy link, and a robot limit shorter than it gives a clear error.
   - A matched reader that never acknowledges gives `unacknowledged`, not a hang.
   - A sender asking for more than the robot's limit gets the robot's limit.
   - Measure `topic pub --rate` throughput with 100 ms added round trip against the current request path, and the results track's share of the uplink.

## Required

- [Prove the wire format and admission rules for topic publish tracks](/quest/m1/publish-track-core.md) - supplies the codecs and admission rules

# [M] Move Foxglove and MCP to topic publish tracks and delete the TopicPublish request

## Goal

Foxglove and MCP publish over the tracks from `/quest/m1/publish-track-robot.md`, and the old `TopicPublish` request is gone from the robot, clients, schemas and fixtures before `v0.1.0`.

Non-goals: new MCP tools, and changes to Services, Actions or teleop.

## Plan

The design is settled in `/quest/m1/publish-track-core.md`. Guidance:

1. **Foxglove (`rs/moq-ros/src/foxglove/write.rs`).**
   - Each client is its own sender, so two clients can publish to one topic. Hold one track per topic for each client. MoQ's age limit replaces the per-topic queue and its expiry timers, so delete them.
   - Keep `--max-delay` with its 5 s default, and accept `0` as newest only. It becomes the sender's delay.
   - Report each refused or skipped message to the client that sent it. Send Zenoh's "unacknowledged" notice once per topic, not once per message.
   - Keep the per-client request rate, the motion refusals and the teleop path as they are.
2. **MCP (`rs/moq-ros/src/mcp/tools.rs`).**
   - `topic_publish` keeps its arguments and its result, including `ack: true` with the Zenoh warning. It sends one message and waits for its result within the existing deadline.
   - Keep the track open between calls for a bounded idle time, so repeated calls skip the setup.
3. **Delete the old path.**
   - Remove `RpcKind::TopicPublish`, its dispatch arm, `rpc::cli::publish`, its path helper if unused, and the replay capacity reserved for topic writes. Keep kind 8 reserved so it is never reused.
   - Update the MRPC fixtures, `js/ros/src/mrpc.ts` and the relay grant examples. Explain the upgrade order in the README: robot first, then clients.
4. **Tests.** Port every allowlist, fence, E-stop, stalled-Zenoh `< 51 ms` E-stop (`#117`), and motion refusal test to the tracks before deleting the old one (retiring the blocking `RpcKind::TopicPublish` Zenoh arm permanently). Run the live Foxglove contract, the MCP tests and `tests/ros_interop.sh`. No old client is released, so nothing answers its request and it times out. Say so in the README's upgrade notes.

## Required

- [Accept topic publish tracks on the robot and use them in topic pub](/quest/m1/publish-track-robot.md) - supplies the robot receiver and results track

## Closes

- [#117](https://github.com/moq-dev/robots/issues/117)

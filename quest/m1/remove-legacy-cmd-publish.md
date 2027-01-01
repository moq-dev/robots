# [M] Delete legacy .ros/cmd CommandKind::Publish and enforce .ros/pub + Foxglove write guards

## Goal

Eliminate the legacy `.ros/cmd/.../lease` `CommandKind::Publish` path—which currently bypasses the robot's deny-by-default `publish_topics` allowlist, ignores lease ownership, and fails to block namespaced `*/cmd_vel` or `geometry_msgs/msg/Twist`—by removing `publish` from `ros-command.v1.schema.json` in place before `v0.1.0`, routing both `moq-ros foxglove --allow-write` and non-`/cmd_vel` `moq-ros topic pub` through the fenced, acknowledged, allowlisted `.ros/pub` (`RpcKind::TopicPublish`) path, wiring runtime `ros-command.v1.schema.json` validation, and guarding non-loopback Foxglove write binds behind an explicit opt-in flag.

Non-goals: changing leased `/cmd_vel` teleop broadcasts on `.ros/cmd/.../cmd_vel` (which remain zero-YAML), inventing DDS-style subscriber acknowledgements over Zenoh, or adding per-user WebSocket auth tokens to Foxglove Studio.

## Plan

Decided 2027-01-01 with the maintainer (`/quest-plan` audit & review):

- **Delete `CommandKind::Publish` from `schemas/ros-command.v1.schema.json` in place before `v0.1.0` and route Foxglove `clientPublish` and non-`/cmd_vel` CLI `topic pub` through `.ros/pub` on both DDS and `rmw_zenoh`, reversing `quest/README.md:25`'s zero-YAML non-motion topic publish allowance (keeping `/cmd_vel` teleop zero-YAML).** ✅ Closes the allowlist + lease bypass (`rs/moq-ros/src/lib.rs:3388-3398`, `rs/moq-ros-dds/src/bridge.rs:80-87,201-212`), deletes Foxglove's `u64::MAX` retained-command overwrite hack (`rs/moq-ros/src/foxglove/write.rs:133-137`), deletes `publish_writers`/`pending_publishes` (~150 lines) from `run_up`, eliminates `moq-ros topic pub`'s second MoQ connection and 4× JSON integer-array CDR bloat, preserves non-`/cmd_vel` CLI `topic pub` and Foxglove `clientPublish` on `rmw_zenoh` robots (checking `publish_topics` + causal fence + matching Zenoh subscriber liveliness and noting delivery is unacknowledged on Zenoh), and gates `/quest/m2/first-release-setup.md` on this pre-`v0.1.0` schema change (rejected: keeping `CommandKind::Publish` on `.ros/cmd`; dropping non-`/cmd_vel` publishing on Zenoh robots; adding `--allow-unlisted-publish`; publishing a v2 schema before v0.1.0).
- **Require loopback `--listen` by default when `moq-ros foxglove` runs with `--allow-write` or `--allow-teleop`, with an explicit opt-in flag (`--allow-remote-write`) for trusted-LAN setups.** ✅ Prevents accidental unauthenticated LAN exposure while preserving the trusted-LAN workflow documented in `rs/moq-ros/README.md` (rejected: refusing non-loopback unconditionally; leaving non-loopback writes enabled silently).

Implementation guidance:

1. **Remove `CommandKind::Publish` from the command schema and robot bridge:**
   - Remove `"publish"`, `publish`, `payload`, and `payload_base64` from `schemas/ros-command.v1.schema.json`, keeping the full `u64` range (`0..=u64::MAX`) on `expected_lease_epoch` (preserving compatibility with `/quest/m1/fenced-lease-release.md`'s `u64::MAX` no-op and rollover tests); update `tests/fixtures/ros_command/` golden fixtures if present.
   - Delete `CommandKind::Publish`, `PublishTarget`, `is_motion_publish`, and the `Publish` match arm in `rs/moq-ros-dds/src/bridge.rs` and `rs/moq-ros-dds/src/relay.rs`.
   - Delete `publish_writers`, `pending_publishes`, `PublishWriter`, and the `CommandKind::Publish` handler block in `rs/moq-ros/src/lib.rs` (around `lib.rs:2010,2048,3388`).
   - Wire runtime `schemas/ros-command.v1.schema.json` validation (or strict fail-closed deserialization verified against the schema in golden parity tests) in both Rust (`CommandWire`) and `js/ros` so invalid command envelopes fail closed consistently.
2. **Route `moq-ros foxglove --allow-write` through `.ros/pub` and guard non-loopback `--listen`:**
   - In `rs/moq-ros/src/foxglove/write.rs:334-345,597-612`, restrict `clientPublish` to topics where `topic.publishable` is true (matching the robot's `publish_topics` allowlist), dispatch non-motion publishes via `RpcKind::TopicPublish` with the current `(broadcast_identity, lease_epoch)` fence, and delete the `u64::MAX` fake-claim overwrite hack (`write.rs:133-137`).
   - In `rs/moq-ros/src/cli/mod.rs:137-141` and `rs/moq-ros/src/foxglove.rs`, refuse non-loopback `--listen` addresses when `--allow-write` or `--allow-teleop` is enabled unless `--allow-remote-write` is explicitly passed, validate the `Host` header against the bound address (`localhost:<port>` when loopback, or exact bound IP:port), add a per-client rate bound on incoming write/twist frames (`foxglove/write.rs:582-624`), and cap per-client panel permits so one client cannot exhaust all 64 global `bridge.panels` (`foxglove.rs:169,304`).
   - Avoid advertising `["services", "clientPublish"]` in `serverInfo` when connected to a read-only replay (`foxglove.rs:344-346`).
3. **Enable allowlisted `.ros/pub` on `rmw_zenoh`, route non-`/cmd_vel` `moq-ros topic pub` through `.ros/pub`, and update docs:**
   - Enable `publishable: true` on `rmw_zenoh` bridges for topics permitted by `publish_topics` (`rs/moq-ros/src/lib.rs:3589`) and handle `RpcKind::TopicPublish` in `rs/moq-ros/src/rpc/dispatch.rs` + `rs/moq-ros-zenoh` by checking the robot's `(broadcast_identity, lease_epoch)` fence and verifying a matching local Zenoh subscriber exists via liveliness before publishing raw CDR, returning an OK status noting that Zenoh delivery is unacknowledged (no reader ACK).
   - Update `rs/moq-ros/src/cli/mod.rs:1232-1628` (`run_pub`) so non-`/cmd_vel` publications reuse the single MoQ connection and invoke `RpcKind::TopicPublish` (carrying raw CDR + fence, surfacing clear `TopicNotPublishable` errors) instead of opening a second MoQ connection and publishing JSON byte arrays on `.ros/cmd/.../lease`.
   - Preserve zero-YAML `/cmd_vel` teleop on the leased `.ros/cmd/.../cmd_vel` path (sending `expected_broadcast_identity` and bounded `lease` snapshot `max_size`).
   - Update `rs/moq-ros/README.md` (Remote topics, Foxglove, and Services/Actions/Zenoh `line 77` sections) to document that non-`/cmd_vel` `topic pub` and Foxglove `clientPublish` use `.ros/pub` with `publish_topics` on both DDS and `rmw_zenoh` (with reader ACKs on DDS and liveliness-checked unacknowledged writes on Zenoh) and that non-loopback Foxglove writes require `--allow-remote-write`.
4. **Verification:**
   - Add regression tests proving: (a) a raw `{"kind":"publish",...}` frame on `.ros/cmd` is rejected by `moq-ros up`; (b) `foxglove --allow-write` cannot publish to `/robot/cmd_vel`, `Twist`, or topics omitted from `publish_topics`, and succeeds on allowlisted topics via `.ros/pub`; (c) `foxglove --listen 0.0.0.0:8765 --allow-write` fails closed without `--allow-remote-write` and succeeds with it; (d) `moq-ros topic pub` succeeds on allowlisted topics over one MoQ connection on both DDS and `rmw_zenoh` (requiring a matching Zenoh subscriber via liveliness and failing closed when absent) and still drives `/cmd_vel` zero-YAML via lease.
   - Run `nix develop --command just ci`.

## Related

- [Fence teleop lease releases by per-claim grant ID](/quest/m1/fenced-lease-release.md) - also updates `schemas/ros-command.v1.schema.json`, `foxglove/write.rs`, and `cli/mod.rs`

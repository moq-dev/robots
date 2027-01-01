# moq-ros-dds

Pure Rust RTPS/DDS raw-sample edges and the MoQ ROS bridge reducer. The shell keeps
CDR bytes and writer GIDs intact. Schema and lease/QoS/demand functions come from
the shared `moq-ros-rattle` build-time bindings, which are emitted from the
proven Rattle crates without committing generated source trees here.

The `MockRelay` is a deterministic producer/consumer model for tests. Production
sessions use the published `moq-net` and `moq-tokio` crates with the same catalog,
track, group, and demand contracts.

Each authorized operator broadcast under `<prefix>/.ros/cmd/[rank-<n>/]<operator-id>`
contains two dedicated tracks. `lease` is a reliable, ordered stream with priority
127. It carries the bounded JSON objects defined by
[`schemas/ros-command.v1.schema.json`](../../schemas/ros-command.v1.schema.json),
which are limited to `claim`, `heartbeat`, `release`, `takeover`, `estop`,
`clear_estop`, and non-motion `publish`. A `heartbeat` or `release` that carries
`expected_lease_epoch` applies only to that grant. A `twist` JSON object is invalid on this
track and cannot bypass the motion gate.

`cmd_vel` is a separate priority-120 newest-first datagram track with `max_age = 0`.
Its complete frame is exactly the following bytes, with no JSON envelope or length
prefix.

```
offset 0..8   lease_epoch as unsigned u64 little-endian
offset 8..N   raw CDR geometry_msgs/msg/Twist payload, including its 4-byte CDR
              encapsulation and at least one payload byte
```

Frames are bounded to 64 KiB of CDR, rejected when shorter than 8 bytes, when the
CDR body is empty, when E-stop is latched, or when
`ros_bridge::lease::admit_cmd_at` rejects the epoch, operator, or dead-man window.
The newest frame replaces older pending velocity frames, so loss never makes a
stale velocity wait behind reliable lease history. Lease transitions still emit a
zero-Twist CDR sample on ownership loss.

<!-- proven -->
| Invariant | MIR proves | Tests cover |
| --- | --- | --- |
| Demand and source-bridge fences | `ros_bridge` reducer supplies the loop predicate | lazy upload, attach/detach, and mirrored-source filtering |
| Lease rank and epoch fencing | `ros_bridge` reducer | rank escalation, E-Stop clear, timeout/release zero twist |
| RIHS01 schema hashing | `ros_schema` hash functions | local definitions and catalog registration |
| RTPS/CDR boundary | Rust envelope checks | bounded encode/decode and truncation behavior |
<!-- /proven -->

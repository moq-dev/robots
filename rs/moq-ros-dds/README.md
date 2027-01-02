# moq-ros-dds

Pure Rust RTPS/DDS raw-sample edges and the MoQ ROS bridge reducer. The shell keeps
CDR bytes and writer GIDs intact. Schema and lease/QoS functions come from
the shared `moq-ros-rattle` build-time bindings, which are emitted from the
proven Rattle crates without committing generated source trees here.

The `MockRelay` is a deterministic producer/consumer model for tests. Production
sessions use the published `moq-net` and `moq-tokio` crates with the same catalog,
track, group, and demand contracts.

Each authorized operator broadcast under `<prefix>/.ros/cmd/[rank-<n>/]<operator-id>`
contains two dedicated tracks. `lease` is a reliable, ordered stream with priority
127. It carries the bounded JSON objects defined by
[`schemas/ros-command.v1.schema.json`](../../schemas/ros-command.v1.schema.json),
which are limited to `claim`, `heartbeat`, `release`, `takeover`, `estop`
and `clear_estop`. To clear a stop, supply the current lease epoch in
`expected_lease_epoch`. The robot refuses missing, null or stale epochs.
The robot drops legacy `publish` frames. Non-motion
writes use the allowlisted `.ros/pub` RPC. Each `claim` or `takeover` must supply
a fresh non-zero 64-bit `grant_id`. Its `heartbeat`, `release`, and `cmd_vel`
frames must repeat that non-zero ID and come from the owning path rank. A supplied
`expected_lease_epoch` must also match. Before the echo, release by `grant_id`
alone. The robot echoes the active `grant_id` (or `0` when unowned, released, or
stopped) on `ros/lease` snapshots so compliant clients sharing the same operator
and rank can tell who won a claim race and avoid accidental motion or release
under a lost claim. Because `ros/lease` is readable by subscribers, `grant_id` is
not a secret capability: publishers authorized for the exact same operator and
rank remain mutually trusted, while publishers at other ranks cannot renew,
release, or drive the lease even with the echoed `grant_id`. `estop` and
`clear_estop` never require a `grant_id`. A `twist` JSON object is invalid on
this track and cannot bypass the motion gate.

The lease `owner` is truncated SHA-256 (big-endian first 8 bytes) over the UTF-8
operator ID, with zero mapped to one. Zero signals an unowned lease. Upgrade
robots and clients together. Pre-release builds using FNV-1a derive different
owner IDs.

**Upgrade `moq-ros up` and clients together.** `grant_id` is mandatory on
`claim`, `takeover`, `heartbeat`, `release`, `ros/lease` snapshots, and `cmd_vel`
datagrams.

`cmd_vel` is a separate priority-120 newest-first datagram track with `max_age = 0`.
Its complete frame is exactly the following bytes, with no JSON envelope or length
prefix.

```
offset 0..8   lease_epoch as unsigned u64 little-endian
offset 8..16  non-zero grant_id as unsigned u64 little-endian
offset 16..N  raw CDR geometry_msgs/msg/Twist payload, including its 4-byte CDR
              encapsulation and at least one payload byte
```

Frames are bounded to 64 KiB of CDR, rejected when shorter than 21 bytes, when
`grant_id` is zero, when the CDR body is empty, when E-stop is latched, or when
`ros_bridge::lease::admit_cmd_at` rejects the epoch, grant, operator, path rank, or dead-man window.
The newest frame replaces older pending velocity frames, so loss never makes a
stale velocity wait behind reliable lease history. Lease transitions still emit a
zero-Twist CDR sample on ownership loss.

<!-- proven -->
| Invariant | MIR proves | Tests cover |
| --- | --- | --- |
| Demand and source-bridge fences | Outside MIR | lazy upload, attach/detach, and mirrored-source filtering |
| Lease rank, grant and epoch fencing | `ros_bridge` reducer | rank escalation, E-Stop clear, timeout/release zero twist |
| RIHS01 schema hashing | `ros_schema` hash functions | local definitions and catalog registration |
| RTPS/CDR boundary | Rust envelope checks | bounded encode/decode and truncation behavior |
<!-- /proven -->

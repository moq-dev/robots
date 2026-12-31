# moq-ros-dds

Pure Rust RTPS/DDS raw-sample edges and the MoQ ROS bridge reducer. The shell keeps
CDR bytes and writer GIDs intact. Schema and lease/QoS/demand functions come from
the shared `moq-ros-rattle` build-time bindings, which are emitted from the
proven Rattle crates without committing generated source trees here.

The `MockRelay` is a deterministic producer/consumer model for tests. Production
sessions use the published `moq-net` and `moq-tokio` crates with the same catalog,
track, group, and demand contracts.

The command track under an authorized `.ros/cmd` path carries bounded JSON objects
defined by [`schemas/ros-command.v1.schema.json`](../../schemas/ros-command.v1.schema.json).
The bridge validates the command kind, optional lease epoch, and byte-array payload
before applying the shared lease reducer.

<!-- proven -->
| Invariant | MIR proves | Tests cover |
| --- | --- | --- |
| Demand and source-bridge fences | `ros_bridge` reducer supplies the loop predicate | lazy upload, attach/detach, and mirrored-source filtering |
| Lease rank and epoch fencing | `ros_bridge` reducer | rank escalation, E-Stop clear, timeout/release zero twist |
| RIHS01 schema hashing | `ros_schema` hash functions | local definitions and catalog registration |
| RTPS/CDR boundary | Rust envelope checks | bounded encode/decode and truncation behavior |

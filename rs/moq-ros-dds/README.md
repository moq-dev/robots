# moq-ros-dds

Pure Rust RTPS/DDS raw-sample edges and the MoQ ROS bridge reducer. The shell keeps
CDR bytes and writer GIDs intact. Schema and lease/QoS/demand functions are the
Rattle `mir2rs` output under `src/generated/`, regenerated from `rattle/` with
`snek rs emit`.

The `MockRelay` is a deterministic producer/consumer model for tests. Production
sessions use the published `moq-net` and `moq-tokio` crates with the same catalog,
track, group, and demand contracts.

<!-- proven -->
| Invariant | MIR proves | Tests cover |
| --- | --- | --- |
| Demand and source-bridge fences | `ros_bridge` generated reducer supplies the loop predicate | lazy upload, attach/detach, and mirrored-source filtering |
| Lease rank and epoch fencing | `ros_bridge` generated reducer | rank escalation, E-Stop clear, timeout/release zero twist |
| RIHS01 schema hashing | `ros_schema` generated hash functions | local definitions and catalog registration |
| RTPS/CDR boundary | Rust envelope checks | bounded encode/decode and truncation behavior |

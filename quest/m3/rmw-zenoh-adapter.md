# [M] Native rmw_zenoh local-graph adapter

## Goal

Add a pure-Rust `rmw_zenoh` local-graph adapter (`rs/moq-ros-zenoh`, selectable via `--rmw zenoh` or auto-detected alongside DDS) inside the single `moq-ros` binary so ROS 2 Kilted/Jazzy/Lyrical robots running `rmw_zenoh_cpp` get zero-config MoQ internet access, adaptive hardware video, browser WebCodecs, and CDN fan-out through the exact same `rattle/ros_bridge` + `ros/catalog` + `moq-video` pipeline without running a DDS bridge or browser gateway.

Non-goals: replacing `zenohd` for intra-robot LAN Zenoh routing, or adding C/C++ `rmw_zenoh_cpp` build dependencies.

## Plan

- **Local graph trait unification (`rs/moq-ros/src/graph.rs`):**
  - Factor the local ROS 2 graph edge cleanly behind a small `LocalGraph` trait implemented by both `moq-ros-dds` (RTPS/DDS) and `moq-ros-zenoh` (Zenoh), both feeding raw CDR + QoS + graph events into the single proven `rattle/ros_bridge` state machine.
- **Zenoh ROS 2 wire mapping (`rs/moq-ros-zenoh`):**
  - Speak the standard `rmw_zenoh` key-expression and liveliness-token conventions (`<domain_id>/<topic>/<type>/<rihs01_hash>`, `@ros2_lv/...` liveliness tokens for nodes, publishers, subscribers, services, and actions, plus attachment headers carrying sequence numbers, GIDs, and timestamps).
  - Connect to the local `rmw_zenohd` router (or peer directly on localhost) with zero config; auto-detect whether a local `rmw_zenohd` router is listening when `--rmw auto` is used.
  - Reuse `$AMENT_PREFIX_PATH` schema scanning + `rattle/ros_schema` so RIHS01 hashes match `rmw_zenoh`'s native key-expression hashes directly (enabling even `rmw_zenoh` ↔ MoQ ↔ DDS cross-middleware bridging!).
- **Verification:**
  - Containerized integration test bridging a `rmw_zenoh_cpp` robot graph (`moq-ros up --rmw zenoh`) over `moq-relay` to both a browser (`@moq/ros`) and a DDS operator graph (`moq-ros join --rmw dds`), verifying topics, latched `/tf_static`, Services, and Actions end-to-end.

## Required

- [Pure-Rust RTPS/DDS bridge and zero-config CLI (moq-ros up and join)](/quest/m1/dds-rtps-bridge.md) - establishes the bridge architecture and `LocalGraph` seam

## Related

- [ROS 2 Services and Actions over moq-socket](/quest/m1/services-and-actions.md) - reuses the same Service/Action framing over `rmw_zenoh` liveliness/queryables
- [Head-to-head bufferbloat and fan-out benchmark vs LiveKit and Zenoh](/quest/m3/livekit-benchmark.md) - compares WAN video/telemetry performance against standalone Zenoh

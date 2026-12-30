# [M] Proven sans-IO ROS-over-MoQ bridge core (ros_bridge)

## Goal

Ship `rattle/ros_bridge`: a proven `#![never_panics]` `#![total]` sans-IO Rattle state machine defining the ROS-over-MoQ wire naming contract, bidirectional lazy-demand topic bridging, DDS QoS → MoQ track mapping (including native unlimited-size latched topics and congestion priorities), and exclusive teleop lease / dead-man E-stop arbitration—shared identically by `moq-ros` (Rust) and `@moq/ros` (WASM/JS).

Non-goals: RTPS/UDP sockets or `moq-tokio` session drivers (owned by `/quest/m1/dds-rtps-bridge.md`), video codecs (owned by `/quest/m1/hardware-video-bridge.md`), or `kixel-00` link framing (owned by `/quest/m3/kixel-native-transport.md`).

## Plan

- **Canonical broadcast & track layout (`rattle/ros_bridge/src/paths.rt`):**
  - Robot broadcast root `<prefix>` (e.g. `fleet/bot-42`):
    - `<prefix>/ros` — broadcast containing `catalog` (latched `moq-json` Snapshot of topics, services, actions, cameras, QoS, and RIHS01 schemas) and per-topic tracks `t/<escaped-topic>` (CDR payloads, timed at nanosecond/microsecond ROS stamp or monotonic bridge clock).
    - `<prefix>/cam/<name>.hang` — sibling media broadcasts per camera/video topic (`hang` catalog), keeping high-bitrate video independent of ROS metadata discovery.
    - `<prefix>/.ros/srv/<escaped-service>` and `<prefix>/.ros/act/<escaped-action>` — hidden `.`-prefixed paths for Services and Actions (excluded from casual broadcast listings).
    - `<prefix>/.ros/cmd/<operator-id>` — operator command broadcasts carrying prioritized teleop tracks (e.g. `/cmd_vel`, `/goal_pose`) and lease heartbeats.
  - Validate segment escaping cleanly (no empty segments, no `..`, deterministic reversible mapping for leading `/` ROS topic names, bounded path length).
- **Bidirectional lazy-demand engine (`rattle/ros_bridge/src/demand.rt`):**
  - **Outbound (`moq-ros up`):** Local DDS topic discovery updates the catalog model immediately, but emits `AttachLocalSub` *only* when remote MoQ subscriber demand transitions `0 -> >0`, and emits `DetachLocalSub` when demand returns to `0` (except configured `TRANSIENT_LOCAL` latched topics, which subscribe once to cache the latest value in the track's newest group, and `--ring` flight-recorder topics).
  - **Inbound (`moq-ros join`):** Remote catalog discovery emits `AdvertiseLocalPub` for mirrored topics, but emits `SubscribeRemoteMoq` *only* when a local DDS subscriber attaches (`local_readers: 0 -> >0`), and unsubscribes upstream as soon as local readers drop to `0`—so mirroring `.*` incurs zero WAN traffic until RViz or another node actually subscribes.
  - Enforce loop prevention: track locally originated publications by bridge instance ID so bidirectional bridges never echo a topic back into itself.
- **QoS → MoQ policy mapping (`rattle/ros_bridge/src/qos.rt`):**
  - Map DDS reliability + durability + history + topic class into explicit MoQ track settings:
    - `TRANSIENT_LOCAL` (e.g. `/tf_static`, `/robot_description`, `/map`): stream track, newest group never expires while live, optional `Compression::Deflate` above threshold, arbitrary payload size (no 15 KiB RPC cap).
    - High-priority control (`cmd_vel`, E-stop): priority `120`, datagram track (or stream `max_age = 0` newest-first when >MTU).
    - Transforms (`/tf`): priority `100`, reliable ascending stream track (never frame-dropped by rate throttling).
    - Sensors/telemetry (`/imu`, `/odom`, `/scan`): priority `60`, `BEST_EFFORT` → datagram track (if <=1200 B) or `max_age = 0` descending stream; `RELIABLE` → ascending stream.
    - Heavy point clouds (`/points`): priority `20`, descending stream with `max_age` bound so cameras/control never stall behind LiDAR.
  - Support optional per-topic user policy overrides (allow/deny prefixes, optional `max_rate_hz`, custom `max_age`, forced reliable/datagram).
- **Exclusive teleop lease & dead-man E-stop (`rattle/ros_bridge/src/lease.rt`):**
  - Deterministic caller-clock state machine arbitrating operator control leases (`claim`, `heartbeat`, `release`, `takeover` by rank, `timeout -> Estop`).
  - Guarantees at most one active operator holds control at any instant, and emits a zero-velocity / E-stop action deterministically whenever the lease heartbeat expires or the operator disconnects.
- **Proofs & verification:**
  - Prove `#![never_panics]`, `#![total]`, demand refcount conservation (no orphaned local or remote subscriptions), loop-prevention invariants, and dead-man E-stop safety (expired lease always transitions to stopped before admitting new motion) in Rattle.
  - Verify Rust (`mir2rs`) and WASM (`snek js`) parity under randomized event sequences and OOM-injection tests.

## Required

- [Bootstrap snek/Rattle toolchain, Nix dev shell, workspaces, and CI](/quest/m0/toolchain-and-ci.md) - needs the `snek` workspace and proof runner

## Related

- [Proven Rattle ROS schema parser and RIHS01 hasher (ros_schema)](/quest/m0/ros-schema-and-rihs01.md) - supplies catalog and RIHS01 schema entries managed by the bridge state machine
- [Pure-Rust RTPS/DDS bridge and zero-config CLI (moq-ros up and join)](/quest/m1/dds-rtps-bridge.md) - Rust IO shell driving `ros_bridge`

## Hosts

- linux - Rattle proving requires x86-64 or ARM64 Linux

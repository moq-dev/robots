# [M] Proven sans-IO ROS-over-MoQ bridge core (ros_bridge)

## Goal

Ship `rattle/ros_bridge`: a proven `#![never_panics]` `#![total]` sans-IO Rattle state machine defining the ROS-over-MoQ wire naming contract, bidirectional lazy-demand topic bridging, DDS QoS → MoQ track mapping (including native unlimited-size latched topics and congestion priorities), and exclusive teleop lease / dead-man E-stop arbitration—shared identically by `moq-ros` (Rust) and `@moq/ros` (WASM/JS).

Non-goals: RTPS/UDP sockets or `moq-tokio` session drivers (owned by `/quest/m1/dds-rtps-bridge.md`), video codecs (owned by `/quest/m1/hardware-video-bridge.md`), or `kixel-00` link framing (owned by `/quest/m3/kixel-native-transport.md`).

## Plan

- **Canonical broadcast & track layout (`rattle/ros_bridge/src/paths.rt`):**
  - Robot broadcast root `<prefix>` (e.g. `fleet/bot-42`):
    - `<prefix>/ros` — broadcast containing `catalog` (latched `moq-json` Snapshot of topics, services, actions, cameras, QoS, publish allowlist flags, and RIHS01 schemas), `lease` (latched `moq-json` Snapshot echoing `{ lease_epoch, owner, rank, estop, estop_rank, changed_at, ttl_ms }` for cockpits, agents, and flight recorders), and per-topic tracks `t/<escaped-topic>` (CDR payloads, timed on a shared bridge clock common to `<prefix>/ros` and sibling `<prefix>/cam/*.hang` broadcasts).
    - `<prefix>/cam/<name>.hang` — sibling media broadcasts per camera/video topic (`hang` catalog, sharing the bridge's timeline clock with `<prefix>/ros`), keeping high-bitrate video independent of ROS metadata discovery.
    - `<prefix>/.ros/srv/<escaped-service>`, `<prefix>/.ros/act/<escaped-action>`, and `<prefix>/.ros/pub/<escaped-topic>` — hidden `.`-prefixed paths for Services, Actions, and acknowledged fenced non-teleop topic publishes (excluded from casual broadcast listings).
    - `<prefix>/.ros/cmd/rank-<n>/<operator-id>` (or unranked `<prefix>/.ros/cmd/<operator-id>`, effective rank `0`) — operator command broadcasts whose rank ceiling is enforced by relay `moq-auth` publish-prefix grants (or robot-side allowlist config), carrying a reliable `lease` stream track (claims, heartbeats, latched E-stop) and high-priority `cmd_vel` / command tracks.
  - Validate segment escaping cleanly (no empty segments, no `..`, deterministic reversible mapping for leading `/` ROS topic names, bounded path length).
- **Bidirectional lazy-demand engine (`rattle/ros_bridge/src/demand.rt`):**
  - **Outbound (`moq-ros up`):** Local DDS topic discovery updates the catalog model immediately, but emits `AttachLocalSub` *only* when remote MoQ subscriber demand transitions `0 -> >0`, and emits `DetachLocalSub` when demand returns to `0` (except configured `TRANSIENT_LOCAL` latched topics, which subscribe once to retain active writers' latest samples, and `--ring` flight-recorder topics).
  - **Inbound (`moq-ros join`):** Remote catalog discovery emits `AdvertiseLocalPub` for mirrored topics, but emits `SubscribeRemoteMoq` *only* when a local DDS subscriber attaches (`local_readers: 0 -> >0`), and unsubscribes upstream as soon as local readers drop to `0`—so mirroring `.*` incurs zero WAN traffic until RViz or another node actually subscribes.
  - Enforce loop prevention: track locally originated publications by bridge instance ID so bidirectional bridges never echo a topic back into itself.
- **QoS → MoQ policy mapping (`rattle/ros_bridge/src/qos.rt`):**
  - Map DDS reliability + durability + history + topic class into explicit MoQ track settings:
    - `TRANSIENT_LOCAL` (e.g. `/tf_static`, `/robot_description`, `/map`): stream track where the newest group holds a **multi-frame snapshot of every live DDS writer's retained samples**, keyed by DDS writer GID (bounded by per-writer history depth and hard writer/byte caps; removing a writer's frames when it disappears or supersedes its slot). Because the newest group never expires while live, late joiners receive the full multi-publisher latched state (such as `robot_state_publisher` plus `static_transform_publisher` on `/tf_static`) at arbitrary payload size (no 15 KiB RPC cap), with optional `Compression::Deflate`.
    - Lease control & E-stop (`lease` track): priority `127`, **reliable stream track** (latched newest group so an asserted E-stop cannot be silently dropped on a lossy link and remains in effect until explicitly cleared and acknowledged by the robot's echoed lease status).
    - Teleop velocity setpoints (`cmd_vel`): priority `120`, datagram track (or stream `max_age = 0` newest-first when >MTU), carrying the active `lease_epoch` and dropped whenever E-stop is latched.
    - Transforms (`/tf`): priority `100`, reliable ascending stream track (never frame-dropped by rate throttling).
    - Sensors/telemetry (`/imu`, `/odom`, `/scan`): priority `60`, `BEST_EFFORT` → datagram track (if <=1200 B) or `max_age = 0` descending stream; `RELIABLE` → ascending stream.
    - Heavy point clouds (`/points`): priority `20`, descending stream with `max_age` bound so cameras/control never stall behind LiDAR.
  - Support optional per-topic user policy overrides (allow/deny prefixes, optional `max_rate_hz`, custom `max_age`, forced reliable/datagram).
- **Exclusive teleop lease & dead-man E-stop (`rattle/ros_bridge/src/lease.rt`):**
  - Deterministic caller-clock state machine arbitrating operator control leases (`claim`, `heartbeat`, `estop`, `clear_estop`, `release`, `takeover` by verified rank, `timeout -> Estop`).
  - Increment `lease_epoch` strictly monotonically and update `changed_at` (broadcast `Timescale` timestamp) on every ownership or E-stop state transition (`claim`, `takeover`, `release`, `timeout`, `estop`, `clear_estop`)—never on no-op heartbeats—so paired with MoQ's per-restart Broadcast `Identity`, `lease_epoch` serves as an ABA-proof causal fencing token across human↔agent handovers.
  - Support an optional `expected_lease_epoch` precondition on `claim` and `clear_estop` checked atomically before mutating state (refusing `claim` whenever `current_epoch != expected_lease_epoch`, `estop` is latched, or an active lease of equal/higher rank is held; refusing `clear_estop` whenever `current_epoch != expected_lease_epoch` or `verified_rank < estop_rank`).
  - **Authenticated rank & identity ceiling:** `operator_id` and maximum rank come strictly from the verified publish path prefix granted by `moq-auth` (`rank-<n>/<operator-id>`, defaulting to `0` when unranked) or robot-side allowlist config (and relay-verified metadata once `kixel-00` lands). Any client-supplied rank inside a payload may only *lower* its effective rank, never exceed the verified ceiling.
  - **Rank-protected E-stop & unconditional stop on ownership loss:** record `estop_rank` (the highest verified rank that latched the current E-stop; on a dead-man `timeout -> Estop` or operator disconnect, record `max(existing_estop_rank, expired_owner_rank)` so a lower-rank operator cannot clear an E-stop triggered when a higher-rank operator's link dropped mid-drive) and refuse `clear_estop` from any operator with `verified_rank < estop_rank`. Guarantee at most one active operator holds control at any instant, latch E-stop reliably on the top-priority stream track (ignoring all `cmd_vel` datagrams while latched), and emit a robot-side zero-velocity stop command (`EmitZeroTwist`) on **every** lease deactivation or ownership loss (`release`, `takeover`, `timeout`, `estop`, or operator disconnect) so a dropped datagram or reordered release can never leave a base controller moving.
- **Proofs & verification:**
  - Prove `#![never_panics]`, `#![total]`, demand refcount conservation (no orphaned local or remote subscriptions), multi-writer latched snapshot preservation/eviction bounds, loop-prevention invariants, rank-ceiling enforcement (no client payload can escalate above its granted ceiling), `estop_rank` clear-gate enforcement (including preserving `expired_owner_rank` on dead-man timeout/disconnect so no lower-rank operator can clear a higher-rank E-stop), atomic `expected_lease_epoch` claim and `clear_estop` checks, monotonic `lease_epoch` progression across all ownership/E-stop transitions, unconditional zero-velocity emission on every ownership loss (`release`, `takeover`, `timeout`, `estop`), and dead-man / latched E-stop safety (no motion admitted while E-stop is asserted or lease is expired) in Rattle.
  - Verify Rust (`mir2rs`) and WASM (`snek js`) parity under randomized event sequences and OOM-injection tests.

## Required

- [Bootstrap snek/Rattle toolchain, Nix dev shell, workspaces, and CI](/quest/m0/toolchain-and-ci.md) - needs the `snek` workspace and proof runner

## Related

- [Proven Rattle ROS schema parser and RIHS01 hasher (ros_schema)](/quest/m0/ros-schema-and-rihs01.md) - supplies catalog and RIHS01 schema entries managed by the bridge state machine
- [Pure-Rust RTPS/DDS bridge and zero-config CLI (moq-ros up and join)](/quest/m1/dds-rtps-bridge.md) - Rust IO shell driving `ros_bridge`

## Hosts

- linux - Rattle proving requires x86-64 or ARM64 Linux

# [M] Pure-Rust RTPS/DDS bridge and zero-config CLI (moq-ros up and join)

## Goal

Ship `rs/moq-ros-dds` and the `moq-ros up` / `moq-ros join` subcommands: a single static, distro-agnostic Rust binary that bridges any local ROS 2 DDS graph to MoQ with **zero YAML required**, lazy bidirectional demand, native unlimited-size latched topics, automatic FastDDS localhost SHM detection, and cross-distro Humble ↔ Jazzy CDR interop via RIHS01 hashes.

Non-goals: hardware camera/video encoding (owned by `/quest/m1/hardware-video-bridge.md`), remote `topic echo`/`pub` CLI commands (owned by `/quest/m1/remote-cli.md`), Services/Actions (owned by `/quest/m1/services-and-actions.md`), `rmw_zenoh` (owned by `/quest/m3/rmw-zenoh-adapter.md`), or `rclcpp` bindings.

## Plan

Decided 2026-12-30 with the maintainer (`/quest-plan`):

- **Pure-Rust RTPS/DDS wire bridge (no `rclcpp` / per-distro `.deb` matrix).** ✅ One static binary runs across Humble, Jazzy, Kilted, Lyrical, ARM64 Jetson, and macOS (rejected: native `rclcpp` node; day-one hybrid `rcl` shim).
- **Zero lock-in transport.** ✅ Connects to a local `kixel` daemon (`localhost`) or any standalone `moq-relay` / MoQ CDN over standard `moq-tokio` + `moq-auth` JWTs with no custom daemon IPC.

Implementation guidance:

1. **Pure-Rust RTPS/DDS participant (`rs/moq-ros-dds`):**
   - Build on `rustdds` (MIT/Apache-2.0, pure Rust, supports ROS 2 `rt/` topic naming, SPDP/SEDP discovery, QoS introspection, and raw serialized CDR data readers/writers without compile-time message generation). Respect `ROS_DOMAIN_ID` and `ROS_LOCALHOST_ONLY` / `ROS_AUTOMATIC_DISCOVERY_RANGE`.
   - Resolve schemas by scanning `.msg`/`.srv`/`.action`/`.idl` text files from `$AMENT_PREFIX_PATH` (plus `--msg-path` and DDS XTypes `TypeObject` when advertised by peers) and feeding them into `moq-ros-rattle::ros_schema` (generated at build time from `rattle/ros_schema`; never commit `src/generated/` trees).
   - **FastDDS localhost SHM detector:** inspect SEDP/SPDP locators; when local ROS 2 endpoints are discovered with SHM-only transport and zero UDPv4 unicast locators (or no UDP samples arrive while a local FastDDS participant is active), emit a single clear startup warning instructing the user to set `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` (or switch to `rmw_cyclonedds_cpp` / `rmw_zenoh_cpp`).
2. **Drive `moq-ros-rattle::ros_bridge` over `moq-net` / `moq-tokio`:**
   - **`moq-ros up <url> [--token ...] [--config moq-ros.toml]`:**
     - Publish `<prefix>/ros` with the `catalog` track (`moq-json` Snapshot + DEFLATE) conforming strictly to `schemas/ros-catalog.v1.schema.json` (enforcing `MAX_CATALOG_BYTES = 1 MiB` and `MAX_CATALOG_ENTRIES = 4096`, and verified against `tests/fixtures/ros_catalog/`), and lazy per-topic tracks driven by `moq-net`'s subscriber demand signals—zero DDS subscriptions and zero WAN bytes for unwatched volatile topics.
     - For `TRANSIENT_LOCAL` latched topics (`/tf_static`, `/robot_description`, `/map`), subscribe locally with `TRANSIENT_LOCAL` QoS and write each change as a fresh multi-frame snapshot group containing every live DDS writer's retained samples (keyed by writer GID, with `Compression::Deflate` above 4 KiB). Verify multi-megabyte (>1 MiB) latched payloads and multi-publisher `/tf_static` trees (`robot_state_publisher` + `static_transform_publisher`) transfer whole to late joiners.
     - Follow `<prefix>/.ros/cmd/` operator broadcasts, deriving each operator's identity and max rank strictly from its relay-authorized publish prefix (`rank-<n>/<operator-id>`, or robot-side allowlist config; never trusting self-asserted client ranks). Enforce `rattle/ros_bridge`'s reliable `lease` stream (including atomic `expected_lease_epoch` claim and `clear_estop` checks, latched E-stop with `estop_rank` clear protection, dead-man timeout, and robot-side zero-Twist publication to local DDS on every ownership loss: `release`, `takeover`, `timeout`, `estop`) before republishing `cmd_vel` datagrams into local DDS, and echo active lease + E-stop state on the `<prefix>/ros` `lease` latched snapshot track (`{ lease_epoch, owner, rank, estop, estop_rank, changed_at, ttl_ms }`) so cockpits, agents, and recorders observe acknowledgements.
     - Keep human operator command-broadcast non-motion publishing (`moq-ros topic pub`, `moq-ros foxglove --allow-write` with an authorized `--command-path` grant) zero-YAML by default while failing closed whenever E-stop is latched (and honoring optional `moq-ros.toml` topic allow/deny overrides). The deny-by-default allowlist for acknowledged `<prefix>/.ros/pub/<escaped-topic>` RPC dials lives in `/quest/m1/services-and-actions.md`.
   - **`moq-ros join <url> [--prefix /bot42] [--config moq-ros.toml]`:**
     - Read remote `ros/catalog` with fail-closed peer bounds (`MAX_CATALOG_BYTES = 1 MiB` before JSON parse and `MAX_CATALOG_ENTRIES = 4096` per collection, validated against `schemas/ros-catalog.v1.schema.json`), lazily create local DDS publishers, and only send MoQ `SUBSCRIBE` upstream when a local DDS subscriber (such as RViz or `ros2 topic echo`) actually matches that topic; republish every frame of a `TRANSIENT_LOCAL` snapshot group onto a `TRANSIENT_LOCAL` local publisher so late local subscribers receive the complete multi-writer state.
     - Validate inbound tracks strictly by **RIHS01** type hash (matching Humble ↔ Jazzy effortlessly despite `.msg` comment diffs); log clear diagnostics on true structural mismatches.
   - Optional `moq-ros.toml` supports topic include/exclude prefixes, custom priority/rate overrides, and static QoS overrides without ever being required for the default workflow.
3. **Verification:**
   - In-process mock-relay tests covering bidirectional lazy demand (0 bytes uploaded while unwatched; immediate subscribe/unsubscribe on reader attach/detach), >1 MiB latched topic delivery, multi-publisher `/tf_static` late-joiner completeness (2 independent DDS writers), loop prevention, reliable E-stop survival under simulated datagram loss, rank-escalation rejection (low-privilege operator attempting higher payload rank or clearing a higher-rank E-stop—including after a dead-man timeout—is refused), atomic `expected_lease_epoch` claim and `clear_estop` rejection, robot-side zero-Twist emission on `release`/`takeover`/`timeout`/`estop`, E-stop gating on command-broadcast publishes, and dead-man E-stop timeout.
   - Containerized ROS 2 integration test (`jazzy` publisher ↔ `moq-ros up` ↔ `moq-relay` ↔ `moq-ros join` ↔ `humble` subscriber) verifying cross-distro CDR + `/tf_static` + `/cmd_vel` round-trips.

## Required

- [Harden ros_schema, prune fixtures, and prove cycle-freedom](/quest/m0/ros-schema-hardening.md) - provides the hardened `ros_schema` API and canonical `schemas/ros-catalog.v1.schema.json` contract
- [Clean up ros_bridge path, lease, and policy APIs](/quest/m0/ros-bridge-api-cleanup.md) - provides the cleaned-up single-pass `ros_bridge` path, lease, and QoS APIs
- [Shared build-time Rust bindings for Rattle crates (moq-ros-rattle)](/quest/m0/rust-rattle-bindings.md) - provides `moq-ros-rattle` build-time `mir2rs` bindings so `rs/moq-ros-dds` never commits `src/generated/`

## Related

- [Proven Rattle bidirectional CDR/XCDR codec (ros_cdr)](/quest/m0/ros-cdr-codec.md) - used by `remote-cli.md` and `js-ros-sdk.md` on the same CDR tracks
- [Zero-ROS remote CLI (topic list, echo, pub, hz)](/quest/m1/remote-cli.md) - extends the `moq-ros` CLI built here
- [Hardware video and audio bridge (moq-video and moq-audio)](/quest/m1/hardware-video-bridge.md) - attaches camera/image/audio tracks beside the DDS bridge

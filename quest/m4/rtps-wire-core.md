# [M] Build proven sans-IO RTPS 2.3/DDS protocol core in Rattle (rattle/rtps)

## Goal

Build a formally proven `#![never_panics]` `#![total]` sans-IO RTPS 2.3/DDS protocol crate (`rattle/rtps`) implementing the exact `NoKey` raw-CDR subset required by ROS 2 (`moq-ros up` and `moq-ros join`)—wire submessages, `DATA_FRAG` fragmentation/reassembly, SPDP/SEDP discovery, QoS matching, reliable/best-effort writer/reader state machines, and `SampleIdentity` inline QoS—so `moq-dev/robots` can retire `rustdds` completely and publish `moq-ros-rtps` via `snek`/`mir2rs`.

Non-goals: keyed DDS topics (`TopicKind::WithKey`), DDS Security (S-DDS), DDS XTypes dynamic type discovery, or OS UDP multicast sockets (handled in `/quest/m4/native-dds-and-zenoh-drivers.md`).

## Plan

Decided 2027-01-01 with the maintainer (`/quest-plan` Rattle/snek rewrite):

- **Write a clean, proven sans-IO RTPS 2.3/DDS protocol core (`rattle/rtps`) in native Rattle instead of wrapping `rustdds` or C DDS libraries.** ✅ `moq-ros` uses only `TopicKind::NoKey` raw-CDR passthrough, SPDP/SEDP discovery, `Reliable`/`BestEffort` + `Volatile`/`TransientLocal`, `DATA_FRAG`, and `PID_RELATED_SAMPLE_IDENTITY` for Services/Actions—eliminating `rustdds` (and workarounds like `media_writer.rs`'s 6-second cache-cleaning timer guard) while proving memory/fragment bounds on untrusted LAN packets (rejected: keeping `rustdds`; binding CycloneDDS/FastDDS via C FFI).

Implementation guidance:

1. **RTPS 2.3 wire codec (`rattle/rtps/src/wire.rt`, `pl_cdr.rt`):**
   - Implement bounded encode/decode for the RTPS 2.3 header (`"RTPS"`, version `2.3`, vendor ID, 12-byte `GuidPrefix`) and required submessages: `PAD`, `ACKNACK`, `HEARTBEAT`, `GAP`, `INFO_TS`, `INFO_DST`, `DATA`, `DATA_FRAG`, `NACK_FRAG`, `HEARTBEAT_FRAG`.
   - Implement bounded PL_CDR parameter-list encode/decode for SPDP (`ParticipantBuiltinTopicData`: protocol version, vendor ID, unicast/multicast locators, lease duration, participant GUID, built-in endpoint mask) and SEDP (`SubscriptionBuiltinTopicData` / `PublicationBuiltinTopicData`: topic name, type name, endpoint GUID, `Reliability`, `Durability`, `History`, `ResourceLimits`, `PID_USER_DATA` carrying ROS 2 Iron/Jazzy+ `typehash=RIHS01_...;` metadata — not DDS XTypes `TypeInformation` — and inline QoS related-sample-identity parameters: accept **both** `0x0083` (`PID_RELATED_SAMPLE_IDENTITY`) and legacy `0x800f` used by older Fast DDS releases, and emit **both** on RPC replies matching RustDDS 0.15.1).
   - Enforce strict peer bounds (max submessages per datagram, max PL_CDR parameters, max string/locator counts, max `64 MiB` reassembled payload) and prove panic freedom and termination.
2. **Bounded `DATA_FRAG` fragmentation and reassembly (`rattle/rtps/src/frag.rt`):**
   - Implement deterministic fragmentation of outbound payloads (`<= 64 MiB`) into configurable MTU-safe fragments (`<= 60 KiB` or 1400 B LAN chunks) and bounded inbound fragment reassembly (per-sample and global byte budgets, duplicate/out-of-order fragment bitmap, stale incomplete-sample eviction, fail-closed on inconsistent `sampleSize`/`fragmentSize`).
   - Prove total reassembly byte accounting never exceeds the configured global budget.
3. **Sans-IO SPDP/SEDP discovery and endpoint state machines (`rattle/rtps/src/discovery.rt`, `reliable.rt`):**
   - Track discovered remote participants (with lease-expiry timeouts and FastDDS SHM-only locator detection), discovered remote writers/readers (with ROS 2 QoS compatibility checks), and bridge-marker participant GUIDs for multi-bridge loop prevention.
   - Implement `NoKey` `DataWriter` and `DataReader` state machines supporting `BestEffort`/`Reliable`, `Volatile`/`TransientLocal`, `KeepLast(depth)` / bounded byte-capped history cache (freeing acknowledged volatile samples immediately without RustDDS's 6-second timer), `HEARTBEAT`/`ACKNACK`/`NACK_FRAG`/`GAP` retransmission, explicit `wait_for_acknowledgments` readiness tracking, and `SampleIdentity` propagation for ROS 2 RPC.
   - Output explicit sans-IO actions (`SendUdp { to, bytes }`, `DeliverSample`, `DiscoveryEvent`, `ScheduleTimer`) so the entire state machine is deterministically testable without OS sockets.
4. **Capture-backed verification and proof:**
   - Capture real SPDP, SEDP (confirming `PID_USER_DATA` `typehash=RIHS01_...;` on Jazzy), `DATA`, `DATA_FRAG`, `HEARTBEAT`, `ACKNACK`, and Service `SampleIdentity` datagrams from **three** ROS 2 peers — FastDDS (ROS 2 Jazzy), older FastDDS (ROS 2 Humble, exercising `0x800f`/`0x0083` RPC identity), and CycloneDDS (ROS 2 Humble, exercising 16-byte in-band headers) — under `tests/fixtures/rtps/`, and verify byte-exact decode/re-encode and simulated handshake/loss/reorder/fragment-drop/OOM scenarios in `tests/rtps.{rs,mjs}`.
   - Prove with `snek prove --write --affected rtps` on Linux, publish via `just upload`, update `quest.toml`, and run `nix develop --command just ci --all`.

## Hosts

- linux - required for `snek prove --write`, `just upload`, and ROS 2 FastDDS/CycloneDDS capture verification

## Related

- [Port ros/catalog, command/lease envelopes, DDS naming, and workspace schema resolution to native Rattle](/quest/m4/ros-catalog-and-command-core.md) - shares DDS naming, RIHS01 metadata, and `SampleIdentity` helpers
- [Build native Rattle RTPS/DDS and rmw_zenoh I/O drivers](/quest/m4/native-dds-and-zenoh-drivers.md) - drives `rattle/rtps` over native UDP multicast sockets

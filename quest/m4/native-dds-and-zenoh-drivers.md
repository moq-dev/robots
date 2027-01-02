# [M] Build native Rattle RTPS/DDS and rmw_zenoh I/O drivers

## Goal

Build the native Rattle I/O transport crates `rattle/ros_dds` (driving `rattle/rtps` over native UDP multicast/unicast sockets and `$AMENT_PREFIX_PATH` filesystem discovery) and `rattle/ros_zenoh` (driving `rattle/zenoh_wire` + `rattle/ros_zenoh_core` over native TCP sockets to `rmw_zenohd`), plus a native Rattle `ros_peer` test binary—fully replacing `rs/moq-ros-dds` (`rustdds`) and `rs/moq-ros-zenoh` (`zenoh`, `zenoh-ext`, `hiroz-protocol`) across Linux `x86_64`/`aarch64` and macOS `aarch64-darwin`.

Non-goals: replacing the MoQ relay client or `moq-ros` CLI binary yet (tracked in `/quest/m4/native-moq-media-and-archive-drivers.md` and `/quest/m4/native-moq-ros-binary.md`), or implementing DDS XTypes dynamic type discovery.

## Plan

Decided 2027-01-01 with the maintainer (`/quest-plan` Rattle/snek rewrite):

- **Drive both RTPS/DDS (`rattle/ros_dds`) and `rmw_zenoh` (`rattle/ros_zenoh`) natively over Rattle `std::net` / `std::fs` + hosted `mir2llvm` networking across Linux and macOS, retiring `rustdds` and `zenoh` completely.** ✅ Gives `moq-ros` zero-Rust, zero-C local ROS 2 graph transports with identical Linux and macOS Apple Silicon support (rejected: keeping `rustdds` or `zenoh` via Rust/C FFI; restricting DDS discovery to Linux only).
- **Retire `rustdds 0.15.1`'s `EDEADLK` discovery-thread shutdown race (`#119`) by replacing `rustdds` with `rattle/ros_dds` and deleting `rs/` in `/quest/m4/retire-rust-workspace-and-release-cutover.md` (Decided 2027-01-02, afk, `/quest-afk`).** ✅ `rustdds 0.15.1` exposes no shutdown API and its `"RustDDS discovery thread"` can drop the last `Arc<Mutex<DomainParticipantDisc>>` and self-join during teardown (`rs/moq-ros/tests/up.rs:606`); retiring `rustdds` permanently fixes the root cause without an external `Atostek/RustDDS` report or temporary workaround, and `#119` closes only when `retire-rust-workspace-and-release-cutover.md` removes `rustdds` from the shipped binary (rejected: patching `rustdds` locally; filing an upstream `Atostek/RustDDS` issue).

Implementation guidance:

1. **Native Rattle RTPS/DDS I/O driver (`rattle/ros_dds/`):**
   - Bind shared SPDP multicast discovery sockets (`239.255.0.1:7400 + 250 * domain_id` and IPv6 multicast where enabled) with pre-bind `SO_REUSEADDR` + `SO_REUSEPORT`, `IP_MULTICAST_IF` (supporting loopback-only and specific interface selection), `IP_MULTICAST_LOOP`, and tuned `SO_RCVBUF`/`SO_SNDBUF` via `std::net::UdpSocket`.
   - Enumerate local IPv4/IPv6 interface addresses via `std::os::linux` read-only `NETLINK_ROUTE` `RTM_GETADDR` on Linux and `getifaddrs` parity on macOS to populate SPDP unicast locators.
   - Drive `rattle/rtps` discovery, reliable/best-effort writers/readers, `DATA_FRAG` reassembly, `wait_for_acknowledgments`, and periodic SPDP/HEARTBEAT timers on a non-blocking `epoll`/`kqueue` event loop with zero polling sleeps.
   - Ensure participant teardown cleanly stops sockets and timers without self-joining threads, retiring `rustdds 0.15.1`'s `EDEADLK` shutdown race (`#119`).
   - Implement `$AMENT_PREFIX_PATH` / `--msg-path` `.msg`/`.srv`/`.action`/`.idl` directory scanning via `std::fs` (with symlink-cycle protection) feeding `rattle/ros_catalog::SchemaIndex`.
2. **Native Rattle `rmw_zenoh` I/O driver (`rattle/ros_zenoh/`):**
   - Implement `--rmw auto` router probe (verifying an actual Zenoh `InitAck` handshake rather than merely a TCP accept, matching `rs/moq-ros/src/graph_test.rs`) and non-blocking TCP session loop driving `rattle/zenoh_wire` + `rattle/ros_zenoh_core` against `rmw_zenohd`.
   - Support volatile + `TRANSIENT_LOCAL` topic pub/sub, liveliness discovery, Services, Actions, and allowlisted fenced `.ros/pub` with liveliness subscriber checks.
3. **Policy gate boundary for `#![partial]` I/O drivers/executables (`scripts/policy-check.sh`):**
   - Update `scripts/policy-check.sh` so all pure sans-IO library crates (`ros_schema`, `ros_cdr`, `ros_bridge`, `ros_catalog`, `rtps`, `zenoh_wire`, `ros_zenoh_core`, `ros_mcap`, `ros_bag_core`, `ros_rpc`, `ros_config_media`, `ros_foxglove`, `ros_mcp`) continue strictly requiring `#![total]` + `#![never_panics]` + fail-closed `Allows.antt`, while an explicit allowlist of I/O driver and executable crates (`ros_dds`, `ros_zenoh`, `ros_peer`, and later `ros_moq_io`, `ros_archive_io`, `ros_media_io`, `moq_ros`) allows `#![partial]` for socket/reactor loops while still requiring `#![never_panics]` and fail-closed `Allows.antt`.
4. **Native `ros_peer` and live interop verification:**
   - Port `rs/moq-ros-dds/examples/ros_peer.rs` to a native Rattle executable (`rattle/ros_peer`) used by live test harnesses.
   - Verify live interop on Linux against real ROS 2 Humble (CycloneDDS) and ROS 2 Jazzy (FastDDS UDPv4 + `rmw_zenohd`)—covering volatile topics, multi-MB fragmented `DATA_FRAG` payloads, `TRANSIENT_LOCAL` latched topics, Services, Actions (including mid-goal cancel), FastDDS SHM diagnostic hint, and cross-distro RIHS01 hashes—plus macOS `aarch64-darwin` local loopback SPDP/SEDP discovery tests.
   - Prove library crates on Linux, publish MIR via `just upload`, and verify hosted builds on Linux `x86_64`/`aarch64` and macOS `aarch64-darwin`.

## Waiting

- kixel-ai/rattle: https://github.com/kixel-ai/rattle/issues/255 lands `IP_MULTICAST_IF`/`IPV6_MULTICAST_IF` and safe pre-bind `UdpSocket` reuse/buffer options, `quest/m1/linux-quic-tcp-sockopts-affinity-netlink.md` lands read-only `NETLINK_ROUTE` `RTM_GETADDR`, and https://github.com/kixel-ai/rattle/issues/252 lands macOS `kqueue`/BSD networking primitives
- kixel-ai/snek: https://github.com/kixel-ai/snek/issues/975 lands hosted Linux/macOS UDP multicast sockopts and macOS `getifaddrs`, https://github.com/kixel-ai/snek/issues/955 lands hosted TCP/UDP/event-loop syscalls, https://github.com/kixel-ai/snek/issues/951 lands hosted `sendto`/`recvfrom`/`NETLINK_ROUTE`, and https://github.com/kixel-ai/snek/issues/938 lands hosted `getrandom`/epoll shims

## Hosts

- linux - required for `snek prove --write`, `just upload`, and ROS 2 Humble/Jazzy + `rmw_zenohd` container interop
- macos - verifies hosted `aarch64-darwin` UDP multicast discovery and `getifaddrs`

## Related

- [#119](https://github.com/moq-dev/robots/issues/119) - closed by `/quest/m4/retire-rust-workspace-and-release-cutover.md` once `rs/` and `rustdds 0.15.1` are removed from the shipped `moq-ros` binary

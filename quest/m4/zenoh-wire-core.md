# [M] Build proven sans-IO Zenoh 1.x client and rmw_zenoh protocol core in Rattle

## Goal

Build formally proven `#![never_panics]` `#![total]` sans-IO Rattle crates (`rattle/zenoh_wire` and `rattle/ros_zenoh_core`) replacing `zenoh`, `zenoh-ext`, `hiroz-protocol`, and `xxhash-rust` protocol logic from `rs/moq-ros-zenoh/src/{lib,rpc}.rs`: the minimal Zenoh 1.x TCP client wire protocol needed to talk to a local `rmw_zenohd` router, `rmw_zenoh` liveliness/key-expression/QoS/attachment codecs, and bounded single-active bridge discovery and routing.

Non-goals: implementing a Zenoh router, peer-to-peer scouting, multicast/SHM/QUIC Zenoh transports, or OS TCP socket drivers (handled in `/quest/m4/native-dds-and-zenoh-drivers.md`).

## Plan

Decided 2027-01-01 with the maintainer (`/quest-plan` Rattle/snek rewrite):

- **Implement a minimal proven sans-IO Zenoh 1.x TCP client (`rattle/zenoh_wire`, named to avoid colliding with the existing `tests/zenoh_client.mjs` browser interop helper) plus `rmw_zenoh` protocol core (`rattle/ros_zenoh_core`) directly in native Rattle.** ✅ Retires `zenoh 1.10`, `zenoh-ext`, `hiroz-protocol`, and `xxhash-rust` without introducing a `zenoh-pico` C FFI seam or dropping `rmw_zenoh` support, keeping the wire surface strictly scoped to the local `rmw_zenohd` TCP client subset and publishing cleanly as `moq-ros-zenoh` via `snek`/`mir2rs` (rejected: binding `zenoh-pico` via C FFI; deferring or dropping `rmw_zenoh`).

Implementation guidance:

1. **Minimal Zenoh 1.x TCP client wire & session core (`rattle/zenoh_wire/`):**
   - Implement length-prefixed TCP transport framing (`u16` frame length) and Zenoh 1.x (`z_protocol` v9) wire messages required for a client session to `rmw_zenohd`:
     - Transport handshake & liveness: `InitSyn`, `InitAck`, `OpenSyn`, `OpenAck`, `KeepAlive`, `Close`, `Frame` (fragmentation/reassembly with bounded buffers).
     - Network/routing & declarations: `Declare` (`DeclareKeyExpr`, `UndeclareKeyExpr`, `DeclareSubscriber`, `UndeclareSubscriber`, `DeclareQueryable`, `UndeclareQueryable`, `DeclareToken`, `UndeclareToken`, `DeclareFinal`), `Interest` (liveliness + subscriber/queryable discovery), `Push` (`Put` / `Delete` with `ZBytes` payload and `Attachment` ext), `Request` (`Query` with consolidation/target/parameters/payload/attachment), and `Response` (`Reply` / `ReplyErr`) + `ResponseFinal`.
     - `TRANSIENT_LOCAL` support (`zenoh-ext` `AdvancedPublisher` / `AdvancedSubscriber` protocol): bounded ring cache served via the `rmw_zenoh` history queryable key expression and matching history query on subscribe.
   - Enforce strict frame, key-expression, sequence, and payload bounds (`<= 64 MiB` raw CDR, bounded pending queries/declarations) with proven panic freedom and termination.
2. **`rmw_zenoh` graph, liveliness, and RPC routing core (`rattle/ros_zenoh_core/`):**
   - Replace `hiroz-protocol` (`rs/moq-ros-zenoh/src/lib.rs`) with a proven parser/formatter for `rmw_zenoh` liveliness tokens (`@ros2_lv/<domain>/<zid>/<nid>/<eid>/<kind>/...`, entity kinds `NN`/`MP`/`MS`/`SS`/`SC`, `%`-escaped names, DDS type names, RIHS01 hashes, and QoS profile syntax `::,7:,:,:,,`).
   - Implement `rmw_zenoh` attachment framing matching `rs/moq-ros-zenoh/src/lib.rs:35-48` (`zenoh-ext` `z_serialize`, **not** CDR): exactly **33 bytes** consisting of little-endian `seq_num: i64` (8 B), little-endian `timestamp_ns: i64` (8 B), a single length byte `0x10` (`16`, 1 B), and the 16-byte `rmw_gid_t` (16 B), failing closed on any other length or length-prefix byte != `16`; plus pure-Rattle `xxh3` (`xxh3_128`) for deterministic GID derivation matching `xxhash-rust`.
   - Port `Discovery` (bounded endpoint map with overflow fail-closed flag, bridge-node loop filtering, and `Discovery::route` single-active bridge election for Services and Action `get_result`/`cancel_goal` control routing from `rs/moq-ros-zenoh/src/rpc.rs`) and prove election determinism and loop-freedom invariants.
3. **Capture-backed verification and proof:**
   - Capture real TCP session handshakes, liveliness tokens, pub/sub `Push` frames, `TRANSIENT_LOCAL` history queries, and Service/Action `Query`/`Reply` exchanges against real `zenoh 1.10` / `rmw_zenohd` under `tests/fixtures/zenoh/`.
   - Port all golden unit tests from `rs/moq-ros-zenoh/src/{test,rpc_test}.rs` into `tests/zenoh_wire.{rs,mjs}` and `tests/ros_zenoh_core.{rs,mjs}` (leaving existing `tests/zenoh_client.mjs` untouched for `tests/zenoh_browser.mjs`) plus truncation/corruption/overflow tests.
   - Prove with `snek prove --write --affected zenoh_wire ros_zenoh_core` on Linux, publish via `just upload`, update `quest.toml`, and run `nix develop --command just ci --all`.

## Hosts

- linux - required for `snek prove --write` and `just upload`

## Related

- [Delete legacy .ros/cmd CommandKind::Publish and enforce .ros/pub + Foxglove write guards](/quest/m1/remove-legacy-cmd-publish.md) - adds allowlisted `.ros/pub` liveliness check on `rmw_zenoh`
- [Build native Rattle RTPS/DDS and rmw_zenoh I/O drivers](/quest/m4/native-dds-and-zenoh-drivers.md) - drives `zenoh_wire` + `ros_zenoh_core` over native TCP sockets

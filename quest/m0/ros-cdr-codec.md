# [M] Proven Rattle bidirectional CDR/XCDR codec (ros_cdr)

## Goal

Ship `rattle/ros_cdr`: a proven `#![never_panics]` `#![total]` Rattle crate that transcodes ROS 2 **CDR / XCDR1 & XCDR2** binary payloads to and from **JSON** using `ros_schema`'s canonical AST. Emitted once to Rust (`mir2rs`) and browser WASM (`snek js`), it lets robots transmit compact CDR once on the wire while ROS peers ingest CDR zero-copy and browsers, CLIs, and cloud agents decode typed JSON from the exact same stream.

Non-goals: RTPS packet framing or network transport (owned by `/quest/m1/dds-rtps-bridge.md`), video pixel conversion (owned by `/quest/m1/hardware-video-bridge.md`), or supporting non-ROS proprietary DDS vendor extensions beyond OMG XCDR1/XCDR2 plain/delimited/mutable encodings used by ROS 2.

## Plan

Decided 2026-12-30 with the maintainer (`/quest-plan` after 24h audit):

- **Compiled/handle schema ABI across `ros_schema` → `ros_cdr` → Rust/WASM (never re-parse `.msg` text per CDR frame).** ✅ `ros_cdr` depends on `rattle/ros_schema` directly (`deps = ["ros_schema"]`) and exposes a compiled/cached schema handle (or bounded binary schema descriptor) across `mir2rs` and `snek js` (sharing one zero-copy multi-crate WASM package with `ros_schema` and `ros_bridge`) so 30–100 Hz CDR↔JSON transcoding avoids per-frame parsing, hardcoded test exports, and byte-at-a-time FFI loops (rejected: stringly-typed `_text` per-frame parse-and-transcode wrappers). If a `mir2rs`/`snek js` ABI gap blocks opaque handles beyond `kixel-ai/snek#733` and `kixel-ai/snek#765`, file an upstream issue on `kixel-ai/snek` with a concrete reproducer.

- **Wire format coverage (`rattle/ros_cdr/src/cdr.rt`):**
  - Parse and emit the 4-byte RTPS encapsulation header (`CDR_BE = 0x0000`, `CDR_LE = 0x0001`, `PL_CDR_BE = 0x0002`, `PL_CDR_LE = 0x0003`, `CDR2_BE = 0x0006`, `CDR2_LE = 0x0007`, `D_CDR2_BE = 0x0008`, `D_CDR2_LE = 0x0009`, plus option bytes) with default emission in `CDR_LE` (`0x00 0x01 0x00 0x00`), matching FastDDS, CycloneDDS, and `rmw_zenoh`.
  - Implement exact CDR alignment rules (1/2/4/8-byte alignment relative to payload start after the 4-byte encapsulation header; 4-byte max alignment for XCDR2 where specified), null-terminated UTF-8 strings (`u32` length including NUL), fixed arrays, length-prefixed sequences, nested structs, and empty-struct dummy-byte rule (`u8 = 0` for ROS 2 empty messages like `std_msgs/Empty`).
  - Handle binary byte arrays (`uint8[]` / `octet[]`, e.g. `PointCloud2.data`, `Image.data`, `OccupancyGrid.data`) cleanly: support both base64 JSON encoding for inspection and a zero-copy slice/offset metadata mode so large point-cloud/map buffers are extracted without base64 bloat.
  - Reject `NaN`/`±Inf` policy cleanly on JSON output (explicit configurable `null` or strict reject, never emitting invalid JSON) and preserve exact `i64`/`u64` integer values cleanly across JS WASM boundaries.
- **Bounds & OOM safety:**
  - Enforce hard decode/encode budgets (max payload bytes, max sequence length, max output JSON bytes, max nesting depth) with fail-closed `specs/Allows.antt` (`("", no_more)` default, explicit `fallible_allocations`) so truncated, misaligned, or length-bomb CDR frames from untrusted peers never panic or abort on OOM.
- **Proofs & verification:**
  - Prove `#![never_panics]`, `#![total]`, alignment/offset monotonicity, bounded output growth, and `cdr_to_json` / `json_to_cdr` round-trip equivalence on canonical messages in Rattle.
  - Differential-test against official ROS 2 CDR byte captures from `rclcpp` (`Twist`, `Imu`, `LaserScan`, `Odometry`, `TFMessage`, `PointCloud2`, `OccupancyGrid`, `Empty`, nested arrays/strings, big-endian + little-endian).
  - Run Rust (`mir2rs`) ↔ browser WASM (`snek js`) parity, byte-mutation/truncation fuzzing, and OOM-injection tests.

## Required

- [Harden ros_schema, prune fixtures, and prove cycle-freedom](/quest/m0/ros-schema-hardening.md) - provides the hardened `ros_schema` AST and cleaned-up `snek` layout consumed by `ros_cdr`

## Related

- [Shared build-time Rust bindings for Rattle crates (moq-ros-rattle)](/quest/m0/rust-rattle-bindings.md) - exposes `ros_cdr` to Rust workspace crates without committing generated `mir.rs` (wire `ros_cdr` into `moq-ros-rattle` here if it already exists on `main`, or in `rust-rattle-bindings.md` otherwise)
- [Zero-ROS remote CLI (topic list, echo, pub, hz)](/quest/m1/remote-cli.md) - first Rust consumer decoding live CDR tracks to JSON
- [TypeScript and WASM SDK (@moq/ros)](/quest/m2/js-ros-sdk.md) - first browser consumer decoding live CDR tracks via `snek js`

## Hosts

- linux - Rattle proving requires x86-64 or ARM64 Linux

# [M] Replace RSC\x01 with flat-indexed RSC\x02 compiled schema handle and push ros_cdr to physics limits

## Goal

Eliminate per-frame schema deserialization, heap allocation, and WASM boundary schema copying in `rattle/ros_schema`, `rattle/ros_cdr`, `rs/moq-ros-rattle`, and `js/ros` by replacing the pre-`v0.1.0` `RSC\x01` binary descriptor with a compact flat-indexed table (`RSC\x02`) and persistent compiled handles on both Rust and browser WASM, then optimize `ros_cdr` encode/decode/base64 and `ros_schema` cycle verification against measured memory-bandwidth and cycle-per-byte ceilings using `swole` benchmarks while preserving every proven MIR invariant (`#![total]`, `#![never_panics]`, fallible allocations, exact `CdrError` codes, and Rust↔WASM parity).

Non-goals: preserving backward compatibility with the internal pre-`v0.1.0` `RSC\x01` byte format, relaxing RFC 8259 JSON or XCDR1/XCDR2 validation rules, introducing `unsafe` into `.rt` sources, or adding parallel hand-written Rust/TS CDR codecs outside `rattle/`.

## Plan

Decided 2027-01-02 with the maintainer (`/quest-plan` root causes and physics limits):

- **Replace `RSC\x01` in place with a flat-indexed `RSC\x02` table plus a persistent compiled handle in Rattle/Rust and browser WASM, with no compat shim.** ✅ Eliminates ~7 heap `String` allocations per field, per-frame `canonical_decimal` `.parse::<usize>()` / `valid_identifier` re-validation (`rattle/ros_schema/src/descriptor.rt`), per-field binary-search `resolve()` (`rattle/ros_cdr/src/schema.rt`), and per-frame schema byte copying across the WASM boundary (`js/ros/src/core.ts`), accelerating Rust, browser WASM, and `m4`'s native Rattle binary permanently (rejected: keeping stateless `&[u8]` exports that copy schema bytes into WASM on every call; preserving `RSC\x01` alongside `RSC\x02`).

Implementation guidance:

1. **Freeze a `swole` benchmark harness and compute hardware ceilings first (`benches/`):**
   - Benchmark CDR1 + XCDR2 decode/encode (`numbers`, `base64`, `metadata` / `with_blobs`) across representative ROS messages: `geometry_msgs/msg/Twist` (52 B), `sensor_msgs/msg/Imu` (~300 B), `nav_msgs/msg/Odometry` (~720 B), `sensor_msgs/msg/PointCloud2` (32 KiB), and `nav_msgs/msg/OccupancyGrid` (10 MiB), plus WASM decode/encode and `Teleop.send` in `js/ros`.
   - Record raw payload/JSON bytes touched per frame, DRAM/L1 bandwidth ceilings, and cycles/byte before editing, and keep only verified gains (≥ 5 alternating A/B pairs under `quest gate` via `swole`, plus wall-clock `swole bench`).
2. **Flat-indexed `RSC\x02` compiled table + persistent compiled handle (`rattle/ros_schema`, `rattle/ros_cdr`, `rs/moq-ros-rattle`, `js/ros`):**
   - Design `RSC\x02` so schema setup (`compile_schema_text` and the `TypeDescription` compiler) validates all names, bounds, uniqueness, and acyclicity **once** and lowers the message graph into a dense, flat-indexed table: contiguous `struct` records with `(field_start, field_len)`, contiguous `field` records with pre-resolved primitive/struct index (`u16`), `Shape`, `capacity`, `string_capacity`, pre-escaped JSON key slices (stored once in a string pool), and pre-sorted `(key_slice, field_index)` lookup indices for out-of-order JSON objects.
   - Expose a compiled handle (`CompiledSchema` inside Rattle / `rs/moq-ros-rattle`, and a bounded handle table or retained WASM allocation in `js/ros/src/core.ts` with explicit/GC teardown) so per-frame `decode*` and `encode*` perform **zero** descriptor deserialization, **zero** `String` or `Vec<Field>` allocations, **zero** `canonical_decimal` / `valid_identifier` re-checks, and **zero** WASM schema-byte copies per call.
   - Keep `compile_schema_text` / handle construction strictly bounded and fail-closed (`InvalidSchema`, `PayloadTooLarge`, `OutOfMemory`) with explicit MIR proofs on table indexing bounds and acyclicity.
3. **Eliminate codec allocation and loop bottlenecks (`rattle/ros_cdr`, `rattle/ros_schema`, `js/ros`):**
   - Pre-size output `Vec<u8>` buffers in `decode.rt` and `encode.rt` from the input frame/JSON length (bounded by `MAX_PAYLOAD_BYTES` / `MAX_JSON_BYTES` and fallible `try_reserve`) to eliminate repeated growth reallocations and copies.
   - Fuse CDR alignment padding + scalar write in `wire.rt` (`write` currently calls `append` twice per scalar) and fast-path contiguous little-endian numeric arrays/sequences where alignment matches wire layout.
   - Optimize `base64.rt`: replace per-3-byte `try_extend_from_copies` and per-character `ascii()` escape probing with chunked unescaped-run scanning and bulk output staging (pre-checked once against output cap), measuring cycles/byte before and after.
   - Replace `rattle/ros_schema/src/rihs01.rt:104-166`'s `O(V^3 · F)` topological rank check and `O(V^2)` duplicate checks with `O(V + E)` iterative Kahn/DFS rank verification while keeping the zero-heap MIR acyclicity proof in `proofs/Lib.antt`.
   - **Proven zero-JSON fast paths inside `rattle/ros_cdr` (strictly preserving the Rattle-only CDR core boundary — never hand-writing parallel Rust/TS codecs):**
     - Export a proven fixed-layout `encode_twist_cdr` (taking the 6 `f64` fields directly) from `rattle/ros_cdr` through both `rs/moq-ros-rattle` and `@moq/ros` WASM so `js/ros/src/teleop.ts` (and `examples/bench_operator.rs`) skips JSON formatting/parsing completely, and avoid `Array.from` TypedArray boxing in `toJson`.
     - Export proven zero-JSON CDR helpers from `rattle/ros_cdr` for the hot media and action-result paths: (a) bounded CDR header extraction for `sensor_msgs/msg/{Image,CompressedImage}`, `foxglove_msgs/msg/{CompressedVideo,RawAudio}`, and `ffmpeg_image_transport_msgs/msg/FFMPEGPacket` returning typed header fields + payload byte spans without allocating JSON, (b) direct `foxglove_msgs/msg/CompressedVideo` CDR1 encoding from `(sec, nanosec, frame_id, format, payload)` without JSON, and (c) schema-aware `GetResult_Response` unwrap/wrap (`int8 status` + `Result`) that slices raw CDR **only** when the removed prefix offset is a multiple of the `Result` schema's maximum alignment across all nested fields (otherwise re-packing CDR alignment directly inside `rattle/ros_cdr` with zero JSON round-trip, verified on `uint16; string` and `int32; float64` layouts in Rust and WASM). Wire the `ActionResultCodec` callers (`rs/moq-ros/src/rpc/dispatch.rs`, `proxy.rs`) to this proven export.
4. **Prove, publish MIR, and verify:**
   - Regenerate and prove MIR on Linux (`snek prove --write --affected ros_schema ros_cdr`), update `rattle/ros_schema/README.md` and `rattle/ros_cdr/README.md` `<!-- proven -->` tables accurately, publish via `just upload`, verify all OOM/mutation/truncation/Jazzy/XCDR2 and Rust↔WASM parity tests (`just test-crate ros_schema`, `just test-crate ros_cdr`, `just test-js-ros`), and run `nix develop --command just ci`.

## Hosts

- linux - required for `snek prove --write`, `just upload`, and Linux `swole` profiling

## Required

- [Compile REP-2011 TypeDescription and IDL directly in Rattle, retiring Rust/TS .msg reconstructors](/quest/m0/rattle-type-description-and-idl.md) - adds the second compiler that must emit `RSC\x02`

## Related

- [First release registry, environment, and post-tag verification](/quest/m2/first-release-setup.md) - clean pre-`v0.1.0` `RSC\x01` -> `RSC\x02` cutover
- [Switch camera pixel conversion to kodecs and eliminate JPEG/RGB/JSON hot-path overhead](/quest/m1/camera-pipeline-kodecs-and-zero-copy.md) - shares ROS media CDR decoding and benefits from zero-alloc compiled handles
- [Port ros/catalog, command/lease envelopes, DDS naming, and workspace schema resolution to native Rattle](/quest/m4/ros-catalog-and-command-core.md) - builds on `ros_schema` and `ros_cdr`
- [Eliminate browser cockpit layout thrash and SDK main-thread buffer/hashing overhead](/quest/m2/cockpit-and-sdk-render-hotpath.md) - companion browser frame-time optimization

# ROS catalog, command and lease core

Both Rust and the browser call the same Rattle entry points before using
a catalog, command or lease. The catalog grammar follows
[ros-catalog.v1](../../schemas/ros-catalog.v1.schema.json). It checks decoded
member names and tracks required and duplicate keys in a bit mask per
object. It reuses one UTF-8 buffer for keys and strings. The host projects
accepted JSON onto its own structs. On output, the Rust bridge writes its
compact projection into a bounded buffer and gates the bytes with
`catalog_status`. `encode_catalog` also compacts a formatted projection.

[Commands](../../schemas/ros-command.v1.schema.json) are closed. Motion
travels separately as a 16-byte little-endian header (`lease_epoch` and
non-zero `grant_id`) followed by encapsulated CDR.
[Lease snapshots](../../schemas/ros-lease.v1.schema.json) allow extensions.
The last value of a repeated lease key wins. Live Rust readers check
the announced frame size against 64 KiB before buffering it. The SDK
allows 4 KiB and bag export allows 1 MiB. These are transport budgets.
The host supplies the authenticated path and wall clock. The core calls
[ros_bridge](../ros_bridge/README.md) for lease transitions.

For workspace lookup, enumerate files and apply prefix overlays on the
host. Submit the selected records in type name order with `index_source`,
which normalizes `.idl` via `ros_schema::ast::idl_as_msg` and precomputes
each record's direct dependencies via `ros_schema` (`msg_dependencies_text`,
and `.srv`/`.action` part dependency helpers dispatched by file extension). An IDL file without a matching struct can be
skipped. Discard the index on any other error. `references_for_deps`,
`references_for`, and `file_references` walk precomputed dependencies,
reject cycles and emit each reachable definition after its dependencies.
The schema compiler handles missing dependencies. In normalized text
`idl::char` preserves IDL type 13 through references and catalog
reconstruction. Plain `char` remains the .msg alias for uint8 (type 3).

<!-- proven -->
| Claim | Evidence |
| --- | --- |
| All paths terminate without panic on Rattle MIR. Vector and string growth is fallible. | **Proven** by `total`, `never_panics`, the allowance list and the recursion and loop measures in `proofs/Invariants.antt`. |
| Accepted catalog, command and lease inputs fit 1 MiB. A present command grant is positive, and `claim`, `takeover`, `heartbeat`, and `release` require one. | **Proven** by `catalog_status`, `decode_catalog`, `decode_command` and `decode_lease`. |
| A successful catalog string read leaves at most 4,096 bytes in scratch. A list returns a count within its supplied limit. Parsed unsigned values fit the supplied maximum. | **Proven** by `read_text`, `list`, `unsigned` and `number`. Which limits apply to each field is **tested**. |
| Encoded catalogs and reference text fit 1 MiB. Encoded snapshots fit 4 KiB. A motion frame admitted for decoding is 21 to 65,552 bytes with a positive `grant_id`. Encoding adds exactly sixteen bytes and requires a positive `grant_id`. Heartbeats and releases whose path rank differs from `owner_rank` leave the lease unchanged and emit no stop. | **Proven** by `encode_catalog`, `references_for_deps`, `references_for`, `encode_lease`, `decode_motion`, `encode_motion` and `apply`. |
| A warning requires a local observation with zero samples and no previous warning. Matched inline identities are both 24 bytes. Cyclone header extraction needs 20 bytes through 4 MiB. Stripping removes 16 bytes and encapsulation stays within 4 MiB. | **Proven** by `warn`, `matches_reply`, `request_header`, `strip_header` and `encapsulate`. |
| JSON acceptance, field values, byte order, DDS naming, header contents, dependency order, cycle refusal and allocation failure handling agree across targets. | **Tested** in [Rust](../../tests/ros_catalog.rs) and [WASM](../../tests/ros_catalog.mjs), with forced allocation failures in Rust. Schema equivalence, peak allocator usage and code generation are outside the proofs. |
<!-- /proven -->

The compact catalog and stop frame were emitted from the existing catalog
fixture and epoch `0x0102030405060708` with grant `0x090a0b0c0d0e0f10`.
The lease cases were checked with the Rust and SDK readers.
Both targets replay these fixtures, the command corpus and the Jazzy
Twist capture. The Rust test writes per-mutation decisions for WASM to
compare in the same run.

# [M] Move REP-2011 TypeDescriptions out of ros/catalog onto content-addressed schema tracks

## Goal

Split REP-2011 `TypeDescription` JSON definitions out of the `ros/catalog` snapshot onto listed, content-addressed `schema/<RIHS01>` tracks on the `<prefix>/ros` broadcast before `v0.1.0`, preventing normal 100+-topic ROS graphs from hitting the 1 MiB `ros/catalog` cap and withholding Services/Actions, stopping unchanged type trees from being retransmitted on every ROS graph change, and enabling cross-robot `RIHS01` schema caching across Rust and `@moq/ros` while keeping a graceful size-cap fallback for extreme 390+-node graphs.

Non-goals: moving ROS topics off `<prefix>/ros` onto per-topic broadcasts (topics remain `t/<escaped>` tracks in `<prefix>/ros`), consolidating cameras/audio into `<prefix>/ros` (handled in `/quest/m1/single-broadcast-media-catalog-tracks.md`), or adding DDS XTypes dynamic type discovery.

## Plan

Decided 2027-01-02 with the maintainer (`/quest-plan` MoQ audit):

- **Keep ROS topics as tracks in `<prefix>/ros` and move REP-2011 `TypeDescription` trees out of `ros/catalog` onto listed content-addressed `schema/<RIHS01>` tracks, gating `v0.1.0`.** ✅ Keeps `ros/catalog` at a few kilobytes on typical 150-topic Nav2/MoveIt graphs without dropping Services and Actions, avoids re-sending every schema on every graph update, lets clients cache compiled schemas globally by `RIHS01` hash across robots, and keeps `moq-ros record` (`moq_archive::Producer`) self-contained automatically because `schema/<RIHS01>` tracks are listed on `<prefix>/ros` while live viewers pull only hashes missing from their cache (rejected: keeping `TypeDescription` inline in `ros/catalog`; moving topics to per-topic broadcasts behind `origin.claim("t")`; deferring the schema split past `v0.1.0`).

Implementation guidance:

1. **Path & schema contract (`rattle/ros_bridge/src/paths.rt`, `schemas/ros-catalog.v1.schema.json`, `schemas/ros-type.v1.schema.json`):**
   - Add `SCHEMA_TRACK_PREFIX = "schema"` and a proven `schema_track_name(hash: &[u8]) -> String` helper in `rattle/ros_bridge/src/paths.rt` validating canonical `RIHS01_<64 lowercase hex>` hashes and producing `schema/<RIHS01>` (bounded, navigation/control-free).
   - Remove the inline `types` array (and `#/$defs/{type,definition,description,field,field_type}`) from `schemas/ros-catalog.v1.schema.json` — every `topic`, `service`, and `action` entry already carries its `type_name` and `type_hash` (`request_hash`/`response_hash`, `goal_hash`/`result_hash`/`feedback_hash`).
   - Extract the single-type document (`{ version: 1, type_name, type_hash, definition }`, bounded to `MAX_SCHEMA_BYTES = 256 KiB` and existing `512`-field / `512`-referenced-description caps) into `schemas/ros-type.v1.schema.json` with golden valid/invalid fixtures under `tests/fixtures/ros_type/`.
   - Update `rattle/ros_catalog` (if landed via `/quest/m4/ros-catalog-and-command-core.md`), `rs/moq-ros-dds`, and `js/ros` to validate both schemas through the shared proven Rattle core (`rattle/ros_schema` / `rattle/ros_catalog`) with Rust↔WASM parity tests.
2. **Publisher (`rs/moq-ros/src/lib.rs`):**
   - For every unique `RIHS01` hash referenced by a live topic, service, or action in `run_up`, publish one **listed** track `schema/<RIHS01>` on `<prefix>/ros` (`Compression::Deflate`, `max_age = None`, single immutable group written once and closed cleanly with `group.finish_at(...)`). Keep already-published `schema/<RIHS01>` tracks immutable for the lifetime of the broadcast so late joiners, `moq-ros record`, and `moq-ros export` always resolve every referenced hash.
   - Simplify `fit_rpc_catalog` (`rs/moq-ros/src/lib.rs`) rather than deleting the size guard: remove its `document.types` rebuild loop, and keep the fail-safe fallback that withholds `rcl_interfaces/srv/*` parameter services first (with a warning) and then remaining RPCs if an extreme graph (e.g. 390+ nodes / ~2,700+ services without types) still exceeds `MAX_CATALOG_BYTES` (1 MiB) or `4096` entries, so `publish_catalog` never aborts `run_up` or drops topics and teleop.
3. **Consumers (`rs/moq-ros/src/{lib,cli/mod,foxglove,mcp,rpc/codec,bag/export}.rs`, `js/ros/src/{robot,topic,rpc,message}.ts`):**
   - Add a shared bounded `SchemaStore` / cache keyed by `RIHS01` hash (shared across topics/services/actions and reusable across robots within a process/browser session).
   - When a consumer needs to decode/encode a topic, service, or action whose `RIHS01` is not in cache (or not resolved from local `$AMENT_PREFIX_PATH` in `join`), subscribe once to `broadcast.track("schema/<RIHS01>")` (bounded to `MAX_SCHEMA_BYTES`), validate against `schemas/ros-type.v1.schema.json`, verify the computed RIHS01 hash via proven `rattle/ros_schema` matches the track name and catalog hash (failing closed on mismatch!), compile once, and cache.
   - Ensure `moq-ros replay`, `moq-ros export` (MCAP), `foxglove`, `mcp`, `cli`, and `@moq/ros` resolve schemas identically from both live and archived `<prefix>/ros` broadcasts.
4. **Verification:**
   - Regenerate and publish affected `rattle/*/mir/` directories (`snek prove --write --affected` + `just upload`).
   - Add regression tests for: a large synthetic ROS graph (>150 topics + services + actions whose combined `TypeDescription`s exceed 1 MiB) publishing all topics, services, and actions without truncation; an extreme type-free graph (>2,700 services) exceeding 1 MiB degrading cleanly via `fit_rpc_catalog` (withholding parameter services first and keeping topics + teleop alive instead of aborting `run_up`); RIHS01 tampering on `schema/<RIHS01>` failing closed in both Rust and WASM; cache hit avoiding duplicate MoQ track subscriptions for shared types (e.g. multiple `std_msgs/msg/String` topics); and full `record` → `replay` → `export` (MCAP) round-trip resolving schemas from the archive.
   - Run `nix develop --command just ci --all`.

## Hosts

- linux - required for `snek prove --write` and `just upload`

## Required

- [Compile REP-2011 TypeDescription and IDL directly in Rattle, retiring Rust/TS .msg reconstructors](/quest/m0/rattle-type-description-and-idl.md) - provides single proven Rattle `TypeDescription` compilation and RIHS01 verification for `schema/<RIHS01>` consumers

## Related

- [Consolidate robot cameras and audio into the single ros broadcast as named Hang catalog tracks](/quest/m1/single-broadcast-media-catalog-tracks.md) - co-updates `schemas/ros-catalog.v1.schema.json` before `v0.1.0`

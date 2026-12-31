# [M] TypeScript and WASM SDK (@moq/ros)

## Goal

Ship `js/ros` (`@moq/ros`): a TypeScript + WebAssembly SDK built on `@moq/net` and the proven `snek js` WASM builds of `rattle/ros_schema`, `rattle/ros_cdr`, and `rattle/ros_bridge`, enabling browsers, Node, Bun, and Deno clients to discover ROS 2 robots, decode live wire CDR tracks into typed JS objects with zero robot JSON CPU overhead, publish prioritized teleop commands with lease heartbeats, and call ROS 2 Services and Actions with `AbortSignal` cancellation.

Non-goals: UI components or `<moq-ros>` web cockpit (owned by `/quest/m2/web-cockpit.md`), Foxglove WebSocket bridging (owned by `/quest/m3/foxglove-bridge.md`), or hand-written TypeScript CDR/schema parsers (all schema/CDR logic comes strictly from `rattle/`).

## Plan

- **WASM core integration:**
  - Bundle `snek js` outputs for `ros_schema`, `ros_cdr`, and `ros_bridge` behind clean, ergonomic TypeScript handles with explicit `.close()` cleanup and reactive signals (`@moq/signals`).
  - Zero duplicate codec logic in TypeScript: all RIHS01 validation, JSON Schema lookup, CDR ↔ JSON transcoding, and path escaping delegate to the proven WASM core. Validate peer-controlled `ros/catalog` JSON against `schemas/ros-catalog.v1.schema.json` and `tests/fixtures/ros_catalog/`, enforcing `MAX_CATALOG_BYTES = 1 MiB` before `JSON.parse` and `MAX_CATALOG_ENTRIES = 4096` per collection so Rust and TypeScript cannot diverge or exhaust memory on hostile catalogs.
- **High-level API (`js/ros/src/`):**
  - `Robot.connect({ url, connection?, token? })`: borrows an existing `Moq.Connection` (never mutating caller lifecycle) or manages its own; follows `<prefix>/ros` `catalog` and `lease` live snapshot updates (exposing reactive `catalog` and `lease` signals carrying `{ lease_epoch, owner, rank, estop, estop_rank, changed_at, ttl_ms }` for cockpits and teleop) and discovers sibling `.hang` camera broadcasts.
  - `robot.subscribe(topic, { maxDelay?, rawBytes?, fromTime? })`: async iterable / reactive signal yielding `{ stamp, value, raw? }` decoded directly from compact CDR (plus zero-copy `Uint8Array` views for binary fields like `PointCloud2.data` / `OccupancyGrid.data`), supporting `Start::Time` rewind into robot RAM `max_age` buffers or `moq-archive` URLs.
  - `robot.teleop({ commandPath, maxRank?, expectedLeaseEpoch? })`: publishes lease claims (with optional atomic `expected_lease_epoch`), heartbeats, and latched E-stop/clear transitions onto the reliable top-priority `lease` stream track under the caller's authorized command broadcast path (e.g. `<prefix>/.ros/cmd/rank-<n>/<operator>`), and streams `cmd_vel` commands (JSON → CDR via WASM, tagged with the confirmed `lease_epoch` from the echoed `lease` signal) on datagrams with deterministic `@moq/clock` heartbeats and clean dead-man release on `.close()`. Optional `maxRank` can only lower the client's effective rank below its token's verified path rank, never escalate it.
  - `robot.callService(name, request, { signal?, timeoutMs?, expectedLeaseEpoch? })` and `robot.sendAction(name, goal, { onFeedback, signal?, expectedLeaseEpoch? })`: browser `moq-socket` client over `@moq/net` tracks, automatically populating the mandatory `{ expected_broadcast_identity, expected_lease_epoch }` causal fence from the live `lease` signal (unless overridden) and mapping `AbortSignal` directly to stream reset / Action cancellation.
  - `discoverFleet(connection, prefix)`: announcement-driven live roster of online/offline robots under a prefix (`ANNOUNCE`/`SYNCED`).
- **Verification:**
  - Cross-language parity gate asserting identical CDR ↔ JSON results between Rust `mir2rs` and browser WASM `snek js` across golden ROS 2 fixtures and random byte-mutation fuzz cases.
  - Live integration test (`bun test` + real `moq-relay` + `moq-ros up`) covering catalog discovery, CDR subscribe, teleop command delivery, Service call, and Action feedback + `AbortSignal` cancellation.
  - Deterministic `@moq/clock` unit tests for teleop lease heartbeats and disconnect cleanup (no raw wall-clock timers).

## Required

- [Proven Rattle bidirectional CDR/XCDR codec (ros_cdr)](/quest/m0/ros-cdr-codec.md) - compiled to WASM via `snek js` for browser CDR decoding/encoding
- [Pure-Rust RTPS/DDS bridge and zero-config CLI (moq-ros up and join)](/quest/m1/dds-rtps-bridge.md) - live peer for integration testing `ros/catalog` and topic tracks
- [ROS 2 Services and Actions over moq-socket](/quest/m1/services-and-actions.md) - finalizes the Service/Action wire framing consumed by the browser client

## Related

- [Harden ros_schema, prune fixtures, and prove cycle-freedom](/quest/m0/ros-schema-hardening.md) - owns `schemas/ros-catalog.v1.schema.json` and `tests/fixtures/ros_catalog/`
- [Clean up ros_bridge path, lease, and policy APIs](/quest/m0/ros-bridge-api-cleanup.md) - provides the cleaned-up `ros_bridge` WASM path and lease bindings
- [Instant embeddable web cockpit (moq-ros element)](/quest/m2/web-cockpit.md) - builds the UI layer on top of `@moq/ros`

# [S] Slim ros/catalog media entries and fail closed on unsupported depth images

## Goal

Make each broadcast's `.hang` catalog the single source of truth for media codec, dimensions, renditions, audio parameters, and `ros.frame_id`; slim `ros/catalog` `cameras` and `audio` entries to honest routing descriptors; and close and remove unbridgeable image topics (such as `16UC1`/`32FC1` depth images) on first `MediaError::Unsupported` so `moq-ros join` never hangs and clients never read fabricated defaults.

Non-goals: adding depth-image colourization/encoding support, or changing non-media sections of `ros/catalog` (`types`, `topics`, `services`, `actions`, `qos_profiles`).

## Plan

Decided 2026-12-31 with the maintainer (`/quest-import` triage of `#27`):

- **Slim `ros/catalog` media entries to discovery/routing descriptors, carry `frame_id` in the `.hang` catalog `ros` extension section, and close/remove unsupported media routes on first `MediaError::Unsupported`.** Makes each broadcast's `.hang` `catalog.json` the single authoritative source before `/quest/m2/js-ros-sdk.md` binds; eliminates fabricated unwatched defaults (`"h264"`, `48_000` Hz, `2` channels), `MediaProbe` dual-catalog sync churn, and the `ros/catalog` `frame_id` race on first frames; makes standalone `.hang` archives self-describing; and unblocks `moq-ros join` on unsupported depth encodings (rejected: keeping optional codec/dimensions/audio fields in `ros/catalog` with an `unsupported` flag).

Implementation guidance:

1. **Slim `schemas/ros-catalog.v1.schema.json`, `tests/fixtures/ros_catalog/valid.json`, and `rs/moq-ros-dds/src/catalog.rs`:**
   - Reduce `$defs.camera` (`CatalogCamera`) and `$defs.audio` (`CatalogAudio`) to routing descriptors only: required `name` and `track`, plus optional `source_kind` and `source`.
   - Remove duplicated encoding/metadata fields from `ros/catalog`: `codec`, `width`, `height`, `dependentRequired`, `renditions`, and `frame_id` from `camera`; `codec`, `sample_rate`, `channels`, and `priority` from `audio` (along with their Rust struct fields, validation branches, and `camera_dimensions_come_in_pairs` unit test).
   - Keep `version: 1` (breaking pre-release `ros/catalog` camera/audio wire entries intentionally before the first release in `/quest/m2/release-packaging.md`), `additionalProperties: false`, `#[serde(deny_unknown_fields)]`, and existing byte/entry/text bounds (`MAX_CATALOG_BYTES`, `MAX_CATALOG_ENTRIES`, `MAX_CATALOG_TEXT`). Update `tests/fixtures/ros_catalog/valid.json` and golden schema parity tests.
2. **Publish `ros.frame_id` in each `.hang` catalog's `ros` extension section (`rs/moq-ros/src/lib.rs`, `rs/moq-ros/src/media.rs`):**
   - Use `moq_mux::catalog::hang::Catalog<E>` (`E: CatalogExt`, e.g. a typed `RosCatalogExt` with `ros: Option<RosMediaMetadata>` or `Extra` via `set_section("ros", ...)`) so each media broadcast's `.hang` `catalog.json` carries `"ros": { "frame_id": "<id>" }` when a source frame header supplies one (and omits `"ros"` when unset, such as direct `--camera` capture). `moq_video::encode::Producer`, `publish_capture`, `moq_audio::encode::Producer`, and `moq_mux::codec::*::Import` are already generic over `moq_mux::catalog::Producer<E>` / `Reserved<E>`.
   - In `LiveMedia::ingest`, write `ros.frame_id` into `self.catalog` before creating/publishing the first rendition (and update it if a subsequent sample changes `frame_id` cleanly) so the first `.hang` catalog snapshot exposing a rendition already carries `ros.frame_id` with zero race on frame 1.
   - Delete `MediaProbe`, `MediaProbe::update_camera`, `MediaProbe::update_audio`, the `probe` watch channel on `LiveMedia`/`MediaIngress`, the `up` main-loop probe polling that mutated `catalog_cameras`/`catalog_audio`, and the `seen_cameras` `BTreeMap<String, watch::Sender<Option<String>>>` in `join`.
3. **Consume `.hang` catalog directly in `moq-ros join` (`rs/moq-ros/src/lib.rs`):**
   - Switch `forward_remote_camera` to `moq_mux::catalog::Consumer::<RosCatalogExt>::hang(catalog_track)` (or `Extra`) and read `ros.frame_id` from the `.hang` snapshot, falling back to `&camera.name` only when `ros.frame_id` is absent.
   - Replace `camera_track_name`'s use of removed `camera.renditions` with direct rendition selection from `snapshot.value.video.renditions` (preferring a `video/*` scaled rung for `source_kind == Some("device")` when present, then `"video"`, then the first available rendition).
   - Treat a clean `.hang` catalog finish (`catalogs.next() == Ok(None)`) as well as route teardown errors (`moq_net::Error::Dropped` / `moq_net::StreamError::Unroutable`) in `forward_remote_camera` and `forward_remote_audio` as a clean `Ok(())` end of **that attempt** (not a session error), so an unsupported depth topic or closed camera unblocks the active attempt quietly without spamming error logs.
   - Keep `forward_with_retry` running for each camera and audio entry while it remains listed in `ros/catalog` (so closing and reopening a local reader such as RViz, or a mid-stream codec/resolution change, resumes automatically without needing a `ros/catalog` change). Track spawned media forwarders in `BTreeMap<String, JoinHandle<()>>` keyed by `track` instead of an insert-only `seen_cameras`/`seen_audio` set: when an entry disappears from `ros/catalog` (including when `up` removes an unsupported depth topic), abort its `JoinHandle` and remove its key so retry loops stop immediately and a later re-add spawns exactly one fresh forwarder.
4. **Fail closed on terminal `MediaError::Unsupported` (`rs/moq-ros/src/lib.rs`):**
   - Separate terminal `MediaError::Unsupported` (such as `16UC1`/`32FC1` depth images or unsupported video/audio codecs) from transient per-frame errors inside `LiveMedia`'s worker loop.
   - On terminal `MediaError::Unsupported`, log once, call `self.catalog.finish()` (ignoring errors if already closed) so waiting catalog consumers receive `Ok(None)` cleanly instead of only `Error::Dropped`, signal the `up` loop via `MediaIngress` (e.g., an atomic flag or `oneshot`/`watch` channel), and return from the worker task so its owned `_route`, `broadcast`, `catalog`, and tracks drop immediately—closing the `.hang` route and unblocking waiting `join` / `<moq-watch>` subscribers.
   - In the `up` loop, when `live.media` reports terminal unsupported, clear `live.media = None`, remove the topic from `catalog_cameras` (or `catalog_audio`), and set `catalog_dirty = true` so `ros/catalog` drops the media route while keeping the topic in `ros/catalog.topics` as raw CDR. Keep media bridging disabled for the lifetime of that `LiveTopic` (preventing recreate/close churn while the unsupported publisher remains active).
5. **Verification:**
   - Add tests proving:
     - Unwatched camera and audio entries in `ros/catalog` expose only routing fields (`name`, `track`, optional `source_kind`/`source`) with no fabricated `codec`, `sample_rate`, `channels`, or `renditions`.
     - `moq-ros join` stamps `ros.frame_id` from the `.hang` catalog onto the very first forwarded/decoded frame without racing `ros/catalog`.
     - A `sensor_msgs/msg/Image` topic publishing `16UC1` or `32FC1` depth frames finishes its `.hang` catalog and closes its `.hang` route, disappears from `ros/catalog.cameras`, stays on `ros/catalog.topics`, lets `forward_remote_camera` return `Ok(())` cleanly, and causes `join` to abort and remove its retry task when the entry leaves `ros/catalog`.
     - Removing a camera or audio entry from `ros/catalog` aborts its forwarder task and re-adding it later spawns exactly one fresh forwarder, while a local DDS reader leaving and returning with no `ros/catalog` change resumes video via `forward_with_retry`.
   - Run `nix develop .#check --command just check`, `cargo clippy --locked --workspace --all-targets -- -D warnings`, `cargo test --locked --workspace`, and `bun test js`.

## Required

- [Hardware video and audio bridge (moq-video and moq-audio)](/quest/m1/hardware-video-bridge.md) - introduces `MediaProbe`, media `ros/catalog` fields, and `.hang` camera/audio bridges

## Closes

- [#27](https://github.com/moq-dev/robots/issues/27)

## Related

- [TypeScript and WASM SDK (@moq/ros)](/quest/m2/js-ros-sdk.md) - consumes `schemas/ros-catalog.v1.schema.json` and `.hang` catalogs
- [Instant embeddable web cockpit (moq-ros element)](/quest/m2/web-cockpit.md) - reads live codec and resolution HUD directly from `<moq-watch>` and the `.hang` catalog
- [Foxglove and Lichtblick local WebSocket bridge (moq-ros foxglove)](/quest/m3/foxglove-bridge.md) - consumes `.hang` catalogs and the `ros.frame_id` extension
- [On-robot flight recorder and lossless MCAP export (moq-archive)](/quest/m3/flight-recorder-and-mcap.md) - benefits from self-describing `.hang` archives carrying `ros.frame_id`

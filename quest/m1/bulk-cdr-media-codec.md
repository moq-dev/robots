# [M] Carry bulk CDR byte fields via metadata and blobs up to 64 MiB

## Goal

Eliminate the 16 MiB base64-JSON bottleneck and per-frame pixel-copy tax in `rattle/ros_cdr` and `moq-ros` by lifting `cdr_to_json_metadata` byte-sequence spans to 64 MiB, adding a symmetric `json_to_cdr_with_blobs` Rattle export, and switching all `moq-ros` media encode and decode paths onto zero-base64 byte-range metadata.

Non-goals: raising the 16 MiB `MAX_JSON_BYTES` / `MAX_PAYLOAD_BYTES` cap for JSON-only (`Numbers`/`Base64`) codecs, raising `MAX_SEQUENCE` (`1_048_576`) for non-byte sequences, or introducing a parallel hand-written Rust/TypeScript media CDR codec outside `rattle/ros_cdr`.

## Plan

Decided 2026-12-31 with the maintainer (`/quest-import` triage of `#28`):

- **Lift `ByteFormat::Metadata` decode to 64 MiB, add symmetric `json_to_cdr_with_blobs(schema, json, blobs)` in `rattle/ros_cdr`, and switch `moq-ros` media off base64 JSON.** Obeys the single proven Rattle core boundary; keeps JSON-only paths strictly capped at 16 MiB; eliminates 1440p `rgba8` (`join --decode-image`, 14.06 MiB raw → 18.75 MiB base64) and 4K `rgb8` (23.73 MiB raw) frame drops and ~30–40 MB/frame heap churn (including base64-decoding dropped P-frames inside `LiveMedia::is_keyframe`); and gives `/quest/m2/js-ros-sdk.md` zero-copy WASM `Uint8Array` views for `Image.data`, `PointCloud2.data`, and `OccupancyGrid.data` (rejected: hardcoded single-field `"data"` extract/inject API; hand-written Rust media CDR codec; raising the global JSON/payload cap to 64 MiB).

Implementation guidance:

1. **Lift `ByteFormat::Metadata` to 64 MiB (`rattle/ros_cdr/src/wire.rt`, `src/decode.rt`):**
   - Add `pub const MAX_BULK_PAYLOAD_BYTES: usize = 64 * 1024 * 1024;` in `src/wire.rt` (matching `MAX_MEDIA_BYTES`, `MediaFifo::MAX_BYTES`, and `moq-ros-dds`'s 64 MiB raw CDR / packet bounds). Keep `MAX_PAYLOAD_BYTES = 16 * 1024 * 1024`, `MAX_JSON_BYTES = 16 * 1024 * 1024`, and `MAX_SEQUENCE = 1_048_576` unchanged.
   - In `src/decode.rt`: allow input frames up to `MAX_BULK_PAYLOAD_BYTES` in `decode` **only** when `format == ByteFormat::Metadata` (keeping `MAX_PAYLOAD_BYTES` for `ByteFormat::Numbers` and `ByteFormat::Base64`), and pass `MAX_BULK_PAYLOAD_BYTES` as the byte-collection element cap in `decode_collection` when `is_byte && frame.format == ByteFormat::Metadata`. Both dynamic byte sequences (`uint8[]` / `byte[]` / `uint8[<=N]`) and fixed byte arrays (`uint8[N]`) already route through `decode_bytes` and emit `{"offset": N, "length": M}` without copying bytes; JSON output stays capped at `MAX_JSON_BYTES` in `json::emit`.
2. **Add symmetric `json_to_cdr_with_blobs` (`rattle/ros_cdr/src/wire.rt`, `src/encode.rt`, `src/main.rt`, `snek.toml`, `specs/Allows.antt`, `rs/moq-ros-rattle/src/lib.rs`):**
   - Replace `Source.base64: bool` with `enum ByteInput<'a> { Numbers, Base64, Blobs(&'a [u8]) }`, and thread the active frame byte limit (`MAX_BULK_PAYLOAD_BYTES` for `Blobs`, `MAX_PAYLOAD_BYTES` for `Numbers`/`Base64`) through `Output`, `wire::write`, `Primitive::Text` (`unescape`/`append`), and `encode_message` so fields serialized **after** a >16 MiB blob (such as `foxglove_msgs/msg/CompressedVideo.format`, which follows `uint8[] data`) encode cleanly up to 64 MiB while `Numbers`/`Base64` stay strictly capped at 16 MiB.
   - In `encode_field`, when `is_byte` and `ByteInput::Blobs(blobs)`, parse a strict JSON object `{"offset": <u64>, "length": <u64>}` matching `cdr_to_json_metadata` (accepting either key order and standard JSON whitespace; rejecting missing, duplicate, or unknown keys, negative/non-integer/quoted values, or trailing tokens with `CdrError::InvalidJson`).
   - Enforce all bounds before copying: require `offset` and `length` to fit in `usize` with `offset.checked_add(length) <= Some(blobs.len())` (else `CdrError::InvalidJson`), check schema bounds identically for fixed byte arrays (`count == limit`) and bounded byte sequences (`count <= limit`), and check total output growth incrementally against `MAX_BULK_PAYLOAD_BYTES` inside `wire::append` before allocating so repeated references to one blob slice across multiple fields cannot amplify memory past 64 MiB (`Err(CdrError::PayloadTooLarge)` on cap breach, `Err(CdrError::OutOfMemory)` on allocation failure).
   - Export `pub fn json_to_cdr_with_blobs(schema: &[u8], json: &str, blobs: &[u8]) -> Result<Vec<u8>, CdrError>` in `src/encode.rt`, re-export in `src/main.rt`, register `"ros_cdr::encode::json_to_cdr_with_blobs"` as the 7th export in `rattle/ros_cdr/snek.toml`, and update `rattle/ros_cdr/specs/Allows.antt` (keeping pure descriptor parsing under `no_more` and listing only allocating entrypoints/helpers under `fallible_allocations`).
   - Add `CompiledSchema::encode_with_blobs(&self, json: &str, blobs: &[u8]) -> Result<Vec<u8>, CdrError>` in `rs/moq-ros-rattle/src/lib.rs` and cover the 7th export in `rs/moq-ros-rattle/tests/exports.rs`.
3. **Switch all `moq-ros` media encode/decode paths off base64 JSON (`rs/moq-ros/src/media.rs`, `rs/moq-ros/src/lib.rs`):**
   - **Outbound decode (`media::decode_message`, `LiveMedia::is_keyframe`, `LiveMedia::ingest`):** decode with `schema.decode_metadata(payload.as_ref())?` and pass `&Bytes` (`sample.payload`) into the media decoders so `value_bytes` validates `{"offset", "length"}` and returns `payload.slice(offset..offset + length)`—an O(1) refcounted slice with zero pixel copies and zero base64 decode, including on dropped P-frames in `LiveMedia::is_keyframe`. Remove base64 decoding from `media.rs` (and drop the `base64` dependency from `rs/moq-ros/Cargo.toml` if unused elsewhere in `moq-ros`).
   - **Inbound encode (`write_media`, `forward_remote_camera`, `forward_remote_audio`):** update `write_media` to accept `blobs: &[u8]` and call `schema.encode_with_blobs(&value.to_string(), blobs)`, replacing `base64` encoding with `"data": {"offset": 0, "length": blobs.len()}` across `foxglove_msgs/msg/CompressedVideo`, `sensor_msgs/msg/Image` (`rgba.data()`), and `foxglove_msgs/msg/CompressedAudio` (`frame.payload.as_ref()`), handling `Result<Vec<u8>, CdrError>` explicitly.
4. **Verification:**
   - Regenerate and publish `ros_cdr` MIR on Linux (`snek prove --write --affected ros_cdr`, `just upload`, `just prove`).
   - Extend `tests/ros_cdr.rs` and `tests/ros_cdr.mjs` (Rust + WASM parity): multi-blob structs (multiple byte sequences, fixed byte arrays, and trailing string/scalar fields after a >16 MiB blob), `decode_metadata` → `encode_with_blobs` byte-for-byte round-trips up to 64 MiB, rejection of missing/duplicate/unknown keys, negative/non-integer/quoted numbers, `offset + length` overflow and out-of-bounds spans, fixed-array / bounded-sequence length mismatch, blob-reuse amplification past 64 MiB (`Err(PayloadTooLarge)`), 16 MiB enforcement on `Numbers`/`Base64` paths, and an OOM-injection sweep (`Err(OutOfMemory)` with zero leaks).
   - Add `moq-ros` round-trip tests covering outbound 4K `rgb8` (`3840x2160x3`, 23.73 MiB) `sensor_msgs/msg/Image` and inbound 1440p/4K `rgba8` (`2560x1440x4` = 14.06 MiB, `3840x2160x4` = 31.64 MiB) `join --decode-image` frames without drops.
   - Run `nix develop --command just ci`.

## Hosts

- linux - required for `snek prove --write --affected ros_cdr` and `just upload`

## Required

- [Hardware video and audio bridge (moq-video and moq-audio)](/quest/m1/hardware-video-bridge.md) - implemented in PR #17 (`origin/quest/m1/hardware-video-bridge`), which introduces `rs/moq-ros/src/media.rs` and media encode/decode callers in `rs/moq-ros/src/lib.rs`

## Closes

- [#28](https://github.com/moq-dev/robots/issues/28)

## Related

- [TypeScript and WASM SDK (@moq/ros)](/quest/m2/js-ros-sdk.md) - reuses `decode_metadata` and `encode_with_blobs` for zero-copy `Uint8Array` views (`Image.data`, `PointCloud2.data`, `OccupancyGrid.data`)

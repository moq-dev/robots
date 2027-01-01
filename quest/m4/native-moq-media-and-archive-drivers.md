# [M] Build native Rattle MoQ client, media hardware seam, and cloud archive drivers

## Goal

Replace `moq-net`, `moq-tokio`, `moq-mux`, `moq-json`, `hang`, `kio`, `moq-archive`, `object_store`, `moq-video`, `moq-audio`, `image`, and `jpeg-decoder` inside native Rattle by creating `rattle/ros_moq_io`, `rattle/ros_archive_io`, and `rattle/ros_media_io` consuming upstream native Rattle `moq-dev/moq` + `moq-dev/kuic` + `kodecs` crates via `[external.*]`, keeping thin `[foreign]` C seams strictly for OS/GPU hardware capture and dynamically loaded (`dlopen`) encoders plus `kixel-ai/rind` C-ABI TLS.

Non-goals: duplicating QUIC, MoQ relay/session wire framing, or video/audio software codecs inside `moq-dev/robots` (consumed from `moq-dev/moq`, `moq-dev/kuic`, and `kodecs`), or wiring the full `moq-ros` CLI subcommands yet (tracked in `/quest/m4/native-moq-ros-binary.md`).

## Plan

Decided 2027-01-01 with the maintainer (`/quest-plan` Rattle/snek rewrite):

- **Consume native Rattle `moq-dev/moq` + `moq-dev/kuic` + `kodecs` crates via `[external.*]` and isolate unavoidable OS/GPU/TLS bindings in minimal `[foreign]` C seams (matching `moq-dev/metrics`), keeping cloud storage (`file://`, S3/R2 SigV4, GCS, Azure Blob) in native Rattle over `snek#953`'s HTTP/TLS stack.** ✅ Avoids re-implementing QUIC/MoQ/codecs inside `robots`, keeps `kixel-ai/rind` as the sole Rust-backed crypto root via `rind-c`, and preserves headless-safe runtime `dlopen` for Jetson `libnvv4l2`, NVENC, and VAAPI (rejected: rebuilding QUIC/MoQ/media locally inside `robots`; shipping a permanent Rust media/archive sidecar).

Implementation guidance:

1. **Native MoQ client & session driver (`rattle/ros_moq_io/`):**
   - Pin upstream native Rattle `moq-dev/moq` (`moq_host`, `moq_wire_lite07`, `moq_lite08`, `moq_json`, `hang`, `kio`) and `moq-dev/kuic` (native Rattle QUIC + `kixel-ai/rind` TLS via `snek#952`) in root `snek.toml` under `[external.*]`.
   - Implement the single shared `moq-ros` client layer (relay URL/token/JWT auth, reconnect monitor exposing `Observation::disconnects` for immediate fail-safe E-stop, `moq-lite-07` baseline plus `kixel-00` upgrade when negotiated, bounded `ros/catalog` + `ros/lease` consumers, fleet announcement watcher handling `Present`/`Absent`, and shared Hang video reader).
2. **Native archive & cloud object store driver (`rattle/ros_archive_io/`):**
   - Wire `rattle/ros_mcap` and `rattle/ros_bag_core` with upstream native Rattle `moq_archive` tree format and `snek#939`'s pure-Rattle Zstandard codec (falling back to a thin `[foreign]` `libzstd` seam only if `#939` has not landed yet, with an explicit deletion trigger).
   - Implement `file://` storage via `std::fs` (atomic temp-file + rename, fail-closed single-prefix check) and cloud backends over `snek#953` + `#952` covering the standard `object_store` credential providers used in production deployments:
     - **S3 / R2 (`s3://`):** static env credentials (`AWS_ACCESS_KEY_ID`, `AWS_SECRET_ACCESS_KEY`, `AWS_SESSION_TOKEN`, `AWS_ENDPOINT`, `AWS_REGION`), EC2 IMDSv2 instance roles, ECS container credentials (`AWS_CONTAINER_CREDENTIALS_*`), and OIDC web identity (`AWS_WEB_IDENTITY_TOKEN_FILE` + STS `AssumeRoleWithWebIdentity`).
     - **GCS (`gs://`):** service-account JSON (`GOOGLE_SERVICE_ACCOUNT` / `GOOGLE_APPLICATION_CREDENTIALS`) and GCE metadata-server instance credentials.
     - **Azure Blob (`az://`):** SharedKey (`AZURE_STORAGE_ACCOUNT_NAME` + `AZURE_STORAGE_ACCOUNT_KEY`), SAS token (`AZURE_STORAGE_SAS_TOKEN`), service-principal client-secret OAuth (`AZURE_CLIENT_ID`, `AZURE_TENANT_ID`, `AZURE_CLIENT_SECRET`), Azure IMDS managed identity, and workload identity (`AZURE_FEDERATED_TOKEN_FILE`).
     - Explicitly document unsupported interactive/external-process `object_store` credential helpers (e.g. `~/.aws/config` SSO/`credential_process`) as fail-closed out of scope unless pulled.
3. **Native media & thin hardware-driver seam (`rattle/ros_media_io/`):**
   - Consume native Rattle `kodecs` / `moq-video` / `moq-audio` crates for pixel-format conversion, JPEG/PNG camera snapshot decode/encode (with bounded frame cap and pre-allocation dimension checks for `mcp`), Opus audio, and software H.264 fallback.
   - Where OS/GPU hardware capture or vendor encoder APIs are not already provided as `[external.*]` Rattle crates by `moq-dev/moq`/`kodecs`, expose one minimal `[foreign]` C seam (with strict `imports.axioms` and `snek#869` + `#959` `dlopen`/`dlsym`) for Linux V4L2 capture (`/dev/video*`), headless-safe `dlopen` of Jetson `libnvv4l2`, NVENC (`libnvidia-encode.so`), and VAAPI (`libva.so`), macOS AVFoundation/VideoToolbox, and ALSA/CoreAudio — verifying zero-viewer encoder shutdown and headless startup with no GPU libraries present.
   - Register `ros_moq_io`, `ros_archive_io`, and `ros_media_io` in `scripts/policy-check.sh`'s explicit I/O-driver `#![partial]` allowlist (keeping `#![never_panics]` and fail-closed `Allows.antt`).
4. **Verification:**
   - Add a native Rattle hardware-encoder probe binary/test exercising `rattle/ros_media_io` directly, and update `just test-video-hw` to support running the native probe (rather than only `cargo test -p moq-ros hardware_encoder_probe`).
   - Verify live MoQ pub/sub/datagram/reconnect against `moq-relay`, `file://` + local HTTP mock S3/GCS/Azure archive record/replay/MCAP export (including metadata-server/web-identity token exchange), JPEG/PNG snapshot bounds, and headless software + Linux hardware camera smoke checks.

## Required

- [Port MCAP codec, chunked merge-sort, ring budget, and playback state machines to native Rattle](/quest/m4/mcap-and-bag-core.md) - provides proven MCAP, ring, cache, and playback cores
- [Port RPC rendezvous/proxy, media framing, motion/forwarder state, and CLI/TOML config cores to native Rattle](/quest/m4/ros-rpc-and-media-core.md) - provides proven Annex B, ROS image/audio validators, and media budget cores

## Waiting

- moq-dev/moq: native Rattle `kuic` + `moq_host` + `moq_archive` + `moq_video`/`moq_audio` client crates consumable via `[external.*]` (check `moq-dev/moq` `quest/0.24/extract-kuic-repo/`, `quest/0.24/rattle-hang-catalog.md`, `quest/0.23.x/rattle-moq-json-spike.md`, and native Rattle QUIC/media drivers)
- kixel-ai/snek: https://github.com/kixel-ai/snek/issues/869 (`[foreign.hosted]` linking & CPU features), https://github.com/kixel-ai/snek/issues/959 (`dlopen`/`dlsym` optional shared-library seams), https://github.com/kixel-ai/snek/issues/952 (`rind-c` TLS wrapper), https://github.com/kixel-ai/snek/issues/953 (native HTTP/WS/S3 SigV4), and https://github.com/kixel-ai/snek/issues/939 (pure-Rattle Zstandard, or temporary `[foreign]` `libzstd`)
- kixel-ai/rattle: https://github.com/kixel-ai/rattle/issues/240 and https://github.com/kixel-ai/rattle/issues/241 (if direct native-Rattle V4L2/GPU bindings supersede the thin `[foreign]` C hardware seam)

## Hosts

- linux - required for `snek prove --write`, `just upload`, and Linux V4L2/VAAPI/NVENC/Jetson hardware verification
- macos - verifies hosted `aarch64-darwin` client, archive, and media builds

# [M] Unify join live/replay typestate and shared discovery, offload media work, and bound archive RAM

## Goal

Replace `moq-ros join`'s scattered `JoinMode` checks and per-topic 20 ms polling with an explicit live-vs-replay typestate machine (`Probing -> Live | Replay | Ended`) and one shared discovery watcher, keep local camera writers and Hang catalog demand alive across live camera resize/codec switches, offload remaining CPU/disk work (`join --decode-image`, `OpusAudioProducer::new`, `CompressedVideo` reframing) off Tokio async workers, close `LiveMedia` and `bag/cache` memory/race bugs, and keep `topic echo`, `hz`, and `foxglove` streaming past `StreamError::Skip` (`#87`).

Non-goals: moving `bag/export` sort, compression, and disk writes off Tokio (handled in `/quest/m4/mcap-export-and-dump-throughput.md`), rewriting `moq-ros` into native Rattle (handled in `m4`), changing `rattle/ros_mcap` or `rattle/ros_bag_core` pure state machines (already landed in PR `#95`), or adding bidirectional `join --allow-write` (handled in `/quest/m3/join-bidirectional-publish.md`).

## Plan

Decided 2027-01-02 with the maintainer (`/quest-plan` post-audit):

- **Fix the `join` live/replay interaction bugs (`#74` + `#102`), eliminate 50 Hz per-topic DDS polling, offload blocking Tokio work, and bound `bag/cache` + replay memory in one cohesive `m1` quest running in parallel with `m4` Wave 1.** ✅ Makes zombie `Proxies` in `Waiting`/`Replay`/clean-`Live`-`lease` EOF and `LiveMedia::idle()` camera-resize encoder thrashing unrepresentable, fixes `writer.matched().await` deadlocks and retryable control-track wedges, stops `join --decode-image` from stalling Tokio QUIC workers, and keeps replay strictly within its documented 256 MiB RAM budget (rejected: patching individual `JoinMode` checks piecemeal while leaving per-topic polling and Tokio-blocking I/O intact).

Implementation guidance:

1. **Explicit live-vs-replay typestate & shared discovery watcher (`rs/moq-ros/src/{lib,graph,topic_forward,foxglove}.rs`, `rs/moq-ros/src/rpc/proxy.rs`):**
   - Model `join` (and bring `foxglove` onto the same pre-selection rule) as an explicit typestate (`Probing -> Live { identity, proxies } | Replay { playback, sources } | Ended`):
     - `Proxies` exist **only** in `Live` and are structurally shut down on `lease` EOF, `Waiting`, or `Replay` (never left as zombies on clean `Live` EOF or read-only recordings).
     - On retryable `lease`/`catalog` errors, back off and re-probe the current handle while racing `following.available()` instead of dropping `robot = None` and wedging forever (`lib.rs:4251`).
     - Validate `camera.track` and `audio.track` via `archive::camera_paths` in `join` and `foxglove` (closing unpinned cross-broadcast catalog redirection), clear `remote.audio` in `JoinMode::Legacy` too, and poll `graph.observe` periodically even on steady/replay robots so Zenoh router death is detected.
   - Extend PR `#81`'s shared `Discovery` watcher (`rpc/proxy.rs:699-754`) into `graph.rs` for both readers and writers (woken directly from Zenoh liveliness callbacks with zero timer, and only running DDS RPC writer election when `services` or `actions` are non-empty), replacing the per-topic 20 ms `discovered_readers()` loops (`lib.rs:2637, 2976, 3262`) and 100 ms per-topic polls.
   - Race `has_reader` across every `join` subscriber await (`open_camera_catalog`, `camera_tracks`, `reader.read`, `decoder.read`, `playback.pace`, `JoinMode::ready`, `writer.matched()`), implement Zenoh `graph::Writer::matched` (reusing `wait_matched()`), and fix `forward_remote_topic`'s `Stopped::Ended` respawn loop and replay retry handling.
   - Keep one local `MediaWriter` and open Hang `MediaCatalogs` alive per joined camera while `has_reader` is true, rotating only the inner track reader/decoder via `next_camera_catalog` on resize/codec switch so `join` does not drop demand for 100 ms and fire `up`'s `LiveMedia::idle()` (`video.g2 -> video.g3`).
   - Share `topic_forward`'s `StreamError::Skip` recovery classifier with `cli::topic_samples`, `cli::run_hz`, and `foxglove`, discarding a partial retained snapshot while still surfacing terminal track errors (and classify `Skip` as missing history in `bag/export` / `mcp` gap reporting, closing `#87`).
2. **Harden `LiveMedia` & offload blocking CPU work (`rs/moq-ros/src/{lib,media}.rs`):**
   - Consolidate `LiveMedia`'s demand/release/replay coordination into a single worker-owned state (eliminating the `idle()`-vs-new-viewer double-discontinuity race at `lib.rs:1633-1643, 2116-2122` and `MediaFifo::recv`'s split-lock drop at `lib.rs:2058-2082`), and ensure mid-stream `CliError::UnsupportedMedia` (`lib.rs:1679-1686`) finishes any open video/audio producer cleanly.
   - Fix `decode_audio_pcm` (`media.rs:786-800`) to fail closed on invalid/missing `sample_rate`/`channels`/`format` (no silent defaults), filter empty `codec_data` and validate `opus::Import::new` *before* taking `compressed_audio_track` (`lib.rs:1915-1955`), and use integer/bounded delta math in `PcmConverter::convert` (`media.rs:996-1007`).
   - Offload `join --decode-image` (`to_rgba` + `encode_with_blobs`, `lib.rs:3219-3227`), `OpusAudioProducer::new` (`lib.rs:1886-1894`), and `CompressedVideo` `annex_b` reframing (`lib.rs:1840`, `media.rs:285-287`) onto bounded `spawn_blocking` workers.
3. **Tighten `bag/{cache,archive,ring,mod}.rs` bounds:**
   - Bound `Download::fetch` in `bag/cache.rs:112-122` before buffering full objects into `Bytes` (checking `meta.size` + streaming byte cap), and unify `bag/archive.rs:251-277` so `Cached` + `moq-archive` + `moq_net::cache::Pool` stay within one `DEFAULT_BYTES` (256 MiB) budget rather than 512 MiB.
   - Cap `bag::first_activity` (`bag/mod.rs:278-318`) with an explicit header-scan budget + `consume_budget().await`, round `Playback::subscription`'s `ticks(newest)` safely so coarser timescales don't drop the final pre-silence sample, sample `charged` *after* `enforce()` in `Budget::monitor` (`bag/ring.rs:116-131`), and isolate per-camera `ring::watch` errors so one bad camera never disables `--ring` globally (`lib.rs:3847-3855`).
   - Race `shutdown_signal()` / `connection.closed()` during `record`'s initial `origin.request("ros")` and in `Command::Replay`, use fail-closed `join_snapshots` in `record`, and clean up exited camera paths from `session.finishers`.
4. **Verification:**
   - Add regression tests for: live camera resize keeping one `MediaWriter` and not triggering `LiveMedia::idle()`, `Proxies` shutting down on `Waiting`/`Replay`/clean-`Live`-`lease` EOF, replay `writer.matched()` unblocking when local reader departs, retryable `lease` error recovery without wedging, `StreamError::Skip` recovery in `echo`/`hz`/`foxglove`, `bag/cache` oversized object rejection, and `record` exiting cleanly on `SIGTERM` before robot arrival.
   - Run `nix develop --command just ci`.

## Closes

- [#87](https://github.com/moq-dev/robots/issues/87)

## Related

- [Optimize MCAP export, dump pipeline parallelism, and proven CRC32 throughput](/quest/m4/mcap-export-and-dump-throughput.md) - moves `bag/export` CPU and disk work off Tokio
- [Verify and harden moq-ros across live relay restarts](/quest/m3/relay-restart-resilience.md) - coordinates `join`/`foxglove`/`record` behavior across relay restarts
- [Bridge local-to-remote topic publications and leased /cmd_vel in moq-ros join](/quest/m3/join-bidirectional-publish.md) - builds on `join`'s shared discovery watcher and typestate

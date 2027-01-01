# [M] Replace redb/moq-ros-mcap with chunked merge-sort and harden bag cache/ring

## Goal

Remove the 155-line `rs/moq-ros-mcap` wrapper crate, `redb = "4"` (which commits one ACID transaction per ROS message), and the duplicate `ferroscope-mcap` dev-dependency—replacing them with a fast chunked external k-way merge-sort writing directly through `mcap = "0.26"`—and fix the verified memory/concurrency/robustness bugs in `rs/moq-ros/src/bag/`.

Non-goals: changing the on-disk `moq-archive` tree layout (`ros/` and `cam/*.hang/`), changing the MCAP channel/schema encoding, or adding interactive playback speed/seek UI.

## Plan

Decided 2027-01-01 with the maintainer (`/quest-plan` audit):

- **Delete `rs/moq-ros-mcap` and `redb = "4"`, replace with a chunked external merge-sort over `mcap = "0.26"`, and harden `bag/{cache,ring,export,archive}.rs`.** ✅ Eliminates transaction-per-message write amplification and a heavy ACID database dependency, closes cache-stampede N× RAM amplification and `pool.resize()` races, and prevents VP8/VP9 cameras or slow edge tracks from aborting incident exports (rejected: keeping `redb` with batched transactions).

Implementation guidance:

1. **Delete `rs/moq-ros-mcap`, `redb`, and `ferroscope-mcap`:**
   - Remove `rs/moq-ros-mcap/` from the workspace (`Cargo.toml` / `rs/moq-ros/Cargo.toml`) and move its MCAP writing helper directly into `rs/moq-ros/src/bag/mcap.rs` using `mcap = "0.26"` directly (for both writing and test readback, dropping `ferroscope-mcap` from `[dev-dependencies]`).
   - Replace `redb`'s per-message write transaction (`rs/moq-ros-mcap/src/lib.rs:114-126`) with a bounded in-RAM sort buffer (e.g. 16–32 MiB) that sorts `(timestamp_ns, channel_id, sequence)` chunks and spills sequential binary run files beside the output file by default (preserving documented behavior and avoiding RAM-backed `/tmp` `ENOSPC` on multi-gigabyte exports), plus an optional `--scratch-dir <dir>` CLI flag for small USB/SD output volumes, then performs a k-way merge into the atomic `NamedTempFile` beside the output `.mcap` (`sync_all` + `persist_noclobber`).
   - Keep `VIDEO_MSG`/`VIDEO_TYPE` constants in the shared client/video module rather than importing an MCAP crate from `foxglove.rs:14`.
2. **Fix `bag/cache.rs` stampede and `bag/ring.rs` races:**
   - Add singleflight in-flight request coalescing to `Cached::get_opts` (`rs/moq-ros/src/bag/cache.rs:116-143`) so N concurrent track reads targeting the same archive object perform one download instead of buffering N full copies in RAM.
   - Fix `Budget::prepare` (`rs/moq-ros/src/bag/ring.rs:84-97`) so live reservation never performs a non-atomic `pool.resize(capacity); pool.resize(self.bytes);` dance concurrently with `LiveMedia` camera workers and `Budget::monitor`.
   - Avoid subscribing `--ring` to redundant camera renditions (`bag/ring.rs:134-187`) when a single primary rendition is configured/preferred, or document and bound multi-rendition ring selection cleanly without forcing dual `sd` + `hd` software encodes by default.
3. **Fix `bag/export.rs` and `bag/archive.rs` edge cases:**
   - Bound concurrent topic subscriptions in `bag/export.rs:416` (replace `try_for_each_concurrent(None, ...)` with a bounded concurrency limit).
   - Fix `Window::drain` (`bag/export.rs:138-154`) so a slow track or lock contention during a 64 MiB `read_all()` does not falsely treat an active track as empty and drop it.
   - In `bag/export.rs:285-303`, skip unsupported camera codecs (e.g. VP8/VP9) with a warning instead of aborting the entire MCAP export.
   - In `bag/archive.rs:15-20`, forward only recognized `object_store` cloud/provider environment variables (`AWS_*`, `GOOGLE_*`, `AZURE_*`, `OBJECT_STORE_*`) rather than dumping all `std::env::vars_os()` into `parse_url_opts`.
4. **Verification:**
   - Add a benchmark/regression test exporting 100k+ messages verifying sorted MCAP output, atomic `persist_noclobber`, and bounded scratch memory without `redb`.
   - Add tests for `Cached::get_opts` singleflight coalescing (1 upstream fetch for N concurrent callers), VP8/VP9 camera skip-with-warning during export, and `tests/record.rs` dump-vs-export parity.
   - Run `nix develop --command just ci`.

## Related

- [Delete dead moq-ros-dds mocks, split lib.rs, extract moq-ros-client, and feature-gate operator tools](/quest/m1/split-moq-ros-and-delete-mocks.md) - feature-gates `bag` and extracts shared `CompressedVideo` constants

# [S] Jetson Orin NX hardware-encode numbers for the transport benchmark

## Goal

Run the hardware-video benchmark on a real NVIDIA Jetson Orin NX (`aarch64`), verify through `tegrastats` that Jetson hardware video encoding (`libnvv4l2`/NVENC) is actually active, and publish the idle, transcoded camera, and H.264 passthrough numbers (GPU, NVENC, NVDEC, VIC, watts, latency, CPU) in [`bench/RESULTS.md`](/bench/RESULTS.md).

Non-goals: x86_64 software-encode re-runs or headless browser fan-out (tracked separately in `/quest/m3/livekit-benchmark.md` so Linux x86_64 hosts are not blocked on Jetson hardware).

## Plan

Decided 2027-01-01 with the maintainer (`/quest-plan` vision audit):

- **Split Jetson Orin NX hardware sampling out of `/quest/m3/livekit-benchmark.md` into its own `aarch64`-hosted quest.** ✅ Lets x86_64 hosts refresh `bench/RESULTS.md` immediately while keeping `VISION.md`'s Jetson `libnvv4l2`/NVENC proof explicitly tracked for an Orin NX host (rejected: blocking x86_64 benchmark refreshes on Jetson availability; dropping Jetson measurements altogether).

Implementation guidance:

1. **Add and verify a tested Jetson sampling harness on real hardware:**
   - Re-introduce a tested `just bench-jetson` recipe + `tegrastats` parser (replacing the untested PR `#44` scripts removed in PR `#77`), cleanly stopping `tegrastats` before summarizing and tolerating a truncated final JSONL line without crashing.
   - Verify container CDI access to Jetson hardware encoders (`libnvv4l2` / NVENC) and confirm non-zero NVENC utilization in the `tegrastats` table during transcoding (failing loudly if `moq-ros` silently fell back to software OpenH264).
2. **Measure and publish (`bench/RESULTS.md`):**
   - Run `idle-fleet`, 1-viewer transcoded 720p30 camera, and H.264 passthrough serialized (`--jobs 1`, `n >= 3`) on the Orin NX and add the Jetson hardware section and setup table to `bench/RESULTS.md`.
3. **Verification:**
   - Run `python3 -m unittest discover bench` and `nix develop .#check --command just check`.

## Related

- [Re-run x86_64 transport benchmark post-#56 and add browser fan-out](/quest/m3/livekit-benchmark.md) - x86_64 benchmark re-run and browser fan-out companion quest

## Hosts

- linux - needs network namespaces, `tc`, rootless Podman, and NVIDIA CDI
- aarch64 - requires a Jetson Orin NX with hardware NVENC/VIC and `tegrastats`

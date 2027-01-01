# [M] Harden moq-ros mcp Streamable HTTP transport, snapshot decode bounds, and native Rust tests

## Goal

Harden `moq-ros mcp`'s Streamable HTTP server (`rs/moq-ros/src/mcp/transport.rs`), causal fencing (`mcp/fence.rs`), and camera snapshot decoding (`mcp/resources/camera.rs`) against slowloris, session-slot exhaustion, uninterruptible CPU/RAM amplification, and mutex-poison panics, while moving `js/ros/test/mcp.test.ts` out of the JS SDK test directory and adding native Rust HTTP/SSE integration tests.

Non-goals: exposing `moq-ros mcp` on non-loopback interfaces, adding remote OAuth/bearer auth, or changing the MCP tool names and causal fencing contract.

## Plan

Decided 2027-01-01 with the maintainer (`/quest-plan` audit):

- **Keep `moq-ros mcp` Streamable HTTP and harden its timeouts, session caps, `Host` handling, snapshot bounds, and Rust test coverage (moving `mcp.test.ts` out of `js/ros/test/`).** ✅ Preserves loopback Streamable HTTP for stock MCP hosts while closing concrete DoS/security gaps and putting Rust HTTP server tests in `cargo test` instead of a 60 s Bun test inside `js/ros` (rejected: reverting Streamable HTTP to stdio-only; leaving slowloris and zero Rust transport coverage unfixed).

Implementation guidance:

1. **Harden `mcp/transport.rs` and `mcp/mod.rs`:**
   - Wrap `to_bytes(body, MAX_BODY)` (`rs/moq-ros/src/mcp/transport.rs:344-349`) in a bounded body-read timeout (e.g. 10 s) so slowloris connections cannot permanently hold all 64 `server.bodies` permits.
   - Configure HTTP/1 header read timeout and a bounded active TCP connection cap on the listener loop (`transport.rs:413`).
   - Keep the documented 10-minute idle session TTL (`README.md`) so hosts without a GET stream are not dropped between slow tool calls; prevent 64-session slot exhaustion (`transport.rs:192-222`) by evicting the oldest idle session (with no active GET stream and no in-flight action/operation) when the cap is reached, and enforce a per-session cap on concurrent `bridge.operations` permits so one session cannot starve others.
   - Check `Sec-Fetch-Mode` / `Sec-Fetch-Site` when `Origin` is absent in `Http::allowed` (`transport.rs:172-186`, matching `foxglove.rs:58-60`).
   - Accept `Host: localhost:<port>` in addition to the exact bound loopback IP (`127.0.0.1:<port>` / `[::1]:<port>`) (`transport.rs:175,404`) so `http://localhost:8766/mcp` works cleanly without permitting DNS rebinding.
   - Ensure `connection.closed()` in `rs/moq-ros/src/mcp/mod.rs:304` calls `bridge.shutdown.cancel()` before returning.
2. **Fix `mcp/fence.rs`, prompt-injection tagging, and panic hygiene:**
   - In `rs/moq-ros/src/mcp/fence.rs:285-330`, re-read the current `lease` snapshot *after* `commands.ready(motion).await` completes instead of re-checking the stale `before` snapshot read before the wait.
   - Replace the 14+ `.lock().unwrap()` calls across `rs/moq-ros/src/mcp/{mod,fence,tools,resources,transport}.rs` with poison-safe lock handling (recovering or returning a clean internal error).
   - Tag robot-provided names/descriptions in `resources/list` (`mcp/resources.rs:34-46`) and robot-controlled `RpcStatus.message` errors (`mcp/fence.rs:27-29`) with `"untrusted": true` consistently, and document/clarify `deadline_ms` clock semantics (`fence.rs:117-119`).
3. **Bound camera snapshot decoding (`rs/moq-ros/src/mcp/resources/camera.rs`):**
   - Cap decoded frames per snapshot call to a tight bound (e.g. 64–128 frames, not `MAX_RETAINED_FRAMES = 4096` at `camera.rs:147`), validate coded frame dimensions *before* allocating full RGBA buffers (`camera.rs:226`), enforce the output byte budget *after* base64 expansion (staying strictly within the transport payload cap), and check cancellation/deadline cooperatively between decode/resize/encode stages (`camera.rs:163-196`).
4. **Move `js/ros/test/mcp.test.ts` and add native Rust HTTP/SSE tests:**
   - Remove `js/ros/test/mcp.test.ts` from `js/ros/test/` (so `just test-js-ros` stays focused on the TypeScript SDK and stops running a 60 s Rust HTTP suite).
   - Add native Rust integration tests in `rs/moq-ros/tests/mcp.rs` covering Streamable HTTP `POST`/`GET` SSE/`DELETE`, `Host: localhost:<port>`, slowloris body timeout, `Sec-Fetch-*` rejection, session/operation caps, `--fleet` mode, `service_call`, `action_start`/`cancel`/`status`, and `teleop_cmd` fencing.
5. **Verification:**
   - Run `cargo test -p moq-ros --test mcp` and `nix develop --command just ci`.

## Related

- [Delete dead moq-ros-dds mocks, split lib.rs, extract moq-ros-client, and feature-gate operator tools](/quest/m1/split-moq-ros-and-delete-mocks.md) - caches compiled schemas/validators used by `mcp/tools.rs` and `mcp/fence.rs` and fixes passthrough `"video"` rollover
- [Fence teleop lease releases by per-claim grant ID](/quest/m1/fenced-lease-release.md) - updates `mcp/fence.rs` release fencing

# [M] Native kixel-00 DIAL and Datagram transport upgrade

## Goal

Add native `kixel-00` link support (`Service::Stream` `DIAL` tunnels for Services and Actions, plus `Service::Datagram` flows for ultra-low-latency teleop commands) inside `moq-ros` when connected to a `kixel-00`-capable local [`kixel`](https://github.com/kixel-ai/kixel) daemon or relay, while transparently falling back to `moq-lite-07` (`moq-socket`) on standard MoQ relays.

Non-goals: dropping `moq-lite-07` interoperability, designing a new N:1 fleet status protocol (`--push-status` / `Service::MoqPush`, deferred until pulled by a real fleet workload), or implementing `kixel-00` wire framing inside `moq-dev/robots` (it consumes `moq-dev/moq` / `kixel-net` directly).

## Plan

Decided 2026-12-30 with the maintainer (`/quest-plan`, trimmed 2027-01-01 in maintainer `/quest-plan` vision audit):

- **Keep `moq-lite-07` (`moq-socket`) as the universal baseline in `m1`–`m2`, and upgrade cleanly to `kixel-00` `DIAL` + `Datagram` once upstream stabilizes, dropping speculative `--push-status` (`Service::MoqPush`) from this quest.** ✅ Avoids coupling `m1`/`m2` to `_kixel` wire churn, eliminates `moq-socket`'s extra setup RTT as soon as `kixel-00` ships, and keeps scope focused on existing ROS RPC and teleop surfaces (rejected: blocking `m1` on `kixel-00`; bundling an undesigned N:1 fleet heartbeat protocol into the transport upgrade; dropping the quest before `kixel-00` ships).

Implementation guidance:

- Implement the `RpcTransport` backend over `kixel_net::stream` (`DIAL` / `ACCEPT` on `<prefix>/.ros/srv/...` and `<prefix>/.ros/act/...`) reusing the exact same Service/Action CDR framing and cancellation semantics from `rs/moq-ros/src/rpc/` (0 extra setup RTT, no per-client `.client/<id>` announce churn). Topic publishes stay on MoQ tracks ([the publish track design](/rattle/ros_bridge/README.md#topic-publish-tracks-v1)), since a second path would need its own allowlist and fence checks.
- Route prioritized `cmd_vel` velocity setpoints over `kixel_net::datagram` flows when both ends advertise `Service::Datagram`, while keeping lease/E-stop transitions on a reliable `Service::Stream` / stream track and binding operator identity + rank ceiling to relay-verified metadata / auth grants (falling back to operator broadcasts on plain `moq-lite-07`).
- Verify seamless protocol negotiation: `moq-ros` automatically uses `kixel-00` when the local `kixel` daemon/relay offers it and falls back cleanly to `moq-lite-07` + `moq-socket` against standard relays.

## Waiting

- moq-dev/moq: promote `kixel-00` out of the private `_kixel` feature into a published `0.23+` release (check `moq-dev/moq` `quest/0.23/kixel-net/` and `crates.io` release notes)
- kixel-ai/kixel: ship `m1` local `kixel` daemon with in-network cache and `1:1` `DIAL` proxying (check `kixel-ai/kixel` `quest/m1/` completion)

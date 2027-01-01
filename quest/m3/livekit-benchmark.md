# [S] Browser viewers and Jetson numbers for the transport benchmark

## Goal

Finish the head-to-head comparison in [`bench/`](/bench/README.md) with the two measurements it still lacks: browser viewers in the fan-out scenario, and published hardware-video numbers from a Jetson Orin NX. The harness, the four scenarios with remote ROS viewers, and the x86_64 results in [`bench/RESULTS.md`](/bench/RESULTS.md) are done.

## Plan

- **Browser viewers:** add headless browser viewers to `fanout` at 1, 5, and 20 viewers, inside the cloud namespace, and report join-to-first-decoded-frame separately from ROS viewers. Read the frame number from the pixels, as `bench/node.py` does. Use `@moq/ros` for `moq-ros` and the LiveKit browser SDK for ROS Portal. Record Zenoh as unsupported rather than substituting another gateway.
- **Jetson:** run `just bench-jetson` on an Orin NX, check that NVENC is really in use through its `tegrastats` table, and add the idle, transcode, and H.264 passthrough numbers to `bench/RESULTS.md`.

## Related

- [RFC 10069 multipath bonding across Wi-Fi, 5G, and Starlink](/quest/m3/multipath-bonding.md) - adds a link-cutover scenario to the same harness

## Hosts

- linux - needs network namespaces, `tc`, and rootless Podman
- aarch64 - the hardware numbers need a Jetson Orin NX

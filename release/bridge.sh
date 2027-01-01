#!/usr/bin/env bash
# Run the live ROS suite with the OCI image in this folder as the robot: a DDS node on the host's network, a real relay,
# and the SDK reading topics, calling services, and driving. Needs `nix develop` and Podman, on Linux.
set -euo pipefail
image=$(cd "$1" && echo "$PWD"/image-linux-*.tar.gz)
cd "$(dirname "$0")/.."

tmp=$(mktemp -d)
label=moq-ros-release=$(basename "$tmp")
loaded=
cleanup() {
    podman ps --all --quiet --filter "label=$label" | xargs -r podman rm --force --time 0 >/dev/null || true
    if [[ -n "$loaded" ]]; then podman rmi "$loaded" >/dev/null || true; fi
    rm -rf "$tmp"
}
trap cleanup EXIT

loaded=$(podman load --quiet --input "$image")
loaded=${loaded#Loaded image: }
cat >"$tmp/moq-ros" <<SCRIPT
#!/bin/sh
exec podman run --rm --label '$label' --network host --env ROS_DOMAIN_ID --env ROS_LOCALHOST_ONLY \
    --security-opt label=disable --volume '$PWD/tests/fixtures:$PWD/tests/fixtures:ro' '$loaded' "\$@"
SCRIPT
chmod +x "$tmp/moq-ros"

bun install --frozen-lockfile
bun run --cwd js/ros build
cargo build --locked -p moq-ros-dds --example ros_peer
target=$(cargo metadata --locked --no-deps --format-version 1 | bun -e 'console.log((await Bun.stdin.json()).target_directory)')
# The crash test kills the bridge's process, which here is only Podman's client.
RIG_RELAY=$(command -v moq-relay) RIG_BRIDGE=$tmp/moq-ros RIG_PEER=$target/debug/examples/ros_peer \
    bun test js/ros/test/live.test.ts --test-name-pattern '^(?!.*crash)'

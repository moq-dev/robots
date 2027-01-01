#!/usr/bin/env bash
# Build this platform's release files into a folder, and run each one. The release workflow uploads exactly these.
# On Linux it needs Podman.
set -euo pipefail
out=$(mkdir -p "$1" && cd "$1" && pwd)
cd "$(dirname "$0")/.."

expected="moq-ros $(release/version.sh)"
runs() {
    local found
    found=$("$@" --version)
    if [[ "$found" != "$expected" ]]; then
        echo "binary.sh: $* says '$found', not '$expected'" >&2
        exit 1
    fi
}
build() { nix build --no-link --print-out-paths ".#$1"; }

linux=
if [[ "$(uname -s)" == Linux ]]; then linux=1; fi

# One call, so that Nix builds them together.
nix build --no-link .#moq-ros .#tarball ${linux:+.#image}

tmp=$(mktemp -d)
loaded=
# Podman's store is the host's, so remove only the image that this loaded.
cleanup() {
    if [[ -n "$loaded" ]]; then podman rmi "$loaded" >/dev/null || true; fi
    rm -rf "$tmp"
}
trap cleanup EXIT
trap 'exit 1' INT TERM

runs "$(build moq-ros)/bin/moq-ros"

tarball=$(build tarball)
name=$(basename "$tarball" .tar.gz)
name=${name#*-}
install -m 644 "$tarball"/* "$out"
MOQ_ROS_BASE_URL="file://$out" MOQ_ROS_INSTALL_DIR="$tmp/bin" sh release/install.sh
runs "$tmp/bin/moq-ros"

if [[ -n "$linux" ]]; then
    # The oldest glibc that `nix/binary.nix` links for. JetPack 5 has it too.
    oldest=public.ecr.aws/docker/library/ubuntu:20.04
    runs podman run --rm --security-opt label=disable --volume "$tmp/bin:/opt:ro" "$oldest" /opt/moq-ros

    image=$out/${name/moq-ros/image}.tar.gz
    install -m 644 "$(build image)" "$image"
    loaded=$(podman load --quiet --input "$image")
    loaded=${loaded#Loaded image: }
    runs podman run --rm "$loaded"
fi

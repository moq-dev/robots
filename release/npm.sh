#!/usr/bin/env bash
# Pack `@moq/ros` and `@moq/ros-cockpit` into a folder, and use the tarballs from a project of their own.
# Needs `nix develop`. Linux also exercises the bundle in Chromium.
set -euo pipefail
out=$(mkdir -p "$1" && cd "$1" && pwd)
cd "$(dirname "$0")/.."

release/version.sh >/dev/null
bun install --frozen-lockfile
for package in ros cockpit; do
    rm -rf "js/$package/dist"
    bun run --cwd "js/$package" build
done
just test-tarballs "$out"
for tarball in "$out"/*.tgz; do npm pack --dry-run "$tarball"; done

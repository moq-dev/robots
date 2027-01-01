#!/usr/bin/env bash
# Pack `@moq/ros` and `@moq/ros-cockpit` into a folder, and use the tarballs from a project of their own.
# Needs `nix develop` on Linux.
set -euo pipefail
out=$(mkdir -p "$1" && cd "$1" && pwd)
cd "$(dirname "$0")/.."

release/version.sh >/dev/null
bun install --frozen-lockfile
for package in ros cockpit; do
    rm -rf "js/$package/dist"
    bun run --cwd "js/$package" build
    # npm would leave `workspace:^` in the manifest.
    (cd "js/$package" && bun pm pack --ignore-scripts --quiet --destination "$out")
done
for tarball in "$out"/*.tgz; do npm pack --dry-run "$tarball"; done

RIG_CHROME=$(nix shell --inputs-from . nixpkgs#chromium --command which chromium)
export RIG_CHROME
bun js/cockpit/scripts/tarballs.ts "$out"

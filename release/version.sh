#!/usr/bin/env bash
# Print the version that everything in this checkout releases as. Fails if they differ, or if a given tag names another.
set -euo pipefail
cd "$(dirname "$0")/.."

version=$(sed -n '/^\[workspace.package\]/,/^\[/s/^version = "\(.*\)"$/\1/p' Cargo.toml)
if ! [[ "$version" =~ ^[0-9]+\.[0-9]+\.[0-9]+$ ]]; then
    echo "version.sh: Cargo.toml has the version '$version', which isn't X.Y.Z" >&2
    exit 1
fi
for package in js/ros js/cockpit; do
    found=$(python3 -c 'import json, sys; print(json.load(sys.stdin)["version"])' <"$package/package.json")
    if [[ "$found" != "$version" ]]; then
        echo "version.sh: $package is $found, but Cargo.toml has $version" >&2
        exit 1
    fi
done
if [[ -n "${1:-}" && "$1" != "v$version" ]]; then
    echo "version.sh: the tag is $1, but the checkout is v$version" >&2
    exit 1
fi
echo "$version"

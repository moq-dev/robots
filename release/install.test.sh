#!/usr/bin/env bash
# `install.sh` against a release of a stand-in binary: what it installs, and what it refuses.
set -euo pipefail
cd "$(dirname "$0")"

tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT

case "$(uname -s)-$(uname -m)" in
    Linux-x86_64) name=moq-ros-linux-x86_64 ;;
    Linux-aarch64) name=moq-ros-linux-aarch64 ;;
    Darwin-arm64) name=moq-ros-darwin-aarch64 ;;
esac

# Release a `moq-ros` of this script.
release() {
    mkdir -p "$tmp/release" "$tmp/$name"
    printf '#!/bin/sh\n%s\n' "$1" >"$tmp/$name/moq-ros"
    chmod +x "$tmp/$name/moq-ros"
    tar -czf "$tmp/release/$name.tar.gz" -C "$tmp" "$name"
    (
        cd "$tmp/release"
        if command -v sha256sum >/dev/null 2>&1; then
            sha256sum "$name.tar.gz"
        else
            shasum -a 256 "$name.tar.gz"
        fi >"$name.tar.gz.sha256"
    )
}

install() {
    MOQ_ROS_BASE_URL="file://$tmp/release" MOQ_ROS_INSTALL_DIR="$tmp/bin" sh ./install.sh >"$tmp/log" 2>&1
}

fail() {
    echo "install.test.sh: $*" >&2
    cat "$tmp/log" >&2
    exit 1
}

# It has to fail for this reason, and leave what was installed.
refuses() {
    if install; then fail "installed $1"; fi
    grep -q "$2" "$tmp/log" || fail "refused $1 for another reason"
    test "$("$tmp/bin/moq-ros")" = one || fail "$1 replaced the installed binary"
    test "$(ls -A "$tmp/bin")" = moq-ros || fail "$1 left files behind"
}

release 'echo one'
install || fail "can't install"
test "$("$tmp/bin/moq-ros")" = one || fail "installed something else"

release 'echo two'
echo tampered >>"$tmp/release/$name.tar.gz"
refuses "a tampered tarball" "not the released"

release 'echo two'
: >"$tmp/release/$name.tar.gz.sha256"
refuses "a tarball with an empty checksum" "not the released"

rm "$tmp/release/$name.tar.gz.sha256"
refuses "a tarball without a checksum" "can't download"

release 'exit 1'
refuses "a binary that doesn't run here" "can't run here"

release 'echo two'
install || fail "can't upgrade"
test "$("$tmp/bin/moq-ros")" = two || fail "kept the old binary"

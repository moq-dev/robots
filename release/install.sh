#!/bin/sh
# Install the released `moq-ros` binary, after checking its SHA-256:
#
#     curl -fsSL https://github.com/moq-dev/robots/releases/latest/download/install.sh | sh
#
# These go after the pipe, as in `| MOQ_ROS_VERSION=v0.1.0 sh`:
#
# MOQ_ROS_VERSION      a release such as v0.1.0, instead of the latest
# MOQ_ROS_INSTALL_DIR  instead of ~/.local/bin
# MOQ_ROS_BASE_URL     a mirror of one release's files, instead of GitHub
set -eu

fail() {
    echo "install.sh: $*" >&2
    exit 1
}

fetch() {
    curl --proto '=https,file' --proto-redir '=https' --tlsv1.2 -fsSL --retry 3 "$1" -o "$2" ||
        fail "can't download $1"
}

sha256() {
    if command -v sha256sum >/dev/null 2>&1; then
        sha256sum "$1"
    else
        shasum -a 256 "$1"
    fi | cut -d ' ' -f 1
}

# A download that is cut short runs nothing, as the call is the last line.
main() {
    command -v curl >/dev/null 2>&1 || fail "curl is required"
    case "$(uname -s)-$(uname -m)" in
        Linux-x86_64) name=moq-ros-linux-x86_64 ;;
        Linux-aarch64 | Linux-arm64) name=moq-ros-linux-aarch64 ;;
        Darwin-arm64) name=moq-ros-darwin-aarch64 ;;
        *) fail "no release for $(uname -s) $(uname -m)" ;;
    esac

    releases=https://github.com/moq-dev/robots/releases
    version=${MOQ_ROS_VERSION:-latest}
    if [ "$version" = latest ]; then
        base=$releases/latest/download
    else
        base=$releases/download/$version
    fi
    base=${MOQ_ROS_BASE_URL:-$base}
    dir=${MOQ_ROS_INSTALL_DIR:-$HOME/.local/bin}

    tmp=$(mktemp -d)
    trap 'rm -rf "$tmp"' EXIT
    trap 'exit 1' HUP INT TERM
    fetch "$base/$name.tar.gz" "$tmp/$name.tar.gz"
    fetch "$base/$name.tar.gz.sha256" "$tmp/sha256"
    expected=$(cut -d ' ' -f 1 "$tmp/sha256")
    actual=$(sha256 "$tmp/$name.tar.gz")
    [ -n "$expected" ] && [ "$actual" = "$expected" ] ||
        fail "$name.tar.gz has SHA-256 $actual, not the released $expected"

    tar -xzf "$tmp/$name.tar.gz" -C "$tmp"
    installed=$("$tmp/$name/moq-ros" --version) ||
        fail "moq-ros can't run here. On Linux it needs glibc 2.31 or later. Elsewhere use ghcr.io/moq-dev/robots"

    # Rename into place, so that a running moq-ros keeps its file and a failure leaves the old one.
    mkdir -p "$dir"
    staged=$dir/.moq-ros.$$
    trap 'rm -rf "$tmp" "$staged"' EXIT
    cp "$tmp/$name/moq-ros" "$staged"
    chmod 755 "$staged"
    mv -f "$staged" "$dir/moq-ros"

    echo "installed $installed to $dir/moq-ros"
    case ":$PATH:" in
        *":$dir:"*) ;;
        *) echo "add $dir to your PATH to run it" ;;
    esac
}

main "$@"

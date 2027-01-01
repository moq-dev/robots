set shell := ["sh", "-eu", "-c"]

default:
    @just --list

# Run the on-demand ROS 2 transport benchmark. Use --smoke for a bounded 10 s harness check.
[positional-arguments]
bench-ros *args:
    python3 bench/run.py "$@"

check:
    quest check
    quest test --tier gate --all --tag check

prove:
    snek toolchain
    snek prove --check

[positional-arguments]
upload *args:
    #!/usr/bin/env bash
    set -euo pipefail
    if [ -n "${SNEK_R2_ENDPOINT:-}" ]; then
        exec snek upload "$@"
    fi
    if command -v bws >/dev/null 2>&1; then
        exec bws exec \
            -e SNEK_R2_ENDPOINT=SNEK_R2_ENDPOINT \
            -e SNEK_R2_BUCKET=SNEK_R2_BUCKET \
            -e SNEK_R2_ACCESS_KEY_ID=SNEK_R2_ACCESS_KEY_ID \
            -e SNEK_R2_SECRET_ACCESS_KEY=SNEK_R2_SECRET_ACCESS_KEY \
            -- snek upload "$@"
    fi
    echo "just upload: export SNEK_R2_* credentials or install bws" >&2
    exit 1

test:
    quest test --tier gate --all --tag test --no-cache

# Optional smoke check for a Linux host with a V4L2 camera and a hardware
# encoder. It lists supported device nodes and runs the ignored encoder probe.
test-video-hw:
    #!/usr/bin/env bash
    set -euo pipefail
    has_backend=0
    if ls /dev/dri/renderD* >/dev/null 2>&1; then has_backend=1; fi
    if ls /dev/nvidia* >/dev/null 2>&1; then has_backend=1; fi
    if ls /dev/nvhost-* >/dev/null 2>&1; then has_backend=1; fi
    test "$has_backend" = 1 || { echo "no supported hardware encoder device" >&2; exit 1; }
    if ls /dev/video* >/dev/null 2>&1; then
        echo "V4L2 nodes:"
        printf '  %s\n' /dev/video*
    else
        echo "no V4L2 camera nodes, running codec-only hardware smoke tests"
    fi
    cargo test -p moq-ros hardware_encoder_probe -- --ignored --nocapture

[positional-arguments]
test-crate crate:
    #!/usr/bin/env bash
    set -euo pipefail
    crate=$1
    out=".tmp/crates/$crate"
    snek fetch "$crate"
    snek rs emit "$crate" --out "$out/generated"
    rustc --edition=2024 --crate-type=lib --crate-name "$crate" "$out/generated/lib.rs" --out-dir "$out"
    rustc --edition=2024 --test "tests/$crate.rs" --extern "$crate=$out/lib$crate.rlib" -o "$out/test"
    "$out/test"
    snek js --out "$out/wasm32" "$crate"
    node "tests/$crate.mjs"

# Quest shares this dependency across both suites. A standalone just invocation builds it here.
build-js-sdk:
    bun install --frozen-lockfile
    bun run --cwd js/ros build

# Native MCP HTTP and stdio scenarios run under cargo test -p moq-ros --test mcp.
# The `@moq/ros` SDK against the Rust codecs, and against a live relay, bridge, and ROS 2 node. Every intermediate goes
# to its own directory, so this can run beside the other suites.
test-js-ros: build-js-sdk
    #!/usr/bin/env bash
    set -euo pipefail
    out=$(mktemp -d)
    trap 'kill $(jobs -p) 2>/dev/null || true; rm -rf "$out"' EXIT
    # Every call of the Rust codec tests, for the WASM build to repeat.
    parity() {
        snek fetch ros_cdr
        snek rs emit ros_cdr --out "$out/generated"
        rustc --edition=2024 --crate-type=lib --crate-name ros_cdr "$out/generated/lib.rs" --out-dir "$out"
        rustc --edition=2024 --test tests/ros_cdr.rs --extern "ros_cdr=$out/libros_cdr.rlib" -o "$out/ros_cdr"
        "$out/ros_cdr" --quiet
    }
    parity &
    parity=$!
    cargo build --locked -p moq-ros -p moq-ros-dds --bin moq-ros --example ros_peer &
    cargo=$!
    tsc -p js/ros
    wait "$parity"
    wait "$cargo"
    target=$(cargo metadata --locked --no-deps --format-version 1 | bun -e 'console.log((await Bun.stdin.json()).target_directory)')
    RIG_RELAY=$(command -v moq-relay) \
        RIG_BRIDGE="$target/debug/moq-ros" \
        RIG_PEER="$target/debug/examples/ros_peer" \
        ROS_CDR_PARITY="$out/parity.tsv" \
        bun test js/ros

# Build, pack, and run everything that `.github/workflows/release.yml` publishes, and publish none of it. Takes Podman on
# Linux, and leaves the files in .tmp/release.
release-dry-run:
    #!/usr/bin/env bash
    set -euo pipefail
    rm -rf .tmp/release
    trap 'kill $(jobs -p) 2>/dev/null || true' EXIT
    release/binary.sh .tmp/release &
    binary=$!
    release/npm.sh .tmp/release
    wait "$binary"
    if [ "$(uname -s)" = Linux ]; then release/bridge.sh .tmp/release; fi
    ls -l .tmp/release

[positional-arguments]
ci *args:
    quest check
    quest test --tier gate "$@"

# Both JS suites read the SDK built once by quest's setup step.
test-js-cockpit: build-js-sdk
    #!/usr/bin/env bash
    set -euo pipefail
    out=$(mktemp -d)
    trap 'rm -rf "$out"' EXIT
    cargo build --locked -p moq-ros -p moq-ros-dds --bin moq-ros --example ros_peer
    target=$(cargo metadata --locked --no-deps --format-version 1 | bun -e 'console.log((await Bun.stdin.json()).target_directory)')
    RIG_RELAY=$(command -v moq-relay)
    export RIG_BRIDGE="$target/debug/moq-ros" RIG_PEER="$target/debug/examples/ros_peer"
    RIG_CHROME=$(nix shell --inputs-from . nixpkgs#chromium --command which chromium)
    export RIG_RELAY RIG_CHROME
    bun run --cwd js/cockpit build
    bun run --cwd js/cockpit build:page
    tsc -p js/cockpit
    bun test js/cockpit
    just test-tarballs "$out"

# Exercise the same built libraries in CI and in the release dry run.
[positional-arguments]
test-tarballs out:
    #!/usr/bin/env bash
    set -euo pipefail
    out=$(mkdir -p "$1" && cd "$1" && pwd)
    for package in ros cockpit; do
        # npm would leave `workspace:^` in the manifest.
        (cd "js/$package" && bun pm pack --ignore-scripts --quiet --destination "$out")
    done
    if [[ "$(uname -s)" == Linux && -z "${RIG_CHROME:-}" ]]; then
        RIG_CHROME=$(nix shell --inputs-from . nixpkgs#chromium --command which chromium)
        export RIG_CHROME
    fi
    bun js/cockpit/scripts/tarballs.ts "$1"

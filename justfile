set shell := ["sh", "-eu", "-c"]

default:
    @just --list

# Run the on-demand ROS 2 transport benchmark. Use --smoke for a bounded 10 s harness check.
[positional-arguments]
bench-ros *args:
    python3 bench/run.py "$@"

# Record Jetson Orin NX encoder, GPU, and power samples during the video leg.
[positional-arguments]
bench-jetson *args:
    bash bench/jetson.sh "$@"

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

# The `@moq/ros` SDK against the Rust codecs, and against a live relay, bridge, and ROS 2 node. Every intermediate goes
# to its own directory, so this can run beside the other suites.
test-js-ros:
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
    bun run --cwd js/ros build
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

# Build a private workspace so the SDK's generated core is never swapped under another suite.
test-js-cockpit:
    #!/usr/bin/env bash
    set -euo pipefail
    out=$(mktemp -d)
    trap 'rm -rf "$out"' EXIT
    mkdir -p "$out/js/"{ros/test,cockpit,smoke}
    cp package.json tsconfig.json bun.lock snek.toml "$out"
    # snek enumerates sources through git ls-files, including untracked files.
    git init -q "$out"
    git ls-files -coz --exclude-standard -- rattle | tar --null -T - -cf - | tar -C "$out" -xf -
    ln -s "$PWD"/{schemas,tests} "$out"
    cp js/smoke/package.json "$out/js/smoke"
    cp -R js/ros/{src,scripts,*.json} "$out/js/ros"
    cp js/ros/test/rig.ts "$out/js/ros/test"
    cp -R js/cockpit/{src,test,*.json,index.html} "$out/js/cockpit"
    cargo build --locked -p moq-ros -p moq-ros-dds --bin moq-ros --example ros_peer
    target=$(cargo metadata --locked --no-deps --format-version 1 | bun -e 'console.log((await Bun.stdin.json()).target_directory)')
    RIG_RELAY=$(command -v moq-relay)
    export RIG_BRIDGE="$target/debug/moq-ros" RIG_PEER="$target/debug/examples/ros_peer"
    RIG_CHROME=$(nix shell --inputs-from . nixpkgs#chromium --command which chromium)
    export RIG_RELAY RIG_CHROME
    cd "$out"
    bun install --frozen-lockfile
    bun run --cwd js/ros build
    bun run --cwd js/cockpit build
    tsc -p js/cockpit
    bun test js/cockpit

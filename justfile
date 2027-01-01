set shell := ["sh", "-eu", "-c"]

default:
    @just --list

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

[positional-arguments]
ci *args:
    quest check
    quest test --tier gate "$@"

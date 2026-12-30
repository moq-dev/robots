set shell := ["sh", "-eu", "-c"]

default:
    @just --list

check:
    quest check
    quest test --tier gate --all --tag check

prove:
    snek toolchain
    snek prove --check

test:
    quest test --tier gate --all --tag test --no-cache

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

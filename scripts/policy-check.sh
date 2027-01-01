#!/usr/bin/env bash
# Repository policy that no compiler or linter enforces.
set -euo pipefail
cd "$(dirname "$0")/.."

fail=0
err() {
    echo "policy: $*" >&2
    fail=1
}

if [ -e .gitmodules ]; then
    err ".gitmodules is forbidden; depend on published moq-dev/moq packages"
fi
gen=$(git ls-files -- 'src/generated/**' '**/src/generated/**')
if [ -n "$gen" ]; then
    err "generated bindings must not be committed (use rs/moq-ros-rattle build.rs): $gen"
fi

forbidden='rclcpp|rclrs|r2r|webrtc|libwebrtc|webrtc-sys|gstreamer|gstreamer-[a-z0-9_-]+'
while IFS= read -r manifest; do
    [ -f "$manifest" ] || continue
    bad=$(sed 's/#.*//' "$manifest" | grep -En "^[[:space:]]*($forbidden)[[:space:]]*=|package[[:space:]]*=[[:space:]]*\"($forbidden)\"|\[[^]]*\.($forbidden)\]" || true)
    if [ -n "$bad" ]; then
        err "$manifest references forbidden dependency: $bad"
    fi
done <<EOF
$(git ls-files -co --exclude-standard -- 'Cargo.toml' '**/Cargo.toml')
EOF

if [ -f Cargo.lock ]; then
    bad=$(grep -En "^name = \"($forbidden)\"\$" Cargo.lock || true)
    if [ -n "$bad" ]; then
        err "Cargo.lock contains forbidden dependency: $bad"
    fi
fi

for crate in rattle/*; do
    [ -d "$crate" ] || continue
    while IFS= read -r rel; do
        [ -n "$rel" ] || continue
        top="${rel#"$crate"/}"
        top="${top%%/*}"
        case "$top" in
            README.md | snek.toml | src | specs | proofs | mir) ;;
            *) err "$crate/$top is not allowed inside a rattle crate (put fixtures under tests/fixtures/)" ;;
        esac
    done <<EOF
$(git ls-files -co --exclude-standard -- "$crate" | cut -d/ -f1-3 | sort -u)
EOF

    found_entry=0
    for rt in "$crate/src/lib.rt" "$crate/src/main.rt"; do
        [ -f "$rt" ] || continue
        found_entry=1
        code=$(sed 's|//.*||' "$rt")
        grep -Eq '^[[:space:]]*#!\[total\][[:space:]]*$' <<<"$code" || err "$rt must declare #![total]"
        grep -Eq '^[[:space:]]*#!\[never_panics\][[:space:]]*$' <<<"$code" || err "$rt must declare #![never_panics]"
    done
    [ "$found_entry" -eq 1 ] || err "$crate must have src/lib.rt or src/main.rt"

    allows="$crate/specs/Allows.antt"
    if [ ! -f "$allows" ]; then
        err "$allows is required"
    else
        stripped=$(sed 's/--.*//' "$allows")
        grep -Eq '""[[:space:]]*,[[:space:]]*no_more' <<<"$stripped" || err "$allows must set a fail-closed (\"\", no_more) default"
        if grep -Eq '(^|[^[:alnum:]_])unrestricted([^[:alnum:]_]|$)' <<<"$stripped"; then
            err "$allows must not use unrestricted"
        fi
    fi

    [ -f "$crate/README.md" ] || err "$crate/README.md is required"
done

exit "$fail"

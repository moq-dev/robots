#!/usr/bin/env bash
# Record NVENC, VIC, GPU load and board power on a Jetson Orin: an idle robot,
# one viewer of an encoded camera, then H.264 passthrough.
set -Eeuo pipefail

usage() {
    cat <<'USAGE'
usage: just bench-jetson [--duration SECONDS] [--output DIR]

Needs an aarch64 Jetson with tegrastats, podman, and an NVIDIA CDI spec.
USAGE
}

fail() {
    echo "bench-jetson: $*" >&2
    exit 2
}

duration=60
output=""
while (($#)); do
    case "$1" in
        --duration | --output)
            (($# >= 2)) || fail "$1 needs a value"
            if [[ "$1" == --duration ]]; then duration=$2; else output=$2; fi
            shift 2
            ;;
        -h | --help)
            usage
            exit 0
            ;;
        *)
            usage >&2
            fail "unknown argument $1"
            ;;
    esac
done

[[ "$(uname -m)" == aarch64 ]] || fail "a Jetson is required, and this host is $(uname -m)"
command -v tegrastats >/dev/null || fail "tegrastats is required, so run this on the Jetson itself"
if [[ ! -e /etc/cdi/nvidia.yaml && ! -e /var/run/cdi/nvidia.yaml ]]; then
    fail "no CDI spec, so run: sudo nvidia-ctk cdi generate --output=/etc/cdi/nvidia.yaml"
fi

cd "$(dirname "$0")/.."
[[ -n "$output" ]] || output=$(mktemp -d "${TMPDIR:-/tmp}/robots-jetson-XXXXXX")
mkdir -p "$output"
# Refuse here, before this run's samples can replace an earlier run's.
[[ -z "$(ls -A "$output")" ]] || fail "$output is not empty"
log=$(mktemp "${TMPDIR:-/tmp}/tegrastats-XXXXXX")

tegrastats --interval 500 > >(exec python3 bench/tegrastats.py record "$log") &
stats_pid=$!
cleanup() {
    kill "$stats_pid" 2>/dev/null || true
    wait "$stats_pid" 2>/dev/null || true
    rm -f "$log"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

# A failed cell must not cost the hardware numbers of the cells that passed.
status=0
# Every bridge gets the same hardware, and uses it only if it knows how.
BENCH_DEVICE_ARGS='["--device", "nvidia.com/gpu=all"]' python3 bench/run.py \
    --scenario idle-fleet --scenario fanout --viewers 1 --scenario latched-video \
    --duration "$duration" --output "$output" || status=$?
cp "$log" "$output/tegrastats.jsonl"
[[ -f "$output/results.json" ]] || exit "$status"
python3 bench/tegrastats.py summarize "$log" "$output"
exit "$status"

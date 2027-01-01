#!/usr/bin/env bash
# Rewrites captures.jsonl on an x86-64 host with podman: `tests/fixtures/ros_cdr/jazzy/xcdr2/capture.sh`.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
if [ "${1:-}" != inside ]; then
    exec podman run --rm -v "$here:/fixtures" docker.io/library/ros:jazzy-ros-base /fixtures/capture.sh inside
fi

ros=/opt/ros/jazzy
apt-get update -qq >/dev/null
apt-get install -qq -y ros-jazzy-cyclonedds >/dev/null
export LD_LIBRARY_PATH="$ros/lib:$ros/lib/x86_64-linux-gnu"
build=$(mktemp -d)
cd "$build"
for extensibility in final appendable; do
    mkdir -p "$extensibility"
    "$ros/bin/idlc" -x "$extensibility" -o "$extensibility" /fixtures/types.idl
    gcc -O1 -I"$extensibility" -I"$ros/include" -I"$ros/include/CycloneDDS" /fixtures/cyclone.c "$extensibility/types.c" \
        -L"$ros/lib" -L"$ros/lib/x86_64-linux-gnu" -lddsc -o "$extensibility/cyclone"
    delimited=0
    if [ "$extensibility" = appendable ]; then delimited=1; fi
    g++ -std=c++17 -O1 -DDELIMITED="$delimited" -I"$ros/include/fastcdr" -I"$ros/include/fastrtps" -I"$ros/include" \
        /fixtures/fastdds.cpp -L"$ros/lib" -lfastrtps -lfastcdr -o "$extensibility/fastdds"
    "./$extensibility/cyclone" >>captures.txt
    "./$extensibility/fastdds" >>captures.txt
done
python3 - captures.txt /fixtures/values.json /fixtures/captures.jsonl <<'PYTHON'
import json
import sys

captures, values, output = sys.argv[1:]
values = json.load(open(values))
with open(output, "w") as out:
    for line in open(captures):
        vendor, name, frame = line.split()
        # As the codec writes it, so that a test can compare the text.
        value = json.dumps(values[name], ensure_ascii=False, separators=(",", ":")).replace("e+", "e")
        out.write(f'{{"vendor": "{vendor}", "type": "{name}", "hex": "{frame}", "json": {value}}}\n')
PYTHON

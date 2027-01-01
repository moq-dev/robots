#!/usr/bin/env bash
# Reproducible Jazzy -> moq-ros up -> moq-relay -> moq-ros join -> Humble
# integration test. The relay and bridge binaries are deliberately injected so
# this script exercises the exact committed build on any container engine.
set -Eeuo pipefail

ENGINE="${CONTAINER_ENGINE:-podman}"
JAZZY_IMAGE="${JAZZY_IMAGE:-docker.io/ros:jazzy-ros-core}"
HUMBLE_IMAGE="${HUMBLE_IMAGE:-docker.io/ros:humble-ros-core}"
ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
RELAY_URL="${RELAY_URL:-http://127.0.0.1:4443}"
MOQ_ROS_BIN="${MOQ_ROS_BIN:-$(command -v moq-ros || true)}"
MOQ_RELAY_COMMAND="${MOQ_RELAY_COMMAND:-moq-relay --listen 0.0.0.0:4443}"

if [[ -z "$MOQ_ROS_BIN" || ! -x "$MOQ_ROS_BIN" ]]; then
    echo "MOQ_ROS_BIN must point to the moq-ros binary built from this checkout" >&2
    exit 2
fi
command -v "$ENGINE" >/dev/null || {
    echo "$ENGINE is required" >&2; exit 2
}
command -v bash >/dev/null

# Keep the integration fixture tied to the canonical command wire contract.
# Lease JSON must never regain a twist variant. Motion uses the separate
# lease_epoch || raw CDR cmd_vel track documented by the schema.
python3 - "$PWD/schemas/ros-command.v1.schema.json" <<'PY'
import json
import sys

schema = json.load(open(sys.argv[1], encoding="utf-8"))
kinds = schema["properties"]["kind"]["enum"]
assert "twist" not in kinds
description = schema["description"]
assert "8-byte little-endian" in description
assert "raw CDR geometry_msgs/msg/Twist" in description
PY

relay_pid=""
jazzy_container=""
humble_container=""
cleanup() {
    set +e
    [[ -n "$relay_pid" ]] && kill "$relay_pid" 2>/dev/null
    [[ -n "$jazzy_container" ]] && "$ENGINE" rm -f "$jazzy_container" >/dev/null 2>&1
    [[ -n "$humble_container" ]] && "$ENGINE" rm -f "$humble_container" >/dev/null 2>&1
}
trap cleanup EXIT INT TERM

echo "Using $ENGINE with $JAZZY_IMAGE and $HUMBLE_IMAGE"
env -u MOQ_RELAY_COMMAND -u MOQ_ROS_BIN bash -lc "$MOQ_RELAY_COMMAND" \
    >/tmp/moq-ros-interoperability-relay.log 2>&1 &
relay_pid=$!
for _ in {1..30}; do
    if ! kill -0 "$relay_pid" 2>/dev/null; then
        cat /tmp/moq-ros-interoperability-relay.log >&2
        exit 1
    fi
    if (exec 3<>/dev/tcp/127.0.0.1/4443) 2>/dev/null; then
        exec 3>&-; break
    fi
    sleep 1
done

jazzy_container=$($ENGINE run -d --rm --network host -e ROS_DOMAIN_ID="$ROS_DOMAIN_ID" "$JAZZY_IMAGE" bash -lc '
  set -e
  source /opt/ros/jazzy/setup.bash
  ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.25}, angular: {z: 0.1}}" --rate 2 &
  ros2 topic pub /tf_static tf2_msgs/msg/TFMessage "{transforms: []}" \
    --qos-durability transient_local --once
  tail -f /dev/null
')
humble_container=$($ENGINE run -d --rm --network host -e ROS_DOMAIN_ID="$ROS_DOMAIN_ID" "$HUMBLE_IMAGE" tail -f /dev/null)

echo "Starting bridge from $MOQ_ROS_BIN"
AMENT_PREFIX_PATH="${AMENT_PREFIX_PATH:-}" ROS_DOMAIN_ID="$ROS_DOMAIN_ID" \
    "$MOQ_ROS_BIN" up "$RELAY_URL" >/tmp/moq-ros-interoperability-up.log 2>&1 &
up_pid=$!
trap 'kill "$up_pid" 2>/dev/null || true; cleanup' EXIT INT TERM
sleep 2
AMENT_PREFIX_PATH="${AMENT_PREFIX_PATH:-}" ROS_DOMAIN_ID="$ROS_DOMAIN_ID" \
    "$MOQ_ROS_BIN" join "$RELAY_URL" --prefix /interop >/tmp/moq-ros-interoperability-join.log 2>&1 &
join_pid=$!
sleep 3

echo "Checking zero-ROS remote CLI commands"
AMENT_PREFIX_PATH="" "$MOQ_ROS_BIN" topic list "$RELAY_URL" --types --qos --json >/tmp/moq-ros-topic-list.json
AMENT_PREFIX_PATH="" "$MOQ_ROS_BIN" topic info "$RELAY_URL" /cmd_vel --json >/tmp/moq-ros-topic-info.json
AMENT_PREFIX_PATH="" "$MOQ_ROS_BIN" topic echo "$RELAY_URL" /cmd_vel --once --json >/tmp/moq-ros-topic-echo.ndjson
AMENT_PREFIX_PATH="" "$MOQ_ROS_BIN" topic hz "$RELAY_URL" /cmd_vel --window 2 --json >/tmp/moq-ros-topic-hz.json
AMENT_PREFIX_PATH="" "$MOQ_ROS_BIN" graph "$RELAY_URL" --json >/tmp/moq-ros-graph.json
AMENT_PREFIX_PATH="" "$MOQ_ROS_BIN" topic pub "$RELAY_URL" /cmd_vel geometry_msgs/msg/Twist \
    '{"linear":{"x":0.01,"y":0.0,"z":0.0},"angular":{"x":0.0,"y":0.0,"z":0.01}}' --once --lease \
    --command-path .ros/cmd/interop --json >/tmp/moq-ros-topic-pub.json
# Without --lease a motion publish must fail before it claims or sends anything.
status=0
AMENT_PREFIX_PATH="" "$MOQ_ROS_BIN" topic pub "$RELAY_URL" /cmd_vel geometry_msgs/msg/Twist '{}' --once \
    --command-path .ros/cmd/interop --json >/tmp/moq-ros-topic-pub-unleased.out 2>&1 || status=$?
[[ "$status" == 2 ]]
grep -q 'requires --lease' /tmp/moq-ros-topic-pub-unleased.out
grep -q '"/cmd_vel"' /tmp/moq-ros-topic-list.json
grep -q 'geometry_msgs/msg/Twist' /tmp/moq-ros-topic-info.json
grep -q '"linear"' /tmp/moq-ros-topic-echo.ndjson
python3 - <<'PY'
import json

graph = json.load(open('/tmp/moq-ros-graph.json', encoding='utf-8'))
assert any(robot.get('prefix') == 'ros' or robot.get('prefix', '').endswith('/ros') for robot in graph['robots'])
hz = json.load(open('/tmp/moq-ros-topic-hz.json', encoding='utf-8'))
assert hz['rate_hz'] > 0
PY
grep -q '"published":true' /tmp/moq-ros-topic-pub.json

echo "Checking Humble subscribers for /interop/cmd_vel and /interop/tf_static"
$ENGINE exec "$humble_container" bash -lc '
  set -e
  source /opt/ros/humble/setup.bash
  timeout 20 ros2 topic echo /interop/cmd_vel geometry_msgs/msg/Twist --once >/tmp/cmd_vel.out
  timeout 20 ros2 topic echo /interop/tf_static tf2_msgs/msg/TFMessage \
    --qos-durability transient_local --once >/tmp/tf_static.out
  grep -q "linear" /tmp/cmd_vel.out
  grep -q "transforms" /tmp/tf_static.out
'

kill "$join_pid" "$up_pid" 2>/dev/null || true
echo "Jazzy -> moq-ros up -> moq-relay -> moq-ros join -> Humble CDR, /tf_static, and /cmd_vel round-trip passed"

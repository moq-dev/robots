#!/usr/bin/env bash
# Run with a native moq-ros build and moq-relay 0.22.6. Set TURTLESIM_IMAGE
# to a ros:jazzy-ros-base image with ros-jazzy-turtlesim installed for offline use.
set -Eeuo pipefail
engine=${CONTAINER_ENGINE:-podman}
distro=${ROS_DISTRO:-jazzy}
# Domains 10 to 99 belong to the tests that claim one at random.
domain=${ROS_DOMAIN_ID:-6}
joined=${JOIN_DOMAIN_ID:-7}
[[ "$domain" != "$joined" ]] || {
    echo "Use two distinct ROS domains" >&2; exit 2
}
tmp=$(mktemp -d)
container=
cleanup() {
    if [[ -n "$container" ]]; then "$engine" rm -f --time 0 "$container" >/dev/null || true; fi
    rm -rf "$tmp"
}
trap cleanup EXIT
image=${TURTLESIM_IMAGE:-docker.io/library/ros:$distro-ros-base}
container=$("$engine" run -d --rm --network host -e ROS_DOMAIN_ID="$domain" \
    -e QT_QPA_PLATFORM=offscreen "$image" tail -f /dev/null)
if [[ -z "${TURTLESIM_IMAGE:-}" ]]; then
    "$engine" exec "$container" bash -ec "apt-get update && apt-get install -y ros-$distro-turtlesim"
fi
mkdir "$tmp/share"
"$engine" cp "$container:/opt/ros/$distro/share/." "$tmp/share"
"$engine" exec -d "$container" bash -ec "source /opt/ros/$distro/setup.bash; exec ros2 run turtlesim turtlesim_node" >/dev/null
python3 -u - "$engine" "$container" "$tmp" "$domain" "$joined" "$distro" <<'PY'
import contextlib, json, os, re, signal, subprocess, sys, threading
engine, container, prefix, domain, joined, distro = sys.argv[1:]
bridge = os.environ.get("MOQ_ROS_BIN", "target/debug/moq-ros")
relay = os.environ.get("MOQ_RELAY_BIN", "moq-relay")
env = {k:v for k,v in os.environ.items() if not k.startswith("MOQ_") and k != "AMENT_PREFIX_PATH"}

@contextlib.contextmanager
def start(cmd, ready, **overrides):
    event = threading.Event()
    lines = []
    with subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                          text=True, env={**env,**overrides}) as child:
        def read():
            for line in child.stdout:
                if ready in line:
                    lines.append(line)
                    event.set()
                elif not event.is_set():
                    lines.append(line)
                elif cmd[0] == bridge and "skipping" not in line:
                    print(line, file=sys.stderr, end="")
            event.set()
        reader = threading.Thread(target=read, daemon=True)
        reader.start()
        try:
            if not event.wait(20) or child.poll() is not None:
                raise RuntimeError("".join(lines))
            yield lines[-1], child
        finally:
            child.terminate()
            child.wait(timeout=15)
            reader.join()

def cli(kind, op, *args):
    return subprocess.check_output([bridge,kind,op,url,*args], env=env, text=True, timeout=40).strip()

def ros(*args, graph=joined):
    response = subprocess.run([engine, "exec", "-e", f"ROS_DOMAIN_ID={graph}", container,
        "bash", "-ec", f'source /opt/ros/{distro}/setup.bash; exec timeout 25 ros2 "$@"',
        "ros2", *args], capture_output=True, text=True, timeout=30)
    assert response.returncode == 0, response
    return response.stdout

with contextlib.ExitStack() as stack:
    line, _ = stack.enter_context(start([relay, "--listen-tcp-bind", "127.0.0.1:0",
        "--auth-public", ""], "listening (tcp)", RUST_LOG="info"))
    url = "tcp://" + re.search(r"127\.0\.0\.1:\d+",line)[0]
    stack.enter_context(start([bridge,"up",url,"--msg-path",prefix],"up connected",ROS_DOMAIN_ID=domain))
    reset = cli("service","call","/reset","{}")
    assert json.loads(reset) == {}, reset
    print("/reset",reset)
    spawn = cli("service","call","/spawn",'{"x":2.0,"y":3.0,"theta":0.0,"name":"m1"}')
    assert json.loads(spawn) == {"name":"m1"}, spawn
    print("/spawn",spawn)
    action = "/turtle1/rotate_absolute"
    events = cli("action","send_goal",action,'{"theta":1.0}').splitlines()
    feedback = [json.loads(event)["remaining"] for event in events[:-1]]
    assert len(feedback) >= 2 and abs(feedback[-1]) < abs(feedback[0]), feedback
    assert abs(json.loads(events[-1])["delta"] + 1) < 0.05, events[-1]
    print(action, len(feedback), "feedback frames", events[0], events[-1])
    assert {"/reset","/spawn"} <= {s["name"] for s in json.loads(cli("service","list"))}
    assert action in {a["name"] for a in json.loads(cli("action","list"))}
    stale = subprocess.run([bridge,"service","call",url,"/reset","--lease-epoch","999"],
        capture_output=True, env=env, text=True, timeout=25)
    assert stale.returncode and '"STALE_FENCE"' in stale.stderr and '"lease_epoch":0' in stale.stderr, stale
    print("STALE_FENCE with fresh lease")
    def python_node(script):
        return [engine,"exec","-e",f"ROS_DOMAIN_ID={joined}",container,"bash","-ec",
            f'source /opt/ros/{distro}/setup.bash; exec timeout 45 python3 -u -c "$1"',
            "rpc",script]

    # Claim just /spawn natively before join. A duplicate remote execution
    # would reserve the name on Turtlesim and break the later /spawn call.
    native = """
import rclpy
from turtlesim.srv import Spawn
rclpy.init()
node = rclpy.create_node("native_spawn")
served = False
def spawn(req, response):
    global served
    served = True
    response.name = "native"
    return response
server = node.create_service(Spawn, "/proxy/spawn", spawn)
print("native ready")
while not served:
    rclpy.spin_once(node)
node.destroy_node()
rclpy.shutdown()
"""
    join = [bridge,"join",url,"--prefix","/proxy"]
    with start(python_node(native), "native ready") as (_, server):
        _, owner = stack.enter_context(start(join, "rr/proxy/spawnReply yielding to native server", ROS_DOMAIN_ID=joined))
        spawn_args = ("service","call","/proxy/spawn","turtlesim/srv/Spawn",
                      "{x: 3.0, y: 3.0, theta: 0.0, name: native_only}")
        assert "name='native'" in ros(*spawn_args)
        assert server.wait(timeout=10) == 0
    assert "name='native_only'" in ros(*spawn_args)
    print("Native /spawn precedence, then proxy promotion")

    controls = """
import rclpy
from turtlesim.action import RotateAbsolute
from action_msgs.srv import CancelGoal
rclpy.init()
node = rclpy.create_node("check_unknown_goals")
base = "/proxy/turtle1/rotate_absolute/_action/"
result = RotateAbsolute.Impl.GetResultService
def call(service, path, request):
    client = node.create_client(service, base + path)
    assert client.wait_for_service(timeout_sec=5), path
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=5)
    assert future.done(), path
    return future.result()
req = result.Request()
req.goal_id.uuid = [42] * 16
assert call(result, "get_result", req).status == 0
for target, code in [(42, 2), (0, 0)]:
    req = CancelGoal.Request()
    req.goal_info.goal_id.uuid = [target] * 16
    reply = call(CancelGoal, "cancel_goal", req)
    assert reply.return_code == code and not reply.goals_canceling, reply
node.destroy_node()
rclpy.shutdown()
print("Unknown GetResult, CancelGoal and idle cancel-all answered")
"""
    stack.enter_context(start(join, "rr/proxy"+action+"/_action/send_goalReply yielding to peer bridge", ROS_DOMAIN_ID=joined))
    subprocess.run(python_node(controls), check=True, timeout=30)
    owner.send_signal(signal.SIGTERM)
    assert owner.wait(timeout=5) == 0
    subprocess.run(python_node(controls), check=True, timeout=30)
    print("SIGTERM promoted standby")

    response = ros("service","call","/proxy/reset","std_srvs/srv/Empty","{}")
    assert "Empty_Response()" in response, response
    print("/proxy/reset",response.strip().splitlines()[-1])
    result = ros("action","send_goal","/proxy"+action,"turtlesim/action/RotateAbsolute","{theta: 0.6}","--feedback")
    assert "remaining:" in result and "status: SUCCEEDED" in result, result
    print("/proxy"+action, result.strip().splitlines()[-1])
    # The second request must reach Turtlesim while it is still executing
    # the first goal. A serialized proxy would report two successes.
    preempt = """
import rclpy
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatusArray
from turtlesim.action import RotateAbsolute
rclpy.init()
node = rclpy.create_node("check_rpc_preemption")
client = ActionClient(node, RotateAbsolute, "/proxy/turtle1/rotate_absolute")
reports = []
def report(msg):
    reports.append({bytes(g.goal_info.goal_id.uuid): g.status for g in msg.status_list})
sub = node.create_subscription(GoalStatusArray, "/proxy/turtle1/rotate_absolute/_action/status", report, 10)
assert client.wait_for_server(timeout_sec=10)
def wait(future):
    rclpy.spin_until_future_complete(node, future, timeout_sec=10)
    assert future.done()
    return future.result()
def send(theta):
    goal = wait(client.send_goal_async(RotateAbsolute.Goal(theta=theta)))
    assert goal.accepted
    return bytes(goal.goal_id.uuid), goal.get_result_async()
a, first = send(-2.4)
b, second = send(0.6)
statuses = (wait(first).status, wait(second).status)
assert statuses == (6, 4), statuses
assert any(a in r and b in r for r in reports), reports
print("Concurrent proxy goals ABORTED then SUCCEEDED")
"""
    subprocess.run([engine,"exec","-e",f"ROS_DOMAIN_ID={joined}",container,"bash","-ec",
        f'source /opt/ros/{distro}/setup.bash; exec timeout 30 python3 -c "$1"',
        "preempt",preempt], check=True, timeout=35)
    # Subscribe before starting the goal so we observe the transition even
    # when the action server evicts its completed goals immediately.
    observer = """
import rclpy
from action_msgs.msg import GoalStatusArray
rclpy.init()
node = rclpy.create_node("check_rpc_cancellation")
def observe(msg):
    for goal in msg.status_list:
        print(goal.status, flush=True)
        if goal.status == 5:
            raise SystemExit(0)
sub = node.create_subscription(GoalStatusArray, "/turtle1/rotate_absolute/_action/status", observe, 10)
while not sub.get_publisher_count():
    rclpy.spin_once(node, timeout_sec=0.1)
print("ready", flush=True)
rclpy.spin(node)
"""
    with subprocess.Popen([engine,"exec",container,"bash","-ec",
            f'source /opt/ros/{distro}/setup.bash; exec timeout 30 python3 -c "$1"',
            "observe",observer], stdout=subprocess.PIPE, text=True) as monitor:
        assert monitor.stdout.readline().strip() == "ready"
        with subprocess.Popen([bridge,"action","send_goal",url,action,'{"theta":-2.4}'],
                env=env,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True) as goal:
            try:
                assert "remaining" in json.loads(goal.stdout.readline())
                goal.send_signal(signal.SIGINT)
                out,err = goal.communicate(timeout=15)
                assert goal.returncode and '"CANCELLED"' in err, (goal.returncode,err,out[-300:])
            finally:
                if goal.poll() is None: goal.terminate()
        status,_ = monitor.communicate(timeout=30)
        assert monitor.returncode == 0 and "5" in status.splitlines(), status
    print("Ctrl-C CANCELLED, Turtlesim status 5")
    stack.enter_context(start([bridge,"join",url,"--prefix","/loop"],"join connected",ROS_DOMAIN_ID=domain))
    response = ros("service","call","/loop/reset","std_srvs/srv/Empty","{}",graph=domain)
    assert "Empty_Response()" in response, response
    for kind in ("service","action"):
        entries = json.loads(cli(kind,"list"))
        assert entries and not any(e["name"].startswith("/loop/") for e in entries), entries
    print("Same-domain /loop/reset succeeded without re-advertising proxy endpoints")
PY

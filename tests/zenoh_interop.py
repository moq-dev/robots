"""Run in nix develop after cargo build -p moq-ros and bun run --cwd js/ros build.

Set ZENOH_IMAGE to reuse a Jazzy ROS image with rmw_zenoh_cpp, example_interfaces
and tf2_msgs already installed. The robot publishes /tf_static before up starts.
"""
import contextlib
import os
import queue
import re
import signal
import socket
import subprocess
import tempfile
import threading
import uuid

engine = os.environ.get("CONTAINER_ENGINE", "podman")
image = os.environ.get("ZENOH_IMAGE")
bridge = os.environ.get("MOQ_ROS_BIN", "target/debug/moq-ros")
# Domains 10 to 99 belong to the tests that claim one at random.
DDS_DOMAIN_ID = os.environ.get("DDS_DOMAIN_ID", "8")
name = "robots-zenoh-" + uuid.uuid4().hex
env = {k: v for k, v in os.environ.items() if not k.startswith("MOQ_")}
env.pop("AMENT_PREFIX_PATH", None)

robot = """
import rclpy
from rclpy.action import ActionServer
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import TransformStamped, Twist
from example_interfaces.srv import AddTwoInts
from example_interfaces.action import Fibonacci
rclpy.init()
node = rclpy.create_node("zenoh_robot")
def command(msg):
    if msg.linear.x == 0.125:
        print("received Twist")
node.create_subscription(Twist, "/cmd_vel", command, 10)
chatter = node.create_publisher(String, "/robot/chat", 10)
node.create_timer(0.1, lambda: chatter.publish(String(data="hello")))
latched = node.create_publisher(TFMessage, "/tf_static",
    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
latched.publish(TFMessage(transforms=[TransformStamped(child_frame_id="base")]))
camera = node.create_publisher(TFMessage, "/tf_static",
    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
camera.publish(TFMessage(transforms=[TransformStamped(child_frame_id="camera")]))
def add(req, res):
    res.sum = req.a + req.b
    return res
node.create_service(AddTwoInts, "/robot/add", add)
def fib(handle):
    values = [0, 1]
    for _ in range(handle.request.order):
        values.append(values[-1] + values[-2])
        handle.publish_feedback(Fibonacci.Feedback(sequence=values))
    handle.succeed()
    return Fibonacci.Result(sequence=values)
server = ActionServer(node, Fibonacci, "/robot/fib", fib)
print("robot ready")
try:
    rclpy.spin(node)
except rclpy.executors.ExternalShutdownException:
    pass
"""

operator = """
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from example_interfaces.srv import AddTwoInts
from example_interfaces.action import Fibonacci
rclpy.init()
node = rclpy.create_node("check_operator")
chat, tf, feedback = [], [], []
node.create_subscription(String, "/proxy/robot/chat", lambda msg: chat.append(msg.data), 10)
node.create_subscription(TFMessage, "/proxy/tf_static",
    lambda msg: tf.append(msg.transforms[0].child_frame_id),
    QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
while not chat or len(set(tf)) < 2:
    rclpy.spin_once(node)
assert chat[0] == "hello" and set(tf) == {"base", "camera"}, (chat, tf)
late = set()
node.create_subscription(TFMessage, "/proxy/tf_static",
    lambda msg: late.add(msg.transforms[0].child_frame_id),
    QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
while len(late) < 2:
    rclpy.spin_once(node)
assert late == {"base", "camera"}, late
print("operator received live and latched topics")
def wait(f):
    rclpy.spin_until_future_complete(node, f)
    return f.result()
add = node.create_client(AddTwoInts, "/proxy/robot/add")
add.wait_for_service()
assert wait(add.call_async(AddTwoInts.Request(a=17,b=25))).sum == 42
print("operator received service reply")
fib = ActionClient(node, Fibonacci, "/proxy/robot/fib")
fib.wait_for_server()
handle = wait(fib.send_goal_async(Fibonacci.Goal(order=5),
    feedback_callback=lambda f: feedback.append(list(f.feedback.sequence))))
assert handle.accepted
result = wait(handle.get_result_async())
assert result.status == 4 and list(result.result.sequence) == [0,1,1,2,3,5,8], result
assert feedback and feedback[0][:2] == [0,1], feedback
print("operator received action feedback and result")
node.destroy_node()
rclpy.shutdown()
"""


@contextlib.contextmanager
def start(cmd, ready, observe=None, **extra):
    lines = queue.Queue()
    with subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                          env={**env, **extra}, text=True) as child:
        def read():
            for line in child.stdout:
                print(line, end="", flush=True)
                if observe:
                    observe(line)
                if ready in line:
                    lines.put(line)
            lines.put(None)

        reader = threading.Thread(target=read, daemon=True)
        reader.start()
        try:
            line = lines.get(timeout=30)
            if not line:
                raise RuntimeError(f"{cmd[0]} stopped before {ready}")
            yield line
        finally:
            child.terminate()
            child.wait(timeout=15)


def run(*args):
    subprocess.run(args, check=True, timeout=90, env=env)


def port():
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return str(sock.getsockname()[1])


def stop(signum, _frame):
    raise SystemExit(128 + signum)


signal.signal(signal.SIGTERM, stop)
if "RIG_CHROME" not in env:
    env["RIG_CHROME"] = subprocess.check_output([
        "nix", "shell", "--inputs-from", ".", "nixpkgs#chromium", "--command", "which", "chromium"
    ], text=True).strip()

with contextlib.ExitStack() as stack:
    prefix = stack.enter_context(tempfile.TemporaryDirectory())
    if not image:
        image = "localhost/" + name
        subprocess.run([engine, "build", "-t", image, "-f", "-", prefix], check=True,
                       input=b"""FROM docker.io/library/ros:jazzy-ros-base
RUN apt-get update && apt-get install -y --no-install-recommends ros-jazzy-rmw-zenoh-cpp ros-jazzy-example-interfaces ros-jazzy-tf2-msgs
""")
        stack.callback(run, engine, "rmi", image)
    # Reserve the default router endpoint only on loopback. No multicast
    # reaches other ROS nodes from the robot container.
    stack.callback(subprocess.run, [engine, "rm", "--force", "--ignore", name])
    stack.enter_context(start([engine, "run", "--rm", "--name", name, "-p", "127.0.0.1:7447:7447",
        "-e", "RMW_IMPLEMENTATION=rmw_zenoh_cpp", "-e", "ROS_DOMAIN_ID=78", image,
        "/opt/ros/jazzy/lib/rmw_zenoh_cpp/rmw_zenohd"], "Started Zenoh router"))
    run(engine, "cp", name + ":/opt/ros/jazzy/share", prefix)
    received = threading.Event()
    def observe(line):
        if "received Twist" in line:
            received.set()
    stack.enter_context(start([engine, "exec", name, "bash", "-ec",
        'source /opt/ros/jazzy/setup.bash; exec python3 -u -c "$1"', "robot", robot], "robot ready", observe))
    web = port()
    line = stack.enter_context(start(["moq-relay", "--listen-tcp-bind", "127.0.0.1:0",
        "--web-http-listen", "127.0.0.1:" + web, "--auth-public", ""], "listening (tcp)", RUST_LOG="info", NO_COLOR="1"))
    url = "tcp://" + re.search(r"127\.0\.0\.1:\d+", line)[0]
    stack.enter_context(start([bridge, "up", url, "--rmw", "zenoh"], "up connected",
                              AMENT_PREFIX_PATH=prefix, ROS_DOMAIN_ID="78"))
    stack.enter_context(start([bridge, "join", url, "--rmw", "dds", "--prefix", "/proxy"],
                              "join connected", AMENT_PREFIX_PATH=prefix, ROS_DOMAIN_ID=DDS_DOMAIN_ID))
    run("bun", "tests/zenoh_browser.mjs", "http://127.0.0.1:" + web + "/")
    stack.callback(subprocess.run, [engine, "rm", "--force", "--ignore", name+"-dds"])
    run(engine, "run", "--rm", "--name", name+"-dds", "--network", "host",
        "-e", "RMW_IMPLEMENTATION=rmw_fastrtps_cpp", "-e", f"ROS_DOMAIN_ID={DDS_DOMAIN_ID}",
        "-e", "FASTDDS_BUILTIN_TRANSPORTS=UDPv4", image, "python3", "-u", "-c", operator)
    # A second domain on the same router exercises the native Zenoh join
    # path and auto selection, without a DDS participant in that domain.
    stack.enter_context(start([bridge, "join", url, "--rmw", "auto", "--prefix", "/proxy"],
                              "join connected", AMENT_PREFIX_PATH=prefix, ROS_DOMAIN_ID="80"))
    run(engine, "exec", "-e", "ROS_DOMAIN_ID=80", name, "bash", "-ec",
        'source /opt/ros/jazzy/setup.bash; exec python3 -u -c "$1"', "zenoh", operator)

    # With two proxies only one may answer controls unknown to both.
    stack.enter_context(start([bridge, "join", url, "--rmw", "zenoh", "--prefix", "/proxy"],
                              "join connected", AMENT_PREFIX_PATH=prefix, ROS_DOMAIN_ID="80"))
    controls = """
import rclpy
from example_interfaces.action import Fibonacci
from action_msgs.srv import CancelGoal
rclpy.init()
node = rclpy.create_node("check_controls")
base = "/proxy/robot/fib/_action/"
while node.count_publishers(base + "status") < 2:
    rclpy.spin_once(node, timeout_sec=0.1)
def call(service, path, req):
    client = node.create_client(service, base + path)
    client.wait_for_service()
    future = client.call_async(req)
    rclpy.spin_until_future_complete(node, future)
    return future.result()
result = Fibonacci.Impl.GetResultService
req = result.Request()
req.goal_id.uuid = [42] * 16
assert call(result, "get_result", req).status == 0
for target, code in [(42, 2), (0, 0)]:
    req = CancelGoal.Request()
    req.goal_info.goal_id.uuid = [target] * 16
    reply = call(CancelGoal, "cancel_goal", req)
    assert reply.return_code == code and not reply.goals_canceling, reply
print("overlapping proxies answered unknown goal and idle cancel-all")
node.destroy_node()
rclpy.shutdown()
"""
    run(engine, "exec", "-e", "ROS_DOMAIN_ID=80", name, "bash", "-ec",
        'source /opt/ros/jazzy/setup.bash; exec python3 -u -c "$1"', "controls", controls)
    # No local AMENT installation or --msg-path on the operator.
    run(bridge, "topic", "pub", url, "/cmd_vel", "geometry_msgs/msg/Twist",
        '{"linear":{"x":0.125,"y":0,"z":0},"angular":{"x":0,"y":0,"z":0}}',
        "--once", "--lease", "--command-path", ".ros/cmd/interop", "--json")
    assert received.wait(timeout=5), "robot never received subscriber-only Twist command"

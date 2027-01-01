#!/usr/bin/env python3
"""ROS graph fixtures, measurement probes, and link shaping for `bench/run.py`.

Runs inside the bench container. Every role appends JSON lines to its own file
in `--out`. Each line is `[event, stream, key, unix_ns]`, where `key` identifies
the sample on both ends of the link. All containers share the host clock, so a
receive time minus a publish time is a one-way delay.
"""

import argparse
import array
import hashlib
import io
import json
import os
import pathlib
import signal
import subprocess
import sys
import threading
import time

WIDTH, HEIGHT, FPS = 1280, 720, 30
BLOCK = 40  # 32 blocks of 40 px span the 1280 px frame.
MAP_SIDE = 3239  # 3239^2 cells is the first square map past 10 MiB.
URDF_BYTES = 64 * 1024
CLOUD_POINTS = 2048  # 16-byte points, 32 KiB per cloud.


class Log:
    def __init__(self, out, name):
        self.file = open(out / f"{name}.jsonl", "w", buffering=1, encoding="utf-8")
        self.lock = threading.Lock()

    def write(self, event, stream, key, at):
        with self.lock:
            self.file.write(json.dumps([event, stream, key, at]) + "\n")


def window(out):
    """The measurement window, once the orchestrator has opened it."""
    try:
        return json.loads((out / "window.json").read_text(encoding="utf-8"))
    except FileNotFoundError:
        return None


def ticks(out, rate):
    """Yield at `rate` Hz until the orchestrator's stop time."""
    period = 1.0 / rate
    due = time.monotonic()
    closing = None
    while True:
        if closing is None:
            closing = window(out)
        if closing and time.time() >= closing["stop"]:
            return
        yield
        due += period
        delay = due - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        else:
            due = time.monotonic()


def checksum(seq):
    # The constant keeps a blank picture from reading as a valid frame zero.
    return (seq * 2654435761 >> 24) & 0xFF ^ 0xA5


def stamp_sequence(frame, seq):
    """Burn a 24-bit frame number and its checksum into the top rows."""
    word = (seq & 0xFFFFFF) << 8 | checksum(seq & 0xFFFFFF)
    for bit in range(32):
        frame[:BLOCK, bit * BLOCK : (bit + 1) * BLOCK] = 235 if word >> (31 - bit) & 1 else 16


def read_sequence(luma):
    """Recover the frame number at any scale, or None if it is damaged."""
    height, width = luma.shape
    row = max(1, height * BLOCK // HEIGHT // 4)
    rows = luma[row : max(row + 1, row * 3)]
    word = 0
    for bit in range(32):
        left, right = int((bit + 0.3) * width / 32), int((bit + 0.7) * width / 32)
        word = word << 1 | int(rows[:, left : max(left + 1, right)].mean() > 128)
    seq = word >> 8
    return seq if checksum(seq) == word & 0xFF else None


class Scene:
    """A seeded textured scene that pans, so every codec has real work to do."""

    def __init__(self, seed):
        import numpy as np

        rng = np.random.default_rng(seed)
        texture = np.zeros((HEIGHT * 2, WIDTH * 2, 3), dtype=np.float32)
        for scale, gain in ((64, 90), (16, 50), (4, 24)):
            coarse = rng.random((HEIGHT * 2 // scale + 1, WIDTH * 2 // scale + 1, 3))
            fine = coarse.repeat(scale, axis=0).repeat(scale, axis=1)
            texture += (fine[: HEIGHT * 2, : WIDTH * 2] * gain).astype(np.float32)
        self.texture = np.clip(texture + 20, 0, 255).astype(np.uint8)

    def frame(self, seq):
        y, x = (seq * 2) % HEIGHT, (seq * 3) % WIDTH
        frame = self.texture[y : y + HEIGHT, x : x + WIDTH].copy()
        stamp_sequence(frame, seq)
        return frame


def ros_node(name):
    import rclpy

    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    return rclpy.create_node(name)


def qos(reliable, latched=False, depth=10):
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

    return QoSProfile(
        depth=depth,
        reliability=ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.TRANSIENT_LOCAL if latched else DurabilityPolicy.VOLATILE,
    )


def set_stamp(header, at):
    header.stamp.sec, header.stamp.nanosec = at // 10**9, at % 10**9
    header.frame_id = "base_link"


def camera(args):
    import av
    from foxglove_msgs.msg import CompressedVideo
    from PIL import Image
    from sensor_msgs.msg import CompressedImage

    node = ros_node("bench_camera_" + args.name)
    log = Log(args.out, f"robot-camera-{args.name}")
    scene = Scene(args.seed)
    h264 = args.codec == "h264"
    topic = f"/camera/{args.name}/" + ("h264" if h264 else "compressed")
    kind = CompressedVideo if h264 else CompressedImage
    publisher = node.create_publisher(kind, topic, qos(False))
    if h264:
        encoder = av.CodecContext.create("libx264", "w")
        encoder.width, encoder.height, encoder.pix_fmt = WIDTH, HEIGHT, "yuv420p"
        encoder.framerate, encoder.bit_rate, encoder.gop_size = FPS, 3_000_000, FPS
        encoder.options = {"preset": "ultrafast", "tune": "zerolatency"}
    for seq, _ in enumerate(ticks(args.out, FPS)):
        pixels = scene.frame(seq)
        message = kind()
        if h264:
            picture = av.VideoFrame.from_ndarray(pixels, format="rgb24")
            picture.pts = seq
            data = b"".join(bytes(packet) for packet in encoder.encode(picture))
        else:
            buffer = io.BytesIO()
            Image.fromarray(pixels).save(buffer, "JPEG", quality=80)
            data = buffer.getvalue()
        message.data = array.array("B", data)
        at = time.time_ns()
        if h264:
            message.format, message.frame_id = "h264", "camera"
            message.timestamp.sec, message.timestamp.nanosec = at // 10**9, at % 10**9
        else:
            message.format = "jpeg"
            set_stamp(message.header, at)
        publisher.publish(message)
        log.write("tx", f"camera/{args.name}", seq, at)
    time.sleep(3600)


def telemetry(args):
    import random

    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu, PointCloud2, PointField
    from std_msgs.msg import Float32

    node = ros_node("bench_telemetry")
    log = Log(args.out, "robot-telemetry")
    rng = random.Random(args.seed)
    cloud = PointCloud2(height=1, width=CLOUD_POINTS, point_step=16, row_step=16 * CLOUD_POINTS)
    cloud.fields = [
        PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
        for i, name in enumerate(("x", "y", "z", "intensity"))
    ]
    points = [
        array.array(
            "B", array.array("f", (rng.uniform(-50, 50) for _ in range(4 * CLOUD_POINTS))).tobytes()
        )
        for _ in range(8)
    ]

    def imu():
        message = Imu()
        message.angular_velocity.z = rng.gauss(0, 0.1)
        message.linear_acceleration.x = rng.gauss(0, 0.5)
        message.linear_acceleration.z = rng.gauss(9.81, 0.1)
        return message

    def odom():
        message = Odometry(child_frame_id="base_link")
        message.pose.pose.position.x = rng.uniform(-10, 10)
        message.twist.twist.linear.x = rng.uniform(0, 1)
        return message

    def pointcloud():
        cloud.data = rng.choice(points)
        return cloud

    if args.fleet:
        streams = [(f"/fleet/imu_{i}", Imu, imu, 50) for i in range(10)]
        streams += [(f"/fleet/odom_{i}", Odometry, odom, 20) for i in range(10)]
        streams += [
            (f"/fleet/level_{i}", Float32, lambda: Float32(data=rng.random()), 1) for i in range(10)
        ]
    else:
        streams = [
            ("/imu", Imu, imu, 50),
            ("/odom", Odometry, odom, 20),
            ("/pointcloud", PointCloud2, pointcloud, 5),
        ]
    publishers = [
        (topic, node.create_publisher(kind, topic, qos(False)), build, 100 // rate)
        for topic, kind, build, rate in streams
    ]
    for tick, _ in enumerate(ticks(args.out, 100)):
        for topic, publisher, build, every in publishers:
            if tick % every:
                continue
            message = build()
            at = time.time_ns()
            if hasattr(message, "header"):
                set_stamp(message.header, at)
            publisher.publish(message)
            log.write("tx", topic, at, at)
    time.sleep(3600)


def latched_types():
    from nav_msgs.msg import OccupancyGrid
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage

    return {"/map": OccupancyGrid, "/robot_description": String, "/tf_static": TFMessage}


def latched_messages(seed):
    """One message per latched topic, each published exactly once."""
    import random

    import numpy as np
    from geometry_msgs.msg import TransformStamped

    types = latched_types()
    grid = types["/map"]()
    grid.info.width = grid.info.height = MAP_SIDE
    grid.info.resolution = 0.05
    # Uniform occupancy probabilities are close to incompressible. Real maps
    # shrink well, which would credit a leg that compresses with a fast link.
    cells = np.random.default_rng(seed).integers(0, 101, MAP_SIDE**2, dtype=np.int8)
    grid.data = array.array("b", cells.tobytes())
    rng = random.Random(seed)
    link = '<link name="part_{}"><inertial><mass value="{:.9f}"/></inertial></link>'
    urdf = '<robot name="bench">'
    while len(urdf) < URDF_BYTES:
        urdf += link.format(len(urdf), rng.random())
    urdf += "</robot>"
    transform = TransformStamped(child_frame_id="camera")
    transform.header.frame_id = "base_link"
    transform.transform.translation.x = 0.25
    transform.transform.rotation.w = 1.0
    return {
        "/map": grid,
        "/robot_description": types["/robot_description"](data=urdf),
        "/tf_static": types["/tf_static"](transforms=[transform]),
    }


def latched_digest(topic, message):
    if topic == "/map":
        body = message.data.tobytes()
    elif topic == "/robot_description":
        body = message.data.encode()
    else:
        body = ",".join(t.child_frame_id for t in message.transforms).encode()
    return f"{len(body)}:{hashlib.sha256(body).hexdigest()}"


def latched(args):
    import rclpy

    node = ros_node("bench_latched")
    log = Log(args.out, "robot-latched")
    publishers = []
    for topic, message in latched_messages(args.seed).items():
        publisher = node.create_publisher(type(message), topic, qos(True, latched=True, depth=1))
        publisher.publish(message)
        log.write("tx", topic, latched_digest(topic, message), time.time_ns())
        publishers.append(publisher)
    rclpy.spin(node)


def commands(args):
    """Robot-side `/cmd_vel` receiver."""
    import rclpy
    from geometry_msgs.msg import Twist

    node = ros_node("bench_base")
    log = Log(args.out, "robot-commands")
    node.create_subscription(
        Twist,
        "/cmd_vel",
        lambda message: log.write("rx", "/cmd_vel", int(message.linear.x), time.time_ns()),
        qos(True),
    )
    rclpy.spin(node)


def robot(args):
    """Each publisher gets a process so none of them waits for another's GIL."""
    roles = []
    for name in args.cameras.split(","):
        roles.append(["camera", "--name", name, "--codec", args.codec])
    if args.telemetry:
        roles.append(["telemetry"] + (["--fleet"] if args.telemetry == "fleet" else []))
    if args.latched:
        roles.append(["latched"])
    if args.commands:
        roles.append(["commands"])
    shared = ["--out", str(args.out), "--seed", str(args.seed)]
    children = [subprocess.Popen([sys.executable, __file__, *role, *shared]) for role in roles]
    # A fixture that dies must fail the run rather than leave a quieter graph.
    while all(child.poll() is None for child in children):
        time.sleep(0.2)
    sys.exit("a robot fixture exited early")


def viewer(args):
    import av
    import numpy as np
    import rclpy
    from foxglove_msgs.msg import CompressedVideo
    from nav_msgs.msg import Odometry
    from PIL import Image
    from sensor_msgs.msg import CompressedImage, Imu, PointCloud2

    node = ros_node(f"bench_viewer_{args.index}")
    log = Log(args.out, f"viewer-{args.index}")
    decoder = av.CodecContext.create("h264", "r")
    decoder.thread_count = 1
    shown = False

    def on_camera(message):
        nonlocal shown
        # Past its first picture an extra viewer only adds load, so skip its decode.
        if shown and args.light:
            log.write("rx", "camera/extra", 0, time.time_ns())
            return
        data = message.data.tobytes()
        if args.codec == "h264":
            try:
                pictures = decoder.decode(av.Packet(data))
            except av.AVError:
                return  # Joined before a keyframe.
            planes = [picture.to_ndarray(format="gray") for picture in pictures]
        else:
            planes = [np.asarray(Image.open(io.BytesIO(data)).convert("L"))]
        at = time.time_ns()
        for luma in planes:
            seq = read_sequence(luma)
            log.write("rx" if seq is not None else "damaged", "camera/front", seq, at)
            if not shown and seq is not None:
                shown = True
                log.write("first", "camera/front", [int(n) for n in luma.shape], at)
                (args.out / f"viewer-{args.index}.ready").touch()

    kind = CompressedVideo if args.codec == "h264" else CompressedImage
    node.create_subscription(kind, args.camera_topic, on_camera, qos(False))
    if args.telemetry:
        for topic, message_type in (
            ("/imu", Imu),
            ("/odom", Odometry),
            ("/pointcloud", PointCloud2),
        ):

            def on_sample(message, topic=topic):
                stamp = message.header.stamp
                log.write("rx", topic, stamp.sec * 10**9 + stamp.nanosec, time.time_ns())

            node.create_subscription(message_type, args.prefix + topic, on_sample, qos(False))
    if args.latched:
        for topic, message_type in latched_types().items():

            def on_latched(message, topic=topic):
                at = time.time_ns()
                log.write("rx", topic, latched_digest(topic, message), at)

            node.create_subscription(
                message_type, args.prefix + topic, on_latched, qos(True, latched=True, depth=1)
            )
    (args.out / f"viewer-{args.index}.up").touch()
    rclpy.spin(node)


def operator(args):
    """Number each `/cmd_vel` and send it over ROS, or to a leased MoQ operator."""
    log = Log(args.out, "operator")
    if args.exec:
        child = subprocess.Popen(args.exec, stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        if child.stdout.readline().strip() != b"ready":
            sys.exit("the MoQ operator was not granted the lease")

        def send(seq):
            child.stdin.write(f"{seq}\n".encode())
            child.stdin.flush()

    else:
        from geometry_msgs.msg import Twist

        node = ros_node("bench_operator")
        publisher = node.create_publisher(Twist, "/cmd_vel", qos(True))

        def send(seq):
            message = Twist()
            message.linear.x = float(seq)
            publisher.publish(message)

    for seq, _ in enumerate(ticks(args.out, 20)):
        at = time.time_ns()
        send(seq)
        log.write("tx", "/cmd_vel", seq, at)
    time.sleep(3600)


def link(args):
    """Shape both directions, sample the uplink queue, and apply the rate step."""
    log = Log(args.out, "link")

    def shape(verb, mbit):
        for device in ("cloud", "robot"):
            subprocess.run(
                ["tc", "qdisc", verb, "dev", device, "root", "tbf"]
                + ["rate", f"{mbit}mbit", "burst", "3028", "limit", str(args.queue)],
                check=True,
            )
        log.write("rate", "uplink", mbit, time.time_ns())

    shape("add", args.rate)
    (args.out / "link.ready").touch()
    stepped = args.step_rate is None
    while True:
        opened = window(args.out)
        if not stepped and opened and time.time() >= opened["step"]:
            shape("change", args.step_rate)
            stepped = True
        for device, name in (("cloud", "uplink"), ("robot", "downlink")):
            output = subprocess.run(
                ["tc", "-s", "-j", "qdisc", "show", "dev", device],
                check=True,
                stdout=subprocess.PIPE,
            ).stdout
            stats = json.loads(output)[0]
            sample = {key: stats[key] for key in ("bytes", "packets", "drops", "backlog")}
            log.write("queue", name, sample, time.time_ns())
        time.sleep(0.05)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("role")
    parser.add_argument("--out", type=pathlib.Path, required=True)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--name", default="front")
    parser.add_argument("--cameras", default="front")
    parser.add_argument("--codec", choices=("jpeg", "h264"), default="jpeg")
    parser.add_argument("--telemetry", choices=("teleop", "fleet"))
    parser.add_argument("--fleet", action="store_true")
    parser.add_argument("--latched", action="store_true")
    parser.add_argument("--commands", action="store_true")
    parser.add_argument("--index", type=int, default=0)
    parser.add_argument("--light", action="store_true")
    parser.add_argument("--camera-topic")
    parser.add_argument("--prefix", default="")
    parser.add_argument("--rate", type=int)
    parser.add_argument("--step-rate", type=int)
    parser.add_argument("--queue", type=int)
    parser.add_argument("--exec", nargs=argparse.REMAINDER)
    args = parser.parse_args()
    signal.signal(signal.SIGTERM, lambda *_: os._exit(0))
    roles = (camera, telemetry, latched, commands, robot, viewer, operator, link)
    {role.__name__: role for role in roles}[args.role](args)


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Head-to-head ROS 2 transport benchmark: moq-ros, LiveKit ROS Portal, Zenoh.

Every cell (scenario x leg x viewers x queue depth) gets three private network
namespaces joined by veth pairs:

    robot (ROS graph + bridge) -- link (tc bottleneck) -- cloud (relay + viewers)

Only the link namespace touches both sides, so every leg crosses the same queue
and DDS can never bypass it. Everything is rootless and leaves no host state.
"""

import argparse
import base64
import concurrent.futures
import contextlib
import hashlib
import hmac
import json
import os
import pathlib
import platform
import signal
import subprocess
import sys
import tempfile
import threading
import time
from datetime import datetime, timezone

import analyze

ROOT = pathlib.Path(__file__).resolve().parent.parent
BENCH = ROOT / "bench"

# Multi-architecture index digests, so a rerun measures the same builds.
IMAGES = {
    "moq-relay": "docker.io/moqdev/moq-relay:0.22.6@sha256:44b75b094ae8013a38ff0c35bf30af5d3575d7bb1050296f91c8350fd306d2b8",
    "livekit-server": "docker.io/livekit/livekit-server:v1.14.1@sha256:d5156d09b1053fd51a11d4cb568031185813044ea6a93a19363705fa270b1b3c",
    "ros-portal": "docker.io/livekit/ros-portal:jazzy-v0.3.0@sha256:4c4caa52913c7a946489b93dfca1229f8c9cf1e8077de72328085ae1f9fad2be",
    "zenohd": "docker.io/eclipse/zenoh:1.10.2@sha256:1885c59e7df9f38f73cc3ec0ba5b8efccb566b059a9ae3dd9c3095dcf760b86f",
    "zenoh-bridge-ros2dds": "docker.io/eclipse/zenoh-bridge-ros2dds:1.10.2@sha256:0183b7e83790a8c57a069743776c2d913041760eb19e64d8cc4fbf7374269034",
}
LEGS = ("moq-ros", "livekit", "zenoh")
ROBOT_IP, CLOUD_IP = "10.77.0.2", "10.78.0.2"
ROBOT_DOMAIN, VIEWER_DOMAIN = 1, 10
RTT_MS = 40
# The Linux default. A namespace would otherwise inherit whatever this host runs.
TCP_CONGESTION = "cubic"
# A drained leg delivers nothing for this long with an empty bottleneck. Backlogs
# have reached 20 s, so the limit fails a cell rather than cut its slow samples.
QUIET_SECONDS = 5
DRAIN_LIMIT_SECONDS = 120
LIVEKIT_KEY, LIVEKIT_SECRET = "bench", "bench-only-secret-with-at-least-32-characters"

# Only teleop is meant to congest. The others measure demand, so their link has
# to be wide enough that the bottleneck does not decide the answer.
SCENARIOS = {
    "idle-fleet": {"rate": 50, "step_rate": None, "seconds": 300},
    "teleop-bufferbloat": {"rate": 4, "step_rate": 1, "seconds": 60},
    "fanout": {"rate": 50, "step_rate": None, "seconds": 30},
    "latched-video": {"rate": 50, "step_rate": None, "seconds": 30},
}


class BenchError(Exception):
    pass


def run(*command, **options):
    result = subprocess.run(
        [str(part) for part in command],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        **options,
    )
    if result.returncode:
        raise BenchError(f"{' '.join(map(str, command[:2]))} failed: {result.stdout[-400:]}")
    return result.stdout.strip()


def livekit_token(identity):
    """A room-join JWT for the private LiveKit server of one cell."""

    def encode(part):
        return base64.urlsafe_b64encode(part).rstrip(b"=")

    claims = {
        "iss": LIVEKIT_KEY,
        "sub": identity,
        "exp": int(time.time()) + 86_400,
        "video": {"roomJoin": True, "room": "bench", "canUpdateOwnMetadata": True},
    }
    body = b".".join(
        encode(json.dumps(part).encode()) for part in ({"alg": "HS256", "typ": "JWT"}, claims)
    )
    signature = hmac.new(LIVEKIT_SECRET.encode(), body, hashlib.sha256).digest()
    return (body + b"." + encode(signature)).decode()


def portal_config(topics):
    """A ROS Portal config. JSON is YAML, so no YAML writer is needed."""
    return json.dumps({"ros_portal": {"version": "0.0.1", "topics": topics}}, indent=2)


class Cell:
    """One isolated measurement."""

    def __init__(self, bench, spec):
        self.bench, self.spec = bench, spec
        self.leg, self.scenario = spec["leg"], spec["scenario"]
        self.viewers = spec["viewers"]
        self.name = f"{self.scenario}-{self.leg}-v{self.viewers}-q{spec['bdp']}"
        self.out = bench.output / self.name
        self.out.mkdir()
        self.h264 = self.scenario == "latched-video" and self.leg != "livekit"
        self.latched = self.scenario == "latched-video"
        self.teleop = self.scenario == "teleop-bufferbloat"
        self.containers = []

    def container(self, role, image, *command, net="none", options=()):
        name = f"{self.bench.run_id}-{self.name}-{role}"
        network = net if net == "none" else f"container:{self.bench.run_id}-{self.name}-{net}"
        self.containers.append(name)
        self.bench.podman(
            "run", "--detach", "--name", name, "--label", f"robots-bench={self.bench.run_id}",
            "--network", network, "--pids-limit", "32768", "--security-opt", "label=disable",
            "--volume", f"{BENCH}:/bench:ro", "--volume", f"{self.out}:/out",
            "--env", "FASTRTPS_DEFAULT_PROFILES_FILE=/bench/fastdds.xml",
            "--env", "FASTDDS_BUILTIN_TRANSPORTS=UDPv4",
            *options, image, *command,
        )  # fmt: skip
        return name

    def node(self, role, *arguments, name=None, net="none", domain=ROBOT_DOMAIN, options=()):
        return self.container(
            name or role, self.bench.image, "python3", "-u", "/bench/node.py", role,
            "--out", "/out", "--seed", str(self.bench.args.seed), *map(str, arguments),
            net=net, options=["--env", f"ROS_DOMAIN_ID={domain}", *options],
        )  # fmt: skip

    def pid(self, name):
        return self.bench.podman("inspect", "--format", "{{.State.Pid}}", name)

    def wait(self, what, ready, seconds):
        """Block until `ready`, failing at once if a container of this cell dies."""
        deadline = time.monotonic() + seconds
        while not ready():
            self.check_alive()
            if time.monotonic() > deadline:
                raise BenchError(f"timed out after {seconds} s waiting for {what}")
            self.bench.pause(0.1)

    def check_alive(self):
        states = self.bench.podman(
            "inspect", "--format", "{{.Name}} {{.State.Running}}", *self.containers
        )
        for state in states.splitlines():
            name, running = state.split()
            if running != "true":
                tail = self.bench.podman("logs", "--tail", "5", name)
                raise BenchError(f"{name.removeprefix(self.bench.run_id + '-')} exited: {tail}")

    def start_network(self):
        """Join robot, link, and cloud, with half the base RTT on each way out."""
        # These two exist only to own a namespace every other container joins.
        tcp = ["--sysctl", f"net.ipv4.tcp_congestion_control={TCP_CONGESTION}"]
        robot = self.container("robot", self.bench.image, "sleep", "infinity", options=tcp)
        cloud = self.container("cloud", self.bench.image, "sleep", "infinity", options=tcp)
        bdp = self.spec["rate"] * 1_000_000 // 8 * RTT_MS // 1000
        shaping = ["--rate", self.spec["rate"], "--queue", bdp * self.spec["bdp"]]
        if self.spec["step_rate"] is not None:
            shaping += ["--step-rate", self.spec["step_rate"]]
        # The link waits for its interfaces, which need its namespace to exist.
        gate = "until [ -e /sys/class/net/robot ] && [ -e /sys/class/net/cloud ]; do sleep 0.1; done"
        link = self.container(
            "link", self.bench.image, "bash", "-c", f'{gate}; exec python3 /bench/node.py link "$@"',
            "link", "--out", "/out", *map(str, shaping),
            options=["--cap-add", "NET_ADMIN", "--sysctl", "net.ipv4.ip_forward=1"],
        )  # fmt: skip
        pids = {"robot": self.pid(robot), "cloud": self.pid(cloud), "link": self.pid(link)}
        script = ["set -e"]
        for side, address in (("robot", ROBOT_IP), ("cloud", CLOUD_IP)):
            gateway = address.rsplit(".", 1)[0] + ".1"
            inside = f"nsenter -n -t {pids[side]}"
            script += [
                f"nsenter -n -t {pids['link']} ip link add {side} type veth peer name eth0 netns {pids[side]}",
                f"nsenter -n -t {pids['link']} ip addr add {gateway}/24 dev {side}",
                f"nsenter -n -t {pids['link']} ip link set {side} up",
                f"{inside} ip addr add {address}/24 dev eth0",
                f"{inside} ip link set eth0 up",
                f"{inside} ip route add default via {gateway}",
                f"{inside} tc qdisc add dev eth0 root netem delay {RTT_MS // 2}ms limit 100000",
            ]
        self.bench.podman("unshare", "sh", "-c", "\n".join(script))
        self.wait("the shaped link", (self.out / "link.ready").exists, 20)

    def start_robot(self):
        arguments = ["--codec", "h264" if self.h264 else "jpeg"]
        if self.scenario == "idle-fleet":
            arguments += ["--cameras", "front,rear", "--telemetry", "fleet"]
        if self.teleop:
            arguments += ["--telemetry", "teleop", "--commands"]
        if self.latched:
            arguments += ["--latched"]
        self.node("robot", *arguments, name="graph", net="robot")

    def start_moq(self):
        self.container(
            "relay", IMAGES["moq-relay"], "--listen", "0.0.0.0:4443",
            "--listen-tls-generate", CLOUD_IP, "--web-http-listen", "0.0.0.0:4443",
            "--web-ws=false", "--auth-public", "", net="cloud",
        )  # fmt: skip
        url = f"http://{CLOUD_IP}:4443"
        options = [*self.bench.moq_mounts, *self.bench.device_args]
        bridge = ("bridge", self.bench.image, "/moq/moq-ros")
        self.container(*bridge, "up", url, net="robot", options=[*options, "--env", f"ROS_DOMAIN_ID={ROBOT_DOMAIN}"])  # fmt: skip
        return f"/moq/moq-ros join {url} --prefix /robot", self.bench.image, options

    def start_livekit(self):
        self.container(
            "relay", IMAGES["livekit-server"], "--bind", "0.0.0.0", "--node-ip", CLOUD_IP,
            "--udp-port", "7882", "--keys", f"{LIVEKIT_KEY}: {LIVEKIT_SECRET}",
            "--enable_participant_data_blob", net="cloud",
        )  # fmt: skip
        camera, telemetry, latched = self.camera_source(), [], []
        if self.teleop:
            telemetry = ["/imu", "/odom", "/pointcloud"]
        if self.scenario == "idle-fleet":
            telemetry = ["/fleet/.*", "/camera/rear/compressed"]
        if self.latched:
            latched = ["/map", "/robot_description", "/tf_static"]
        for side, forward, back in (("robot", "out", "in"), ("viewer", "in", "out"), ("extra", "in", None)):
            topics = [{"topic": topic, "direction": forward} for topic in [camera, *telemetry]]
            topics += [{"topic": t, "direction": forward, "latched": True} for t in latched]
            if self.teleop and back:
                topics.append({"topic": "/cmd_vel", "direction": back})
            (self.out / f"portal-{side}.yaml").write_text(portal_config(topics), encoding="utf-8")
        portal = (
            "/opt/livekit/ros/jazzy/ros_portal/lib/ros_portal/ros_portal_node "
            "--ros-args -r __node:=ros_portal -p config_path:=/out/portal-"
        )
        options = ["--env", f"LIVEKIT_URL=ws://{CLOUD_IP}:7880", *self.bench.device_args]
        self.container(
            "bridge", IMAGES["ros-portal"], "bash", "-c", f"exec {portal}robot.yaml", net="robot",
            options=[*options, "--env", f"ROS_DOMAIN_ID={ROBOT_DOMAIN}",
                     "--env", f"LIVEKIT_TOKEN={livekit_token('robot')}"],
        )  # fmt: skip
        command = f'{portal}$([ "$i" = 0 ] && echo viewer || echo extra).yaml'
        for index in range(max(1, self.viewers)):
            options += ["--env", f"TOKEN_{index}={livekit_token(f'viewer-{index}')}"]
        return f'eval export LIVEKIT_TOKEN="\\$TOKEN_$i"; {command}', IMAGES["ros-portal"], options

    def start_zenoh(self):
        self.container(
            "relay", IMAGES["zenohd"], "--listen", "tcp/0.0.0.0:7447", "--no-multicast-scouting",
            net="cloud",
        )  # fmt: skip
        command = ["/zenoh-bridge-ros2dds", "--no-multicast-scouting", "-e", f"tcp/{CLOUD_IP}:7447", "client"]
        self.container(
            "bridge", IMAGES["zenoh-bridge-ros2dds"], *command[1:], net="robot",
            options=["--env", f"ROS_DOMAIN_ID={ROBOT_DOMAIN}"],
        )  # fmt: skip
        return " ".join(command), IMAGES["zenoh-bridge-ros2dds"], []

    def camera_source(self):
        return "/camera/front/" + ("h264" if self.h264 else "compressed")

    def start_viewers(self, command, image, options, count):
        """Subscribe every viewer first, then start all their bridges at once."""
        topic, codec, prefix = self.camera_source(), "h264" if self.h264 else "jpeg", ""
        if self.leg == "moq-ros":
            topic, codec, prefix = f"/robot{topic}/compressed_video", "h264", "/robot"
        for index in range(count):
            extra = ["--light"] if index else []
            extra += ["--telemetry", "teleop"] if self.teleop else []
            extra += ["--latched"] if self.latched else []
            self.node(
                "viewer", "--index", index, "--codec", codec, "--camera-topic", topic,
                "--prefix", prefix, *extra,
                name=f"viewer-{index}", net="cloud", domain=VIEWER_DOMAIN + index,
            )  # fmt: skip
        ups = [self.out / f"viewer-{i}.up" for i in range(count)]
        self.wait("viewer subscriptions", lambda: all(up.exists() for up in ups), 60)
        # A marker file's mtime is the join time, which even busybox can record
        # to the nanosecond right before it becomes the bridge.
        last = count - 1
        script = (
            # One bridge ending ends the container, so no viewer can leave unnoticed.
            f"trap 'exit 1' TERM; for i in $(seq 0 {last}); do (export ROS_DOMAIN_ID=$(({VIEWER_DOMAIN} + i)); "
            f": >/out/viewer-$i.join; {command}; kill -TERM $$) & done; wait"
        )
        self.container(
            "viewers", image, "-c", script, net="cloud", options=["--entrypoint", self.shell(image), *options]
        )  # fmt: skip
        ready = [self.out / f"viewer-{i}.ready" for i in range(count)]
        self.wait("every viewer's first picture", lambda: all(r.exists() for r in ready), 60)

    @staticmethod
    def shell(image):
        """ROS images set up their environment in an entrypoint this bypasses."""
        return "/bin/sh" if image == IMAGES["zenoh-bridge-ros2dds"] else "/bench/shell.sh"

    def cpu_seconds(self, role):
        name = f"{self.bench.run_id}-{self.name}-{role}"
        group = self.bench.podman("inspect", "--format", "{{.State.CgroupPath}}", name)
        stat = pathlib.Path("/sys/fs/cgroup", group.lstrip("/"), "cpu.stat").read_text()
        return int(stat.split("usage_usec", 1)[1].split()[0]) / 1e6

    def measure(self):
        """Open the window, hold it for the scenario's length, and let it drain."""
        roles = {"robot_bridge": "bridge"}
        if self.viewers:
            roles["viewer_bridge"] = "viewers"
        start = time.time()
        cpu = {key: self.cpu_seconds(role) for key, role in roles.items()}
        seconds = self.spec["seconds"]
        window = {"start": start, "step": start + seconds / 2, "end": start + seconds}
        # An idle robot keeps publishing, because a viewer joins it afterwards.
        window["stop"] = window["end"] + (0 if self.viewers else 120)
        self.publish_window(window)
        while time.time() < window["end"]:
            self.bench.pause(min(2, max(0, window["end"] - time.time())))
            self.check_alive()
        elapsed = time.time() - start
        window["cpu_percent"] = {
            key: round(100 * (self.cpu_seconds(role) - cpu[key]) / elapsed, 1)
            for key, role in roles.items()
        }
        window["joins"] = {
            str(i): (self.out / f"viewer-{i}.join").stat().st_mtime_ns for i in range(self.viewers)
        }
        if self.viewers:
            self.drain()
        self.publish_window(window)

    def drain(self):
        """Wait for every queued sample to arrive, however slow the leg is."""
        log, size, quiet_since = self.out / "viewer-0.jsonl", -1, time.monotonic()
        deadline = quiet_since + DRAIN_LIMIT_SECONDS
        while time.monotonic() - quiet_since < QUIET_SECONDS:
            if time.monotonic() > deadline:
                raise BenchError(f"still delivering {DRAIN_LIMIT_SECONDS} s after the window")
            self.check_alive()
            backlog = [
                sample["backlog"]
                for event, stream, sample, _ in analyze.read_events(self.out / "link.jsonl")[-10:]
                if event == "queue" and stream == "uplink"
            ]
            if log.stat().st_size != size or any(backlog):
                size, quiet_since = log.stat().st_size, time.monotonic()
            self.bench.pause(0.5)

    def publish_window(self, window):
        """Replace the file whole, because every probe polls it."""
        partial = self.out / "window.tmp"
        partial.write_text(json.dumps(window), encoding="utf-8")
        partial.rename(self.out / "window.json")

    def execute(self):
        """Run the cell and return its record. A failure is a result, not a number."""
        record = {**self.spec, "cell": self.name, "status": "pass"}
        (self.out / "cell.json").write_text(json.dumps(self.spec), encoding="utf-8")
        started = time.monotonic()
        try:
            self.start_network()
            self.start_robot()
            if self.latched:
                # The viewer must be late: state is out before its bridge exists.
                log = self.out / "robot-latched.jsonl"
                self.wait("latched state", lambda: log.exists() and log.read_text().count("\n") == 3, 30)
            start = {"moq-ros": self.start_moq, "livekit": self.start_livekit, "zenoh": self.start_zenoh}
            viewer_bridge = start[self.leg]()
            # Let the robot side connect and discover, as a deployed robot has.
            self.bench.pause(5)
            self.check_alive()
            if self.viewers:
                self.start_viewers(*viewer_bridge, count=self.viewers)
            if self.teleop:
                self.start_operator()
            # Encoders and congestion control ramp up before anything counts.
            self.bench.pause(3 if self.bench.args.smoke else 10)
            self.measure()
            self.check_alive()
            if not self.viewers:
                # A bridge that never connected is silent too, so prove this one works.
                self.start_viewers(*viewer_bridge, count=1)
            record["metrics"] = analyze.analyze(self.out)
        except BenchError as error:
            record.update(status="failed", reason=" ".join(str(error).split())[:500])
        except Exception as error:  # Keep the other cells' results.
            record.update(status="failed", reason=f"{type(error).__name__}: {error}"[:500])
        finally:
            self.close()
        record["wall_seconds"] = round(time.monotonic() - started, 1)
        return record

    def start_operator(self):
        arguments, options = [], []
        if self.leg == "moq-ros":
            arguments = ["--exec", "/moq/bench_operator", f"http://{CLOUD_IP}:4443", "bench"]
            options = self.bench.moq_mounts
        self.node("operator", *arguments, net="cloud", domain=VIEWER_DOMAIN, options=options)
        log = self.out / "robot-commands.jsonl"
        self.wait("the first /cmd_vel", lambda: log.exists() and log.stat().st_size > 0, 30)

    def close(self):
        for name in self.containers:
            with contextlib.suppress(BenchError):
                (self.out / f"{name.removeprefix(f'{self.bench.run_id}-{self.name}-')}.log").write_text(
                    self.bench.podman("logs", name), encoding="utf-8"
                )
        if self.containers:
            # `main` sweeps and reports leftovers once the results are written.
            with contextlib.suppress(BenchError):
                self.bench.remove(self.containers)


class Bench:
    def __init__(self, args):
        self.args = args
        self.stopping = threading.Event()
        self.run_id = f"robots-bench-{datetime.now(timezone.utc):%Y%m%d%H%M%S}-{os.getpid()}"
        if args.output:
            args.output.mkdir(parents=True, exist_ok=True)
            if any(args.output.iterdir()):
                raise BenchError(f"{args.output} is not empty")
            self.output = args.output.resolve()
        else:
            self.output = pathlib.Path(tempfile.mkdtemp(prefix="robots-bench-"))
        self.device_args = json.loads(os.environ.get("BENCH_DEVICE_ARGS", "[]"))

    def podman(self, *command):
        return run("podman", *command)

    def pause(self, seconds):
        if self.stopping.wait(seconds):
            raise BenchError("interrupted")

    def remove(self, names):
        self.podman("rm", "--force", "--depend", "--ignore", "--time", "0", "--volumes", *names)

    def prepare(self):
        """Build or pull everything first, so no cell measures a cold cache."""
        recipe = (BENCH / "Containerfile").read_bytes()
        self.image = f"localhost/robots-bench:{hashlib.sha256(recipe).hexdigest()[:12]}"
        if subprocess.run(["podman", "image", "exists", self.image]).returncode:
            print("bench-ros: building the ROS image", file=sys.stderr)
            with tempfile.TemporaryDirectory() as context:
                run("podman", "build", "--tag", self.image, "--file", BENCH / "Containerfile", context)
        for image in IMAGES.values():
            if subprocess.run(["podman", "image", "exists", image]).returncode:
                print(f"bench-ros: pulling {image}", file=sys.stderr)
                self.podman("pull", "--quiet", image)
        binaries = self.build_moq()
        self.moq_mounts = []
        for name, path in binaries.items():
            self.moq_mounts += ["--volume", f"{path}:/moq/{name}:ro"]
        # A Nix-built binary names its loader and libraries by store path.
        if pathlib.Path("/nix/store").is_dir():
            self.moq_mounts += ["--volume", "/nix/store:/nix/store:ro"]

    def build_moq(self):
        """This checkout's release bridge plus the instrumented operator."""
        print("bench-ros: building moq-ros", file=sys.stderr)
        built = subprocess.run(
            ["cargo", "build", "--release", "--locked", "-p", "moq-ros", "--bins",
             "--example", "bench_operator", "--message-format", "json-render-diagnostics"],
            cwd=ROOT, stdout=subprocess.PIPE, text=True,
        )  # fmt: skip
        if built.returncode:
            raise BenchError("cargo could not build moq-ros")
        found = {}
        for line in built.stdout.splitlines():
            message = json.loads(line)
            if message.get("executable"):
                found[message["target"]["name"]] = message["executable"]
        return {name: found[name] for name in ("moq-ros", "bench_operator")}

    def metadata(self):
        cpuinfo = pathlib.Path("/proc/cpuinfo").read_text()
        cpu = next((line.split(":", 1)[1].strip() for line in cpuinfo.splitlines() if line.startswith("model name")), platform.machine())  # fmt: skip
        commit = run("git", "-C", ROOT, "rev-parse", "HEAD")
        if run("git", "-C", ROOT, "status", "--porcelain"):
            commit += "-dirty"
        versions = {name: image.split("/", 1)[1] for name, image in IMAGES.items()}
        versions["moq-ros"] = self.podman(
            "run", "--rm", "--network", "none", "--security-opt", "label=disable",
            *self.moq_mounts, self.image, "/moq/moq-ros", "--version",
        )  # fmt: skip
        versions["ROS image"] = self.image + " " + self.podman("image", "inspect", "--format", "{{.Id}}", self.image)[:19]  # fmt: skip
        packages = ("ros-jazzy-fastrtps", "python3-av", "libx264-164", "python3-pil", "iproute2")
        for line in self.podman(
            "run", "--rm", "--network", "none", self.image,
            "dpkg-query", "--show", "--showformat", "${Package} ${Version}\n", *packages,
        ).splitlines():  # fmt: skip
            package, version = line.split()
            versions[f"ROS image: {package}"] = version
        versions["podman"] = self.podman("version", "--format", "{{.Client.Version}}")
        return {
            "run_id": self.run_id,
            "started_at": datetime.now(timezone.utc).isoformat(timespec="seconds"),
            "commit": commit,
            "seed": self.args.seed,
            "smoke": self.args.smoke,
            "jobs": self.args.jobs,
            "base_rtt_ms": RTT_MS,
            "tcp_congestion_control": TCP_CONGESTION,
            "host": {
                "cpu": cpu,
                "cpus": os.cpu_count(),
                "memory_gib": round(os.sysconf("SC_PAGE_SIZE") * os.sysconf("SC_PHYS_PAGES") / 2**30),
                "kernel": platform.release(),
                "machine": platform.machine(),
                "load_average": round(os.getloadavg()[0], 1),
            },
            "versions": dict(sorted(versions.items())),
        }

    def cells(self):
        specs = []
        for scenario in self.args.scenario or SCENARIOS:
            shape = dict(SCENARIOS[scenario])
            if self.args.smoke:
                shape["seconds"] = 10
            if self.args.duration:
                shape["seconds"] = self.args.duration
            viewers = {"idle-fleet": [0], "fanout": self.args.viewers}.get(scenario, [1])
            depths = self.args.bdp if scenario == "teleop-bufferbloat" else [4]
            specs += [
                {"scenario": scenario, "leg": leg, "viewers": count, "bdp": bdp, **shape}
                for bdp in depths
                for count in viewers
                for leg in self.args.leg or LEGS
            ]
        return [Cell(self, spec) for spec in specs]

    def main(self):
        self.prepare()
        metadata = self.metadata()
        cells = self.cells()
        records = []
        with concurrent.futures.ThreadPoolExecutor(self.args.jobs) as pool:
            for record in pool.map(Cell.execute, cells):
                records.append(record)
                reason = f": {record['reason']}" if record["status"] != "pass" else ""
                print(f"bench-ros: {record['cell']} {record['status']}{reason}", file=sys.stderr)
        results = {"metadata": metadata, "cells": records}
        (self.output / "results.json").write_text(json.dumps(results, indent=2) + "\n", encoding="utf-8")
        report = analyze.report(metadata, records)
        (self.output / "report.md").write_text(report, encoding="utf-8")
        print(report)
        print(f"bench-ros: wrote {self.output}/results.json and report.md", file=sys.stderr)
        return 0 if all(record["status"] == "pass" for record in records) else 1


def positive_list(value):
    numbers = [int(item) for item in value.split(",")]
    if not numbers or min(numbers) < 1:
        raise argparse.ArgumentTypeError("expected positive integers, such as 1,5,20")
    return numbers


def parse_args():
    parser = argparse.ArgumentParser(prog="bench-ros", description=__doc__.split("\n\n")[0])
    parser.add_argument("--smoke", action="store_true", help="10 s cells, one viewer count, four at a time")
    parser.add_argument("--scenario", action="append", choices=SCENARIOS, help="repeatable, default all")
    parser.add_argument("--leg", action="append", choices=LEGS, help="repeatable, default all")
    parser.add_argument("--viewers", type=positive_list, help="fan-out viewer counts (default 1,5,20)")
    parser.add_argument("--bdp", type=positive_list, help="teleop queue depths in BDPs (default 4,16)")
    parser.add_argument("--duration", type=int, help="seconds to measure each cell")
    parser.add_argument("--jobs", type=int, help="cells to run at once (default 1, or 4 with --smoke)")
    parser.add_argument("--seed", type=int, default=424242)
    parser.add_argument("--output", type=pathlib.Path, help="empty directory for logs and reports")
    args = parser.parse_args()
    args.viewers = args.viewers or ([2] if args.smoke else [1, 5, 20])
    args.bdp = args.bdp or ([16] if args.smoke else [4, 16])
    args.jobs = args.jobs or (4 if args.smoke else 1)
    if max(args.viewers) > 90:
        parser.error("--viewers is limited to 90, one ROS domain each")
    if args.duration is not None and args.duration < 6:
        parser.error("--duration must be at least 6 seconds")
    return args


def main():
    args = parse_args()
    bench = None

    def stop(*_):
        # Cells notice within one pause and remove their own containers.
        if bench:
            bench.stopping.set()
        else:
            sys.exit(130)

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    try:
        bench = Bench(args)
        return bench.main()
    except BenchError as error:
        print(f"bench-ros: {error}", file=sys.stderr)
        return 2
    finally:
        if bench:
            leftovers = bench.podman(
                "ps", "--all", "--quiet", "--filter", f"label=robots-bench={bench.run_id}"
            ).split()
            if leftovers:
                bench.remove(leftovers)


if __name__ == "__main__":
    sys.exit(main())

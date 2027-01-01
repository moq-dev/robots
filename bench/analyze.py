"""Turn the raw event logs of one benchmark cell into metrics and tables."""

import json
import math
import pathlib
import sys

# ITU-T G.114 caps acceptable one-way delay for interactive use at 400 ms.
INTERACTIVE_MS = 400
# A camera has recovered once it stays interactive for this long.
STABLE_MS = 2_000


def percentile(values, fraction):
    """Nearest-rank percentile, or None without samples."""
    if not values:
        return None
    ordered = sorted(values)
    return ordered[max(0, math.ceil(fraction * len(ordered)) - 1)]


def read_events(path):
    """Parse one event log. A line cut short by container teardown is dropped."""
    events = []
    if not path.exists():
        return events
    for line in path.read_text(encoding="utf-8").splitlines():
        try:
            events.append(json.loads(line))
        except json.JSONDecodeError:
            continue
    return events


def delays(sent, received, start_ns, end_ns):
    """Delay stats for samples published inside `[start_ns, end_ns)`.

    Lost samples have no delay, so percentiles alone flatter a leg that drops
    its late traffic. `delivered` keeps that visible.
    """
    wanted = {key: at for key, at in sent.items() if start_ns <= at < end_ns}
    values = [(received[key] - at) / 1e6 for key, at in wanted.items() if key in received]
    return {
        "sent": len(wanted),
        "received": len(values),
        "delivered": round(len(values) / len(wanted), 4) if wanted else None,
        "p50_ms": rounded(percentile(values, 0.50)),
        "p95_ms": rounded(percentile(values, 0.95)),
        "p99_ms": rounded(percentile(values, 0.99)),
    }


def rounded(value, digits=1):
    return None if value is None else round(value, digits)


def recovery_ms(sent, received, step_ns, end_ns):
    """Time from the rate step until video is interactive again and stays so.

    Returns the start of the first `STABLE_MS` span in which pictures keep
    arriving with no gap and no delay above `INTERACTIVE_MS`, or None if the
    run ended first. A camera the step never disturbed recovers in zero.
    """
    shown = sorted(
        (at, (at - sent[key]) / 1e6)
        for key, at in received.items()
        if key in sent and step_ns <= at < end_ns
    )
    since = last = step_ns
    for at, delay in [*shown, (end_ns, 0.0)]:
        if (at - last) / 1e6 > INTERACTIVE_MS:
            since = at
        if (at - since) / 1e6 >= STABLE_MS:
            return rounded((since - step_ns) / 1e6)
        if delay > INTERACTIVE_MS:
            since = at
        last = at
    return None


def counter_rate(samples, field, start_ns, end_ns):
    """Mean increase per second of a cumulative counter across the window."""
    inside = [(at, sample[field]) for at, sample in samples if start_ns <= at <= end_ns]
    if len(inside) < 2:
        return None
    (first_at, first), (last_at, last) = inside[0], inside[-1]
    return (last - first) / ((last_at - first_at) / 1e9)


def first_times(events):
    """The earliest arrival of every `(stream, key)`, so duplicates do not count."""
    first = {}
    for event, stream, key, at in events:
        if event == "rx" and isinstance(key, (int, str)):
            stream_first = first.setdefault(stream, {})
            stream_first[key] = min(at, stream_first.get(key, at))
    return first


def analyze(cell):
    """Metrics for the cell recorded in directory `cell`."""
    cell = pathlib.Path(cell)
    spec = json.loads((cell / "cell.json").read_text(encoding="utf-8"))
    times = json.loads((cell / "window.json").read_text(encoding="utf-8"))
    start, step, end = (int(times[key] * 1e9) for key in ("start", "step", "end"))

    sent, sent_latched = {}, {}
    for path in sorted(cell.glob("robot-*.jsonl")) + [cell / "operator.jsonl"]:
        for event, stream, key, at in read_events(path):
            if event == "tx" and isinstance(key, str):
                sent_latched[stream] = key
            elif event == "tx":
                sent.setdefault(stream, {})[key] = at
    link = read_events(cell / "link.jsonl")
    uplink, downlink = (
        [(at, key) for event, stream, key, at in link if event == "queue" and stream == name]
        for name in ("uplink", "downlink")
    )
    in_window = [sample for at, sample in uplink if start <= at <= end]
    metrics = {
        "uplink_bytes_per_second": rounded(counter_rate(uplink, "bytes", start, end)),
        "downlink_bytes_per_second": rounded(counter_rate(downlink, "bytes", start, end)),
        "uplink_queue_drops": in_window[-1]["drops"] - in_window[0]["drops"],
        "uplink_queue_max_bytes": max(sample["backlog"] for sample in in_window),
        # No leg is given a GPU here. `bench/jetson.sh` measures that hardware.
        "gpu_percent": None,
        **{f"{role}_cpu_percent": value for role, value in times["cpu_percent"].items()},
    }

    viewers = [read_events(cell / f"viewer-{i}.jsonl") for i in range(spec["viewers"])]
    if not viewers:
        return metrics
    received = first_times(viewers[0])
    received.update(
        {"/cmd_vel": first_times(read_events(cell / "robot-commands.jsonl")).get("/cmd_vel", {})}
    )
    phases = {"before_step": (start, step), "after_step": (step, end)}
    if spec["step_rate"] is None:
        phases = {"steady": (start, end)}
    for name, (phase_start, phase_end) in phases.items():
        metrics[name] = {
            stream: delays(sent[stream], received.get(stream, {}), phase_start, phase_end)
            for stream in ("camera/front", "/cmd_vel", "/imu", "/odom", "/pointcloud")
            if stream in sent
        }
    if spec["step_rate"] is not None:
        metrics["camera_recovery_ms"] = recovery_ms(
            sent["camera/front"], received.get("camera/front", {}), step, end
        )
    metrics["damaged_frames"] = sum(
        1 for event, _, _, at in viewers[0] if event == "damaged" and at >= start
    )

    joins = []
    for index, events in enumerate(viewers):
        joined = times["joins"][str(index)]
        joins += [(at - joined) / 1e6 for event, _, _, at in events if event == "first"]
        if index == 0:
            metrics["first_frame_size"] = next(key[::-1] for event, _, key, _ in events if event == "first")
    metrics["join_to_first_frame_ms"] = {
        "viewers": len(joins),
        "p50": rounded(percentile(joins, 0.5)),
        "max": rounded(max(joins)),
    }
    if sent_latched:
        metrics["latched"] = {}
        for topic, digest in sorted(sent_latched.items()):
            at = received.get(topic, {}).get(digest)
            metrics["latched"][topic] = {
                "bytes": int(digest.split(":")[0]),
                "delivered": at is not None,
                "late_join_ms": None if at is None else rounded((at - times["joins"]["0"]) / 1e6),
            }
    return metrics


def text(value):
    return "n/a" if value is None else f"{value:,.0f}"


def spread(stats):
    return " / ".join(text(stats[key]) for key in ("p50_ms", "p95_ms", "p99_ms"))


def cpu(value):
    return "n/a" if value is None else f"{value:.1f}%"


def percent(value):
    return "n/a" if value is None else f"{value:.0%}"


def kbit(metrics):
    value = metrics["uplink_bytes_per_second"]
    return "n/a" if value is None else f"{value * 8 / 1000:,.1f}"


def idle_row(metrics):
    return [
        text(metrics["uplink_bytes_per_second"]),
        kbit(metrics),
        cpu(metrics["robot_bridge_cpu_percent"]),
        "not exposed" if metrics["gpu_percent"] is None else cpu(metrics["gpu_percent"]),
    ]


def teleop_row(metrics):
    row = []
    for phase in ("before_step", "after_step"):
        camera, command = metrics[phase]["camera/front"], metrics[phase]["/cmd_vel"]
        row += [
            f"{spread(command)} ({percent(command['delivered'])})",
            f"{spread(camera)} ({percent(camera['delivered'])})",
        ]
    for topic in ("/imu", "/pointcloud"):
        sample = metrics["after_step"][topic]
        row.append(f"{text(sample['p50_ms'])} ({percent(sample['delivered'])})")
    recovery = metrics["camera_recovery_ms"]
    row.append("never" if recovery is None else text(recovery))
    row.append(text(metrics["uplink_queue_drops"]))
    return row


def fanout_row(metrics):
    joins = metrics["join_to_first_frame_ms"]
    return [
        kbit(metrics),
        cpu(metrics["robot_bridge_cpu_percent"]),
        f"{text(joins['p50'])} / {text(joins['max'])}",
        spread(metrics["steady"]["camera/front"]),
    ]


def latched_row(metrics):
    row = [
        text(state["late_join_ms"]) if state["delivered"] else "never"
        for state in (metrics["latched"][t] for t in ("/map", "/robot_description", "/tf_static"))
    ]
    return row + [
        cpu(metrics["robot_bridge_cpu_percent"]),
        cpu(metrics["viewer_bridge_cpu_percent"]),
        spread(metrics["steady"]["camera/front"]),
    ]


TABLES = {
    "idle-fleet": (
        "Idle fleet cost",
        "30 topics and two 720p30 cameras, no viewers.",
        ["Uplink bytes/s", "Uplink kbit/s", "Robot bridge CPU", "GPU"],
        idle_row,
    ),
    "teleop-bufferbloat": (
        "Teleop under bufferbloat",
        "Delays are p50 / p95 / p99 ms with the share delivered. Recovery is the time until "
        f"video stays under {INTERACTIVE_MS} ms.",
        [
            "`/cmd_vel` before",
            "Camera before",
            "`/cmd_vel` after",
            "Camera after",
            "`/imu` p50 after",
            "`/pointcloud` p50 after",
            "Recovery ms",
            "Queue drops",
        ],
        teleop_row,
    ),
    "fanout": (
        "Viewer fan-out",
        "All viewers join at once. Join time is p50 / max from viewer bridge start. "
        "Camera delay is p50 / p95 / p99 at the first viewer.",
        ["Uplink kbit/s", "Robot bridge CPU", "First frame ms", "Camera delay ms"],
        fanout_row,
    ),
    "latched-video": (
        "Latched state and H.264 offload",
        "State is published once, before the viewer exists. Times count from viewer bridge start.",
        [
            "10 MiB `/map` ms",
            "64 KiB `/robot_description` ms",
            "`/tf_static` ms",
            "Robot bridge CPU",
            "Viewer bridge CPU",
            "Camera delay ms",
        ],
        latched_row,
    ),
}


def report(metadata, cells):
    """Render the Markdown report. Failed cells keep their reason, never a number."""
    host = metadata["host"]
    lines = [
        "# ROS transport benchmark",
        "",
        f"- Run: `{metadata['run_id']}` at {metadata['started_at']}",
        f"- Commit: `{metadata['commit']}`",
        f"- Seed: `{metadata['seed']}`",
        f"- Host: {host['cpu']}, {host['cpus']} CPUs, {host['memory_gib']} GiB, "
        f"Linux {host['kernel']} {host['machine']}, load average {host['load_average']} at start",
        f"- Link: {metadata['base_rtt_ms']} ms base RTT, drop-tail byte queue, "
        f"TCP {metadata['tcp_congestion_control']}",
        f"- Concurrent cells: {metadata['jobs']}",
    ]
    if metadata["smoke"]:
        lines.append("- **Smoke run: validates the harness, too short and contended to quote.**")
    lines += ["", "| Component | Version |", "| --- | --- |"]
    lines += [f"| {name} | `{version}` |" for name, version in metadata["versions"].items()]
    return "\n".join(lines) + "\n" + tables(cells)


def tables(cells):
    """One Markdown table per scenario that ran."""
    lines = []
    for scenario, (title, note, columns, row) in TABLES.items():
        chosen = [cell for cell in cells if cell["scenario"] == scenario]
        if not chosen:
            continue
        lines += ["", f"## {title}", "", note, ""]
        header = ["Leg", "Link", "Viewers", *columns]
        lines.append("| " + " | ".join(header) + " |")
        lines.append("| " + " | ".join(["---"] * len(header)) + " |")
        for cell in chosen:
            link = f"{cell['rate']} Mbit/s"
            if cell["step_rate"] is not None:
                link = f"{cell['rate']} → {cell['step_rate']} Mbit/s"
            link += f", {cell['bdp']}× BDP"
            prefix = [cell["leg"], link, str(cell["viewers"])]
            if cell["status"] == "pass":
                values = row(cell["metrics"])
            else:
                values = [f"**failed**: {cell['reason']}"] + [""] * (len(columns) - 1)
            lines.append("| " + " | ".join(prefix + values) + " |")
    return "\n".join(lines) + "\n"


if __name__ == "__main__":
    # Render the tables of one or more runs: analyze.py RESULTS_JSON...
    runs = [json.loads(pathlib.Path(path).read_text(encoding="utf-8")) for path in sys.argv[1:]]
    print(tables([cell for run in runs for cell in run["cells"]]), end="")

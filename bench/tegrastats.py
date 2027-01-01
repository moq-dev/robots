#!/usr/bin/env python3
"""Record `tegrastats` lines and average them over each benchmark cell.

usage: tegrastats.py record LOG < tegrastats output
       tegrastats.py summarize LOG RESULTS_DIR
"""

import json
import pathlib
import re
import sys
import time

import analyze

# An engine prints `off`, `37%@729`, or on older releases only its clock.
ENGINE = r"\b{}(?:_FREQ)?\s+(?:(off)|(\d+)%|(\d+)\b(?!%))"
ENGINES = {"gpu": "GR3D", "nvenc": "NVENC", "nvdec": "NVDEC", "vic": "VIC"}


def parse(line):
    """Utilization percentages and board power from one line.

    An engine that reports a clock without a load is present with None, so a
    busy encoder is never recorded as an idle one.
    """
    sample = {}
    for name, label in ENGINES.items():
        match = re.search(ENGINE.format(label), line)
        if match:
            off, load, _ = match.groups()
            sample[f"{name}_percent"] = 0 if off else int(load) if load else None
    power = re.search(r"\bVDD_IN\s+(\d+)mW", line)
    if power:
        sample["watts"] = int(power.group(1)) / 1000
    return sample


def summarize(samples, start, end):
    """Mean and peak of every field sampled inside the window."""
    inside = [sample for at, sample in samples if start <= at <= end]
    summary = {"samples": len(inside)}
    for field in sorted({field for sample in inside for field in sample}):
        values = [sample[field] for sample in inside if field in sample]
        # Averaging only the idle samples would report a busy engine as idle.
        if None in values:
            values = []
        summary[field] = (
            {"mean": round(sum(values) / len(values), 2), "max": max(values)} if values else None
        )
    return summary


def record(log):
    with open(log, "w", buffering=1, encoding="utf-8") as file:
        for line in sys.stdin:
            file.write(json.dumps([time.time(), line.strip()]) + "\n")


def main():
    command, log = sys.argv[1:3]
    if command == "record":
        return record(log)
    lines = pathlib.Path(log).read_text(encoding="utf-8").splitlines()
    samples = [(at, parse(line)) for at, line in map(json.loads, lines)]
    root = pathlib.Path(sys.argv[3])
    results = json.loads((root / "results.json").read_text(encoding="utf-8"))
    columns = ("gpu_percent", "nvenc_percent", "nvdec_percent", "vic_percent", "watts")
    lines = ["", "## Jetson hardware", "", "Mean / peak over each measurement window.", ""]
    lines.append("| Cell | GPU % | NVENC % | NVDEC % | VIC % | Watts |")
    lines.append("| --- | --- | --- | --- | --- | --- |")
    for cell in results["cells"]:
        if cell["status"] != "pass":
            continue
        window = json.loads((root / cell["cell"] / "window.json").read_text(encoding="utf-8"))
        cell["jetson"] = summarize(samples, window["start"], window["end"])
        values = [cell["jetson"].get(column) for column in columns]
        shown = [f"{value['mean']} / {value['max']}" if value else "n/a" for value in values]
        lines.append(f"| {cell['cell']} | " + " | ".join(shown) + " |")
        gpu = cell["jetson"].get("gpu_percent")
        cell["metrics"]["gpu_percent"] = gpu and gpu["mean"]
        if not cell["jetson"]["samples"]:
            sys.exit("tegrastats recorded nothing during a cell")
    (root / "results.json").write_text(json.dumps(results, indent=2) + "\n", encoding="utf-8")
    report = analyze.report(results["metadata"], results["cells"]) + "\n".join(lines) + "\n"
    (root / "report.md").write_text(report, encoding="utf-8")
    print(report)


if __name__ == "__main__":
    main()

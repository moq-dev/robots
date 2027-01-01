"""Tests for the benchmark's arithmetic: `python3 -m unittest discover bench`."""

import json
import pathlib
import random
import sys
import tempfile
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).parent))

import analyze
import run
import tegrastats

MS = 1_000_000


class Percentile(unittest.TestCase):
    def test_nearest_rank(self):
        values = list(range(1, 101))
        random.Random(1).shuffle(values)
        self.assertEqual([analyze.percentile(values, p) for p in (0.5, 0.95, 0.99)], [50, 95, 99])
        self.assertEqual(analyze.percentile([7], 0.99), 7)
        self.assertIsNone(analyze.percentile([], 0.5))


class Delays(unittest.TestCase):
    def test_counts_loss_and_ignores_other_phases(self):
        sent = {0: 0, 1: 10 * MS, 2: 20 * MS, 3: 30 * MS}
        received = {0: 99 * MS, 1: 15 * MS, 3: 31 * MS}
        stats = analyze.delays(sent, received, 10 * MS, 30 * MS)
        self.assertEqual((stats["sent"], stats["received"], stats["delivered"]), (2, 1, 0.5))
        self.assertEqual(stats["p50_ms"], 5.0)

    def test_nothing_sent_is_not_full_delivery(self):
        self.assertIsNone(analyze.delays({}, {}, 0, 1)["delivered"])


class Recovery(unittest.TestCase):
    STEP, END = 10_000, 30_000

    def recover(self, delay_at):
        """Feed 30 fps video whose delay is `delay_at(ms)`, or None when lost."""
        sent, received = {}, {}
        for seq in range(1, 1000):
            at = seq * 1000 // 30
            sent[seq] = at * MS
            if delay_at(at) is not None:
                received[seq] = (at + delay_at(at)) * MS
        return analyze.recovery_ms(sent, received, self.STEP * MS, self.END * MS)

    def test_undisturbed_is_immediate(self):
        self.assertEqual(self.recover(lambda at: 50), 0)

    def test_measures_until_delay_falls(self):
        recovered = self.recover(lambda at: 1000 if self.STEP <= at < 15_000 else 50)
        self.assertAlmostEqual(recovered, 5_960, delta=80)

    def test_a_frozen_picture_is_not_recovered(self):
        self.assertIsNone(self.recover(lambda at: 50 if at < self.STEP else None))

    def test_a_short_lull_does_not_count(self):
        self.assertIsNone(self.recover(lambda at: 50 if at % 2000 < 1000 else 900))


class Cell(unittest.TestCase):
    def test_reads_one_cell(self):
        second = 10**9
        with tempfile.TemporaryDirectory() as directory:
            cell = pathlib.Path(directory)
            spec = {"viewers": 1, "step_rate": None}
            window = {"start": 0, "step": 5, "end": 10, "cpu_percent": {"robot_bridge": 12.0}}
            window["joins"] = {"0": second}
            digest = "6:abc"
            logs = {
                "robot-camera-front": [["tx", "camera/front", n, n * second] for n in range(10)],
                "robot-latched": [["tx", "/map", "9:def", 0], ["tx", "/tf_static", digest, 0]],
                "viewer-0": [["first", "camera/front", [720, 1280], 3 * second]]
                + [["rx", "camera/front", n, n * second + 40 * MS] for n in range(5)]
                + [["rx", "/tf_static", digest, 2 * second], ["rx", "/tf_static", digest, 9 * second]],
                "link": [
                    ["queue", name, {"bytes": n * 100, "drops": 0, "backlog": n}, n * second]
                    for name in ("uplink", "downlink")
                    for n in range(11)
                ],
            }
            (cell / "cell.json").write_text(json.dumps(spec))
            (cell / "window.json").write_text(json.dumps(window))
            for name, events in logs.items():
                # Teardown can cut the last line short.
                text = "\n".join(map(json.dumps, events)) + '\n["rx", "cam'
                (cell / f"{name}.jsonl").write_text(text)
            metrics = analyze.analyze(cell)
        self.assertEqual(metrics["uplink_bytes_per_second"], 100)
        self.assertEqual(metrics["steady"]["camera/front"]["delivered"], 0.5)
        self.assertEqual(metrics["steady"]["camera/front"]["p99_ms"], 40)
        self.assertEqual(metrics["join_to_first_frame_ms"]["max"], 2000)
        self.assertEqual(metrics["latched"]["/tf_static"]["late_join_ms"], 1000)
        self.assertFalse(metrics["latched"]["/map"]["delivered"])
        self.assertIsNone(metrics["gpu_percent"])


class FailedCleanup(unittest.TestCase):
    def test_still_returns_the_cell_record(self):
        class Bench:
            run_id, image = "bench", "image"

            def podman(self, *_):
                raise run.BenchError("podman is broken")

            def remove(self, _):
                raise run.BenchError("container is busy")

        with tempfile.TemporaryDirectory() as output:
            bench = Bench()
            bench.output = pathlib.Path(output)
            spec = {"scenario": "fanout", "leg": "zenoh", "viewers": 1, "bdp": 4}
            record = run.Cell(bench, {**spec, **run.SCENARIOS["fanout"]}).execute()
        self.assertEqual((record["status"], record["reason"]), ("failed", "podman is broken"))


class Tegrastats(unittest.TestCase):
    LINE = (
        "RAM 2457/15523MB (lfb 8x4MB) CPU [12%@729,off] EMC_FREQ 0%@2133 GR3D_FREQ 31%@[305] "
        "NVENC {} NVDEC off VIC_FREQ 7%@729 APE 200 VDD_IN 7412mW/5117mW VDD_SOC 1370mW/1370mW"
    )

    def test_parses_each_engine_format(self):
        self.assertEqual(
            tegrastats.parse(self.LINE.format("22%@499")),
            {"gpu_percent": 31, "nvenc_percent": 22, "nvdec_percent": 0, "vic_percent": 7, "watts": 7.412},
        )
        self.assertEqual(tegrastats.parse(self.LINE.format("off"))["nvenc_percent"], 0)
        self.assertIsNone(tegrastats.parse(self.LINE.format("499"))["nvenc_percent"])

    def test_a_clock_without_load_is_never_averaged_as_idle(self):
        samples = [(0, tegrastats.parse(self.LINE.format("off")))]
        samples += [(1, tegrastats.parse(self.LINE.format("499")))]
        self.assertIsNone(tegrastats.summarize(samples, 0, 1)["nvenc_percent"])

    def test_summary_stays_inside_the_window(self):
        samples = [(at, {"watts": at}) for at in range(10)]
        summary = tegrastats.summarize(samples, 2, 4)
        self.assertEqual(summary, {"samples": 3, "watts": {"mean": 3.0, "max": 4}})


if __name__ == "__main__":
    unittest.main()

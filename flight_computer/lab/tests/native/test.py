# Copyright (C) 2026 Control and Telemetry Systems GmbH
# SPDX-License-Identifier: GPL-3.0-or-later
"""Regression cases for the native firmware tasks and their shared replay inputs."""
import csv
import json
from pathlib import Path
import subprocess
import tempfile
from types import SimpleNamespace
import unittest

from cases import load_case, save
from scenarios import LIMIT, PAD, SAMPLE, assess, generate
from vega import sweep


# Independent Observatory ABI expectations for the CSV trace.
TRACE_SAMPLE = "92"
TRACE_SPAN_BEGIN = "50"
OP_EVENT = "32"


class NativeReplay(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        cls.binary = Path(tmp.name) / "vega-native"
        subprocess.run(["native/build.sh", cls.binary], check=True)

    def replay(self, data, *args):
        raw = subprocess.check_output([self.binary, *args], input=data, timeout=15)
        result = json.loads(raw)
        self.assertEqual(result["frames"] * SAMPLE.size, len(data))
        return result

    def test_stopped_sweep_keeps_every_announced_input(self):
        with tempfile.TemporaryDirectory() as temp:
            out = Path(temp)
            save(out / "runner.json", {"test": True})
            progress = []
            args = SimpleNamespace(out=out, seed=55, count=20, jobs=1)
            sweep(self.binary, args, lambda *p: progress.append(p), lambda: bool(progress))
            summary = json.loads((out / "summary.json").read_bytes())
            self.assertTrue(summary["cancelled"])
            self.assertEqual(summary["requested"], 20)
            self.assertEqual(summary["total"], 4)
            self.assertEqual(progress, [(4, 1, summary["delayed_worker_cases"])])
            for seed in range(55, 59):
                data, meta, native, runner = load_case(out, seed)
                self.assertEqual(meta["seed"], seed)
                self.assertEqual(data, generate(seed)[0])
                self.assertEqual(native["input_sha256"], meta["sha256"])
                self.assertTrue(runner["test"])
            with self.assertRaisesRegex(ValueError, "not found"):
                load_case(out, 59)

    def test_nominal_repeatability_and_trace(self):
        data, meta = generate(0)
        self.assertEqual(data, generate(0)[0])
        samples = self.binary.with_suffix(".samples.csv")
        marks = self.binary.with_suffix(".marks.csv")
        result = self.replay(data, "--trace", samples, "--marks", marks)
        self.assertEqual(result, self.replay(data))
        self.assertEqual(assess(result, meta), [])
        self.assertEqual([phase for _, phase in result["phases"]], list(range(1, 8)))
        self.assertEqual(result["queued"], result["events"])
        # Peripherals writes common enable again on each event.
        self.assertEqual([mask for _, mask in result["outputs"]], [0, 1, 1, 1, 1, 3, 1, 1, 5, 1, 1])
        with samples.open() as stream:
            times = [int(row["t_ms"]) for row in csv.DictReader(stream)]
        self.assertEqual(times, list(range(10, 10 * (result["frames"] + 1), 10)))
        frames, starts = [], []
        with marks.open() as stream:
            for row in csv.DictReader(stream):
                if row["kind"] == TRACE_SAMPLE:
                    frames.append((int(row["t_ms"]), int(row["value"])))
                if row["kind"] == TRACE_SPAN_BEGIN and row["subject"] == OP_EVENT:
                    starts.append([int(row["t_ms"]), int(row["value"])])
        self.assertEqual(frames, [(5 + 10 * i, i) for i in range(result["frames"])])
        self.assertEqual(starts, result["events"])

    def test_main_waits_for_apogee_action(self):
        data, meta = generate(2)
        result = self.replay(data)
        self.assertEqual(assess(result, meta), [])
        # MAIN is admitted while the worker is in the default 2 s APOGEE delay.
        starts = {event: ms for ms, event in result["events"]}
        admitted = {event: ms for ms, event in result["queued"]}
        self.assertLess(starts[4], admitted[5])
        self.assertLess(admitted[5], starts[5])
        self.assertEqual(starts[5] - starts[4], 2000)
        self.assertEqual(result["worker_delay_ms"][5], starts[5] - admitted[5])

    def test_pressure_freeze_finding(self):
        # A complete flight can still include a transient pressure fault.
        data, meta = generate(57)
        result = self.replay(data)
        self.assertEqual(result["errors_seen"], 0x4100)
        self.assertEqual(result["error_mask"], 0)
        self.assertEqual([phase for _, phase in result["phases"]], list(range(1, 8)))
        self.assertEqual(assess(result, meta), ["firmware error during nominal trajectory"])
        # Break the freeze with one pressure count during nine equal readings.
        rows = list(SAMPLE.iter_unpack(data))
        self.assertEqual(len({row[6] for row in rows[193:202]}), 1)
        changed = list(rows[197])
        changed[6] += 1
        rows[197] = changed
        control = self.replay(b"".join(SAMPLE.pack(*row) for row in rows))
        self.assertEqual(assess(control, meta), [])

    def test_preflight_sensor_faults(self):
        # The current FSM can request READY despite stale readings. An absent
        # IMU at startup leaves the calibration error latched after recovery.
        pad = generate(0)[0][:PAD * SAMPLE.size]
        for valid, expected in [(0, 0x26120), (1, 0x4100), (2, 0x22020), (3, 0x6120)]:
            with self.subTest(valid=valid):
                if valid == 3:  # Both drivers report success, both readings frozen.
                    fault = pad[:SAMPLE.size] * PAD
                else:
                    fault = b"".join(SAMPLE.pack(*row[:-1], valid) for row in SAMPLE.iter_unpack(pad))
                result = self.replay(fault)
                self.assertEqual(result["error_mask"], expected)
                self.assertEqual([phase for _, phase in result["phases"]], [1, 2])
                self.assertEqual(result["outputs"], [[0, 0], [result["phases"][-1][0], 1]])
                recovered = self.replay(fault + pad)
                self.assertEqual(recovered["error_mask"], expected & 0x20000)
                self.assertEqual(recovered["phases"], result["phases"])

    def test_invalid_samples_hold_last_readings(self):
        # An invalid frame carries arbitrary bytes. Compare with a stream that
        # explicitly repeats the affected sensor from the previous frame.
        data = generate(0)[0]
        rows = list(SAMPLE.iter_unpack(data))
        for valid in (0, 1, 2):
            with self.subTest(valid=valid):
                gap = list(rows)
                held = list(rows)
                for idx in range(PAD + 2, PAD + 14):
                    gap[idx] = (*rows[idx][:-1], valid)
                    imu = (rows[idx] if valid & 1 else held[idx - 1])[:6]
                    baro = (rows[idx] if valid & 2 else held[idx - 1])[6:8]
                    held[idx] = (*imu, *baro, 3)
                actual = self.replay(b"".join(SAMPLE.pack(*row) for row in gap))
                reference = self.replay(b"".join(SAMPLE.pack(*row) for row in held))
                self.assertEqual(actual, reference)

    def test_malformed_inputs(self):
        sample = SAMPLE.pack(1024, 0, 0, 0, 0, 0, 101250, 2000, 3)
        for data in (b"", sample + b"x", sample[:-4] + (4).to_bytes(4, "little"), sample * (LIMIT + 1)):
            with self.subTest(size=len(data)):
                proc = subprocess.run([self.binary], input=data, capture_output=True, timeout=15)
                self.assertEqual(proc.returncode, 2, proc.stderr)
                self.assertEqual(proc.stdout, b"")


if __name__ == "__main__":
    unittest.main()

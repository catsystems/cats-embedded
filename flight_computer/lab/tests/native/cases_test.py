# Copyright (C) 2026 Control and Telemetry Systems GmbH
# SPDX-License-Identifier: GPL-3.0-or-later
import json
from pathlib import Path
import tempfile
import unittest

from cases import archive, describe, load_case, save, store_input
from comparison import compare
from scenarios import PAD, SAMPLE, generate, recorded


def log_rows(offset=0):
    return {
        "rawImu": [dict(sensorId=0, ts=100 + 10*i, accelCounts=[0, -1024, i],
                        gyroCounts=[i, 0, -i]) for i in range(40)],
        "rawBaro": [dict(sensorId=0, ts=100 + 10*i + offset, pressureCounts=99000+i,
                         temperatureCounts=2300+i) for i in range(40)],
    }


class CaseTests(unittest.TestCase):
    def test_malformed_sensor_log(self):
        for malformed in (None, {}, {"log": []}, dict(log_rows(), rawImu=[None]),
                          dict(log_rows(), states=[{"ts": 1, "value": "READY"}])):
            with self.assertRaises(ValueError):
                recorded(malformed)

    def test_preserve_counts_align_half_grid_and_tag_pad(self):
        data, meta = recorded({"log": log_rows(5)})
        self.assertEqual(meta["barometer_offset_ms"], 5)
        self.assertEqual(meta["pad_frames"], PAD)
        rows = list(SAMPLE.iter_unpack(data))[PAD:]
        self.assertEqual(len(rows), 40)
        for i, row in enumerate(rows):
            self.assertEqual(row, (0, -1024, i, i, 0, -i, 99000+i, 2300+i, 3))

    def test_gap_and_timestamp_policy(self):
        log = log_rows()
        del log["rawImu"][32:35]
        del log["rawBaro"][30:33]
        with self.assertRaisesRegex(ValueError, "unpaired"):
            recorded(log)
        data, meta = recorded(log, True)
        self.assertEqual(meta["incomplete_frames"], 5)
        self.assertEqual([row[-1] for row in SAMPLE.iter_unpack(data)][PAD+30:PAD+36], [1, 1, 0, 2, 2, 3])
        for delta in (-10, -20, 3, 3600000):
            log = log_rows()
            log["rawBaro"][-1]["ts"] += delta
            with self.assertRaises(ValueError):
                recorded(log, True)
        for replacement in ([0, 0, 0], [2000, 0, 0]):
            log = log_rows()
            log["rawImu"][0]["accelCounts"] = replacement
            with self.assertRaises(ValueError):
                recorded(log)

    def test_jitter_is_bounded_and_explicit(self):
        log = log_rows(5)
        expected, _ = recorded(log)
        log["rawBaro"][0]["ts"] += 2
        log["rawImu"][24]["ts"] -= 1
        with self.assertRaises(ValueError):
            recorded(log, allow_gaps=True)
        actual, metadata = recorded(log, align_jitter=True)
        self.assertEqual(actual, expected)
        self.assertEqual(metadata["max_jitter_removed_ms"], 2)
        log["rawImu"][24]["ts"] -= 2
        with self.assertRaisesRegex(ValueError, "jitter"):
            recorded(log, align_jitter=True)

    def test_archive_and_selection_are_independent_of_generation(self):
        data, meta = generate(2)
        # Deliberately different bytes from a fresh seed 2.
        data = data[:-SAMPLE.size]
        meta = describe(data, meta)
        native = dict(input_sha256=meta["sha256"], findings=[])
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            (folder / "inputs").mkdir()
            save(folder / "runner.json", {})
            with (folder / "cases.jsonl").open("x") as stream:
                archive(folder, stream, data, meta, native)
            self.assertEqual(load_case(folder, 2), (data, meta, native, {}))
            with self.assertRaisesRegex(ValueError, "not found"):
                load_case(folder, 3)
            selected = folder / "case"
            selected.mkdir()
            store_input(selected, data, meta, {})
            save(selected / "native.json", native)
            self.assertEqual(load_case(selected), (data, meta, native, {}))
            for key, bad, expected in [("frames", 10, "frame count"), ("findings", "ok", "findings"),
                                       ("phases", [[0]], "timeline"), ("input_sha256", "", "different flight")]:
                with self.subTest(key=key):
                    malformed = dict(native, frames=meta["frames"], errors_seen=0, phases=[], queued=[],
                                     events=[], outputs=[])
                    malformed[key] = bad
                    (selected / "native.json").write_text(json.dumps(malformed))
                    with self.assertRaisesRegex(ValueError, expected):
                        load_case(selected)
            (selected / "native.json").write_text(json.dumps(native))
            (selected / "input.bin").write_bytes(data[:-1] + b"\xff")
            with self.assertRaisesRegex(ValueError, "SHA-256"):
                load_case(selected)
            raw = folder / "inputs/2.bin.gz"
            raw.write_bytes(raw.read_bytes()[:-2])
            with self.assertRaises((EOFError, OSError)):
                load_case(folder, 2)

    def test_incomplete_and_reproduced_fault_are_distinct(self):
        meta = dict(sha256="test", frames=1000)
        native = dict(phases=[[0, 1]], queued=[[0, 0]], events=[[0, 0]], outputs=[],
                      errors_seen=0x4100, findings=["missed launch"])
        board = dict(intact=True, continuous=True, frames=1000, deviceCrc32=1,
                     settings=[[1, 35], [2, 200], [3, 0xffffffff], [4, 0]], phaseMs=[[0, 1]],
                     queuedMs=[[0, 0]], workerMs=[[1, 0]], workerEndMs=[[2, 0]], outputsMs=[],
                     errorsMs=[[0, 0x612a], [20, 10], [1200, 0x410a], [1210, 10]], queueFailures=0,
                     recorderDrops=0, txFailures=0, rxGaps=0, rxRepairAttempts=0, rxRestored=0,
                     timing=dict(syncFailures=0, txPayloads=100), syntheticStops=[], openAttempts=0, opened=0,
                     healthyFileCloses=0, closeSpansEnded=0, removedMasks=[], scratchFiles=[])
        report = compare(meta, native, board, 1)
        self.assertEqual(report["status"], "matched")
        self.assertEqual(report["findings"], ["missed launch"])
        self.assertEqual(report["worker_delay_ms"], [1])
        self.assertEqual(compare(meta, native, board, 2)["status"], "incomplete")
        self.assertEqual(compare(meta, native, dict(board, continuous=False), 1)["status"], "incomplete")
        self.assertEqual(compare(meta, native, dict(board, phaseMs=[]), 1)["status"], "diverged")
        self.assertEqual(len(compare(meta, native, dict(board, rxGaps=1), 1)["findings"]), 2)
        board["timing"]["maxRxSilenceUs"] = 60_100_000
        self.assertIn("no valid UART receive frame for over 4.2 s", compare(meta, native, board, 1)["findings"])
        board["timing"]["maxRxSilenceUs"] = 1_000_000
        for key, value in [("firstPayloadDelayUs", 6_000_001), ("payloadTailUs", 200_001),
                           ("maxPayloadGapUs", 200_001), ("txPayloads", 0)]:
            with self.subTest(key=key):
                failed = dict(board, timing={**board["timing"], key: value})
                self.assertIn("10 Hz telemetry payload stream missing or interrupted",
                              compare(meta, native, failed, 1)["findings"])


if __name__ == "__main__":
    unittest.main()

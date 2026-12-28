# Copyright (C) 2026 Control and Telemetry Systems GmbH
# SPDX-License-Identifier: GPL-3.0-or-later
"""Exercise the same generated profile with the native tasks and replay loader."""
import csv
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
from types import SimpleNamespace
import unittest

import profiles
from cases import describe, load_case, save
from comparison import compare
from scenarios import assess, generate
from vega import run_case, sweep


# Keep the expected wire IDs independent of the firmware definitions.
TRACE_OUTPUT, TRACE_PROFILE = 90, 97
OUTPUT_IO1, OUTPUT_SERVO1, OUTPUT_SERVO2 = 4, 5, 6

PROFILE = {
    "acc_threshold": 36, "main_altitude": 150, "rec_elements": 0x2468ace0, "rec_speed": "50Hz",
    "battery_type": "LI-PO", "servo1_init_pos": 250, "servo2_init_pos": 750,
    "timer1_start": "APOGEE", "timer1_trigger": "CUSTOM_1", "timer1_duration": 123,
    "timer2_start": "CUSTOM_1", "timer2_trigger": "CUSTOM_2", "timer2_duration": 234,
    "ev_apogee": [2, 1, 1, 500, 2, 0], "ev_custom1": [4, 1, 5, 750], "ev_custom2": [4, 0, 6, 250],
}


class Profiles(unittest.TestCase):
    def test_defaults_and_equivalent_input(self):
        cfg = profiles.normalize({"ev_ready": [7, 1] + 14 * [0], "rec_speed": "100Hz"})
        self.assertEqual(cfg, profiles.normalize({}))
        self.assertEqual(profiles.settings(cfg), [[1, 35], [2, 200], [3, 0xffffffff], [4, 0]])
        self.assertEqual(profiles.profile_id(cfg), 0)
        self.assertEqual(profiles.header(PROFILE), profiles.header(profiles.normalize(PROFILE)))
        changed = dict(PROFILE, timer2_duration=235)
        self.assertNotEqual(profiles.profile_id(PROFILE), profiles.profile_id(changed))
        self.assertEqual(profiles.normalize({"rec_elements": 0})["rec_elements"], 0)

    def test_invalid_profile_never_becomes_source(self):
        for invalid in (
            None, {"enable_telemetry": False}, {"enable_testing_mode": True}, {"test_phrase": "test"},
            {"acc_threshold": 81}, {"acc_threshold": True}, {"rec_elements": -1}, {"rec_elements": 1 << 32},
            {"rec_speed": 10}, {"main_altitude": "10;"}, {"servo1_init_pos": 1001}, {"battery_type": []},
            {"ev_ready": [7]}, {"ev_liftoff": [7, 1]}, {"ev_custom2": [7, 2]}, {"ev_apogee": [0, 0, 2, 1]},
            {"ev_main_deployment": 9 * [3, 1]}, {"ev_custom1": [4, 2]}, {"ev_ready": [1, 32768]},
            {"timer1_start": "INVALID"}, {"timer4_duration": 1200001}, {"timer1_duration": 1},
            dict(PROFILE, timer2_trigger="APOGEE"),
        ):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                profiles.header(invalid)

    def test_custom_profile_comparison(self):
        # LIFTOFF without a recorder command must not require scratch files.
        config = profiles.normalize(dict(PROFILE, ev_liftoff=[]))
        meta = dict(sha256="test", frames=1000)
        native = dict(configuration=config, settings=profiles.settings(config), findings=[], errors_seen=0,
                      phases=[[0, 1], [50, 2], [80, 3]], queued=[[0, 0], [50, 1], [80, 2]],
                      events=[[0, 0], [50, 1], [80, 2]], outputs=[[50, 1]], servo1=[[0, 573]], servo2=[[0, 923]])
        board = dict(intact=True, continuous=True, frames=1000, deviceCrc32=1, settings=native["settings"],
                     phaseMs=native["phases"], queuedMs=native["queued"], workerMs=native["events"],
                     workerEndMs=native["events"], outputsMs=native["outputs"], servo1Ms=native["servo1"],
                     servo2Ms=native["servo2"], errorsMs=[], queueFailures=0, recorderDrops=0, txFailures=0,
                     rxGaps=0, rxRepairAttempts=0, rxRestored=0, timing=dict(syncFailures=0, txPayloads=100),
                     syntheticStops=[], openAttempts=0, opened=0, healthyFileCloses=0, closeSpansEnded=0,
                     removedMasks=[], scratchFiles=[])
        report = compare(meta, native, board, 1)
        self.assertEqual(report["status"], "matched")
        self.assertEqual(report["findings"], [])
        for change in (dict(settings=profiles.settings(PROFILE)), dict(outputsMs=[[50, 9]]), dict(servo2Ms=[])):
            self.assertEqual(compare(meta, native, dict(board, **change), 1)["status"], "diverged")
        self.assertTrue(compare(meta, native, dict(board, opened=1), 1)["findings"])

    def test_restarted_timers_and_unique_phase_events(self):
        cfg = profiles.normalize({
            "timer1_start": "READY", "timer1_trigger": "CUSTOM_1", "timer1_duration": 100,
            "timer2_start": "READY", "timer2_trigger": "CUSTOM_1", "timer2_duration": 110,
            "timer3_start": "CUSTOM_1", "timer3_trigger": "CUSTOM_2", "timer3_duration": 200,
            "timer4_start": "MAX_V", "timer4_trigger": "MAIN_DEPLOYMENT", "timer4_duration": 100,
        })
        # The second CUSTOM_1 restarts timer 3. MAIN arrives once, from
        # timer 4, before the phase would have requested the same event.
        phases = [[0, 1], [50, 2], [500, 3], [700, 4], [1000, 5], [1300, 6], [2000, 7]]
        events = [[0, 0], [50, 1], [150, 7], [160, 7], [360, 8], [500, 2], [700, 3], [800, 5], [1000, 4], [2000, 6]]
        result = dict(configuration=cfg, frames=250, phases=phases, queued=events, events=events, outputs=[])
        meta = dict(source="recording", recorded_phases=[], first_recorded_ms=0, pad_frames=0)
        self.assertEqual(assess(result, meta), [])
        self.assertIn("channel selected before liftoff", assess(dict(result, outputs=[[150, 3]]), meta))


class SelectedProfile(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        temp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(temp.cleanup)
        cls.build = Path(temp.name)
        root = Path(__file__).resolve().parents[3]
        for folder in ("src", "lab", "tests", "lib/FreeRTOS/Source/CMSIS_RTOS_V2", "lib/LittleFS"):
            shutil.copytree(root / folder, cls.build / folder,
                            ignore=shutil.ignore_patterns("__pycache__", "selected_profile.hpp"))
        (cls.build / "lab/selected_profile.hpp").write_text(profiles.header(PROFILE))
        cls.runner = cls.build / "runner"
        subprocess.run(["lab/native/build.sh", cls.runner], cwd=cls.build, check=True)

    def test_replay_ram_override(self):
        includes = ("lab/native/mocks", "lab", "src", "src/target/VEGA",
                    "tests/recorder_queue/mocks", "lib/FreeRTOS/Source/CMSIS_RTOS_V2", "lib/LittleFS")
        subprocess.run([
            os.environ.get("CXX", "c++"), "-std=c++20", "-DCATS_REPLAY", "-DCATS_TRACE",
            '-DFIRMWARE_VERSION="test"', "-fshort-enums", "-ffunction-sections", "-fdata-sections",
            "-Wl,--gc-sections", *("-I" + path for path in includes),
            "lab/tests/native/profile.cpp", "src/config/cats_config.cpp", "-o", "loader",
        ], cwd=self.build, check=True)
        subprocess.run([self.build / "loader"], check=True)

    def test_native_actions_and_timer_chain(self):
        marks = self.build / "marks.csv"
        data, meta = generate(2)
        result = run_case(self.runner, data, describe(data, meta), self.build, configuration=PROFILE)
        self.assertEqual(result["settings"], profiles.settings(PROFILE))
        self.assertEqual(result["configuration"], profiles.normalize(PROFILE))
        self.assertEqual(result["findings"], [])
        with self.assertRaisesRegex(ValueError, "profile does not match"):
            run_case(self.runner, data, describe(data, meta), configuration={})
        dropped = dict(result, queued=[pair for pair in result["queued"] if pair[1] != 8])
        self.assertTrue(assess(dropped, meta))
        self.assertEqual(result["errors_seen"], 0)
        started = {event: ms for ms, event in result["events"]}
        admitted = {event: ms for ms, event in result["queued"]}
        # The one-shot timers fire during blocking APOGEE and MAIN actions.
        self.assertEqual(admitted[7], started[4] + 123)
        self.assertEqual(started[7], started[4] + 500)
        self.assertEqual(admitted[8], started[7] + 234)
        self.assertEqual(started[8], started[5] + 2000)
        with marks.open() as stream:
            next(stream)
            trace = [tuple(map(int, row)) for row in csv.reader(stream)]
        self.assertEqual([[s, v] for _, k, s, v in trace if k == TRACE_PROFILE], profiles.settings(PROFILE))
        self.assertEqual([(t, v) for t, k, s, v in trace if (k, s) == (TRACE_OUTPUT, OUTPUT_IO1)],
                         [(started[7], 1), (started[8], 0)])
        self.assertEqual([(t, s, v) for t, k, s, v in trace if k == TRACE_OUTPUT and s in (OUTPUT_SERVO1, OUTPUT_SERVO2)],
                         [(0, OUTPUT_SERVO1, 573), (0, OUTPUT_SERVO2, 923),
                          (started[7], OUTPUT_SERVO1, 923), (started[8], OUTPUT_SERVO2, 573)])
        self.assertEqual(result["servo1"], [[started[7], 923]])
        self.assertEqual(result["servo2"], [[started[8], 573]])

    def test_custom_sweep_retains_profile(self):
        output = self.build / "sweep"
        output.mkdir()
        save(output / "runner.json", {"test": True})
        args = SimpleNamespace(out=output, seed=2, count=1, jobs=1)
        self.assertEqual(sweep(self.runner, args, configuration=PROFILE), 0)
        result = load_case(output, args.seed)[2]
        self.assertEqual(result["configuration"], profiles.normalize(PROFILE))
        self.assertEqual(result["findings"], [])


if __name__ == "__main__":
    unittest.main()

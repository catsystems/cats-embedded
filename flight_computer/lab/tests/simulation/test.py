# Copyright (C) 2026 Control and Telemetry Systems GmbH
# SPDX-License-Identifier: GPL-3.0-or-later
import unittest

from scenarios import PAD, SAMPLE, assess, generate as classic
from simulator import generate, thrust, atmosphere, MOTORS, FAULTS, SEVERITY, HIGH, options_for


class SimulationTests(unittest.TestCase):
    def test_seed_and_legacy_input_identity(self):
        self.assertEqual(generate(2, {"mode": "classic"}), classic(2))
        self.assertEqual(generate(0), generate(0))
        self.assertNotEqual(generate(0)[0], generate(1)[0])

    def test_real_motor_data_preserves_impulse_and_has_physical_mass(self):
        for motor in MOTORS:
            with self.subTest(motor=motor["id"]):
                self.assertAlmostEqual(sum(thrust(motor["id"]))/100, motor["impulse_ns"], places=4)
                high = motor["id"] in HIGH
                data, meta = generate(9, {"altitude": "high" if high else "typical", "motor": motor["id"]})
                params, truth = meta["parameters"], meta["truth"]
                self.assertEqual(params["motor"], motor)
                self.assertGreater(params["mass_kg"], motor["mass_kg"])
                self.assertLess(truth["liftoff_ms"], truth["burnout_ms"])
                self.assertLess(truth["burnout_ms"], truth["apogee_ms"])
                self.assertLess(truth["apogee_ms"], truth["contact_ms"])
                self.assertLess(truth["contact_ms"], len(data)//24*10)
                self.assertEqual(truth["contact_ms"] / 10 + 600, len(data)//24)
                if high:
                    self.assertTrue(params["extrapolated"])
                    self.assertTrue(20000 <= truth["peak_m"] <= 30000)
                self.assertTrue(all(10 < row[6] < 200000 and row[-1] == 3 for row in SAMPLE.iter_unpack(data)))

    def test_standard_atmosphere_and_sensor_envelope(self):
        # Rounded geometric-altitude references from the 1976 atmosphere.
        for altitude, expected in [(0,101325), (11000,22699), (20000,5529), (30000,1197)]:
            pressure, density, _ = atmosphere(altitude)
            self.assertAlmostEqual(pressure, expected, delta=2)
            self.assertGreater(density, 0)
        raw, meta = generate(12, {"altitude":"high"})
        self.assertGreater(meta["truth"]["peak_m"], 29000)
        self.assertLess(min(r[6] for r in SAMPLE.iter_unpack(raw)), 1600)

    def test_mid_band_crosses_the_first_atmospheric_boundary(self):
        peaks = []
        for seed in range(6):
            _, meta = generate(seed, {"altitude": "mid"})
            peaks.append(meta["truth"]["peak_m"])
            self.assertTrue(meta["parameters"]["extrapolated"])
            self.assertTrue(7000 <= peaks[-1] <= 20000)
        self.assertLess(min(peaks), 11000)
        self.assertGreater(max(peaks), 11000)

    def test_one_fault_with_exact_pre_fault_control(self):
        raw, model = generate(0)
        for kind in FAULTS:
            with self.subTest(fault=kind):
                data, meta = generate(0, {"mode":"stress", "fault":kind})
                fault = meta["parameters"]["fault"]
                self.assertEqual(kind, fault["id"])
                start = fault["start_ms"]//10 - 1
                self.assertGreaterEqual(start, PAD)
                self.assertGreater(fault["duration_ms"], 0)
                self.assertEqual(raw[:start*24], data[:start*24])
                self.assertNotEqual(raw, data)
                if kind not in ("late", "failed"):
                    self.assertEqual(meta["truth"], model["truth"])
                if kind == "failed":
                    self.assertIsNone(meta["truth"]["drogue_ms"])
                if kind == "late":
                    self.assertEqual(meta["truth"]["drogue_ms"] - model["truth"]["drogue_ms"], 3000)

    def test_reproduces_raw_gap_sizes_without_deleting_time(self):
        control, _ = generate(5)
        for severity, missing in zip(SEVERITY, (3, 9, 29)):
            data, meta = generate(5, {"mode":"stress", "severity":severity, "fault":"gap"})
            self.assertEqual(len(data), len(control))
            times = [(k+1)*10 for k, row in enumerate(SAMPLE.iter_unpack(data)) if not row[8]]
            self.assertEqual(times, list(range(times[0], times[0]+missing*10, 10)))
            self.assertEqual(times[0], meta["parameters"]["fault"]["start_ms"])

    def test_expected_transient_flags_dont_hide_sticky_or_unrelated_errors(self):
        _, case = generate(1, {"mode": "stress", "fault": "gap"})
        result = dict(phases=[[0, 1]], queued=[], events=[], outputs=[], errors_seen=0x6120, error_mask=0)
        self.assertFalse(any("flags" in f for f in assess(result, case)))
        result.update(errors_seen=0x26120, error_mask=0x100)
        issues = assess(result, case)
        self.assertIn("unexpected firmware flags during stress: 0x20000", issues)
        self.assertIn("unresolved firmware flags after stress: 0x100", issues)

    def test_invalid_combinations_do_not_silently_substitute_motors(self):
        for options in [{"mode":"bad"}, {"motor":"bogus"}, {"motor":"H135","altitude":"high"},
                        {"motor":"O6000"}, {"fault":"unknown"}, {"severity":"?"}, {"executable":"/tmp/untrusted"}]:
            with self.assertRaises(ValueError):
                options_for(options)


if __name__ == "__main__":
    unittest.main()

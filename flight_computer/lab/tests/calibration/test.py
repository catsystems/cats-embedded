# Copyright (C) 2026 Control and Telemetry Systems GmbH
# SPDX-License-Identifier: GPL-3.0-or-later
import json
import struct
import tempfile
import unittest
from pathlib import Path

import calibration as c
from scenarios import PAD, SAMPLE, generate


def cfl(times, extra=False):
    log = bytearray(b'3.0.2\0' + struct.pack('<III', 0, 512, 3))
    for t in times:
        log.extend(struct.pack('<II6h', t, 16, -1024, 1, 2, 4, 5, 6))
        log.extend(struct.pack('<IIii', t, 32, 99000+t, 1999))
    if extra:
        log.extend(struct.pack('<IIii', times[-1]+10, 32, 90000, 2020))
    return bytes(log)


class CalibrationTests(unittest.TestCase):
    def test_paired_prefix_no_padded_samples_or_gap_interpolation(self):
        rows, main, audit = c.decode(cfl([0, 10], extra=True) + b'end')
        self.assertEqual(rows, [(-1024, 1, 2, 4, 5, 6, 99000+t, 1999, 3) for t in (0, 10)])
        self.assertIsNone(main)
        self.assertTrue(audit['orphan_final_baro'])
        self.assertFalse(audit['recorded_touchdown'])
        self.assertEqual(audit['trailing_bytes'], 3)
        rows, _, audit = c.decode(cfl([0, 10, 310]))
        self.assertIsNone(rows)
        self.assertEqual(audit['gaps'], [dict(after_liftoff_ms=20, missing=29)])

    def test_rejects_ambiguous_timestamps_invalid_counts_and_unrecognized_blocks(self):
        for raw in (cfl([0, 0]), cfl([0, 7]), cfl([0, 10]) + bytes(257)):
            with self.assertRaises(ValueError):
                c.decode(raw)
        with self.assertRaises(ValueError):
            c.features([(0,)*9] * 500)

    def test_checksum_mismatch_fails_before_parsing(self):
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            root.joinpath('broken.cfl').write_bytes(b'??')
            root.joinpath('manifest.json').write_text(json.dumps(
                dict(flights=[dict(path='broken.cfl', sha256='0'*64, size=2)])))
            with self.assertRaisesRegex(ValueError, 'checksum'):
                c.calibrate(root)

    def test_holdouts_omit_entire_flights_and_score_sensor_bytes_only(self):
        data, _ = generate(0)
        measure = c.features(list(SAMPLE.iter_unpack(data[(PAD - 75)*SAMPLE.size:])))
        cohort = [dict(measure, id=str(i), sha256=str(i), burn_s=measure['burn_s'] + i)
                  for i in range(3)]
        cohort[0]['main_mps'] = None
        folds = []

        def fake(seed, profiles):
            folds.append([p['id'] for p in profiles])
            return data, dict(truth=dict(peak_m=1e10))

        report = c.validate(dict(profiles=cohort, excluded=[], observed_max_m=9), 1, generate, fake)
        self.assertEqual(folds, [['1', '2'], ['0', '2'], ['0', '1']])
        self.assertEqual(report['shape']['baseline'], 0)
        self.assertEqual(report['shape']['realistic'], 0)
        by_key = {r['key']: r for r in report['metrics']}
        self.assertEqual(by_key['main_mps']['count'], 2)
        self.assertEqual(by_key['peak_m']['realistic'], 0)
        self.assertEqual(by_key['burn_s']['realistic'], 1)
        self.assertEqual(by_key['burn_s']['direction'], 'unchanged')

    @unittest.skipUnless((c.CORPUS/'manifest.json').is_file(), 'optional public CFL corpus')
    def test_real_corpus_checksums_and_raw_eligibility(self):
        fitted = c.calibrate(c.CORPUS)
        self.assertEqual(fitted, json.loads((c.HERE/'calibration.json').read_bytes()))
        self.assertEqual(len(fitted['profiles']), 10)
        self.assertEqual(sum(p['orphan_final_baro'] for p in fitted['profiles']), 1)
        self.assertEqual([p['gaps'][0]['missing'] for p in fitted['excluded']], [29, 9])
        self.assertEqual(sum(p['recorded_touchdown'] for p in fitted['profiles']), 5)
        self.assertTrue(4600 < fitted['observed_max_m'] < 4800)

    def test_published_validation_covers_the_bundled_models(self):
        report = json.loads((c.HERE/'validation.json').read_bytes())
        calibration = json.loads((c.HERE/'calibration.json').read_bytes())
        self.assertEqual([f['id'] for f in report['folds']], [p['id'] for p in calibration['profiles']])
        self.assertEqual(report['flights'], len(calibration['profiles']))
        ids = {p['id'] for p in calibration['profiles']}
        for fold in report['folds']:
            self.assertEqual(set(fold['sampled']), ids - {fold['id']})
        self.assertEqual(report['excluded'], len(calibration['excluded']))
        self.assertEqual(report['observed_max_m'], calibration['observed_max_m'])
        for name, sha in report['sha256'].items():
            self.assertEqual(c.digest((c.HERE/name).read_bytes()), sha, 'stale validation for ' + name)
        for row in report['metrics'] + [report['shape']]:
            self.assertTrue(0 < row['count'] <= report['flights'])
            self.assertEqual(c.direction(row['baseline'], row['realistic']), row['direction'])


if __name__ == '__main__':
    unittest.main()

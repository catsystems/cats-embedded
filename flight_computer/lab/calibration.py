#!/usr/bin/env python3
# Copyright (C) 2026 Control and Telemetry Systems GmbH
# SPDX-License-Identifier: GPL-3.0-or-later
"""Offline, stdlib-only Vega calibration and whole-flight holdout checks.

Run 'python3 -B calibration.py' from the checkout. Originals are read only.
The desktop generator consumes the resulting JSON and never needs the CFLs.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
from statistics import median, mean, pstdev
import struct

HERE = Path(__file__).resolve().parent
CORPUS = HERE.parents[2] / 'cats-tools/cats-estimator-lab/test-data/public-flights'
# Fixed record sizes shared with cats-estimator-lab/src-tauri/src/cfl.rs.
SIZES = {16: 12, 32: 8, 64: 12, 128: 8, 256: 8, 512: 4, 1024: 8, 2048: 4, 4096: 9, 8192: 2}
FRAME_MS = 10
BINS = 12


def decode(raw):
    """Read sensor 0 at acquisition timestamps. No synthetic pad or gap filling."""
    version = raw.partition(b'\0')[0]
    if not 1 <= len(version) <= 64 or not all(32 <= c <= 126 for c in version):
        raise ValueError('invalid CFL header')
    pos = len(version) + 1
    imu, baro, states = {}, {}, {}
    while pos + 8 <= len(raw):
        t, kind = struct.unpack_from('<II', raw, pos)
        n = SIZES.get(kind & ~15)
        if n is None or pos + 8 + n > len(raw):
            break
        if kind in (16, 32):
            channel = imu if kind == 16 else baro
            if channel and t <= next(reversed(channel)):
                raise ValueError('duplicate or reversed sensor timestamp')
            channel[t] = struct.unpack_from('<6h' if kind == 16 else '<ii', raw, pos + 8)
        elif kind == 512:
            states.setdefault(struct.unpack_from('<I', raw, pos + 8)[0], t)
        pos += 8 + n
    tail = len(raw) - pos
    if tail > 256 or not imu or not baro:
        raise ValueError('unknown or incomplete CFL stream')
    # Graz ends with a complete barometer record one tick beyond its last IMU.
    # Only the paired interval is eligible. Keep the original bytes untouched.
    extra = next(reversed(baro)) == next(reversed(imu)) + FRAME_MS
    if extra:
        baro.popitem()
    if imu.keys() != baro.keys():
        raise ValueError('unpaired interior raw samples')
    timestamps = list(imu)
    audit = dict(trailing_bytes=tail, orphan_final_baro=extra, frames=len(imu),
                 recorded_touchdown=7 in states)
    gaps = []
    for a, b in zip(timestamps, timestamps[1:]):
        if (b - a) % FRAME_MS:
            raise ValueError('off-grid raw samples')
        if b - a > FRAME_MS:
            gaps.append(dict(after_liftoff_ms=a + FRAME_MS - states[3], missing=(b-a)//FRAME_MS - 1))
    if gaps:
        return None, None, dict(audit, reason='raw sensor gap', gaps=gaps)
    main = (states[6] - timestamps[0]) // FRAME_MS if 6 in states else None
    return [(*imu[t], *baro[t], 3) for t in timestamps], main, audit


def residual(values):
    # Second difference cancels linear trends. Divide by the white-noise gain.
    return pstdev([x - 2*y + z for x, y, z in zip(values, values[1:], values[2:])]) / math.sqrt(6)


def features(rows, main=None):
    """Identical 100 Hz feature windows for recorded and simulated sensor bytes."""
    if len(rows) < 100 or any(r[8] != 3 or not 10 <= r[6] <= 200000 for r in rows):
        raise ValueError('need continuous 100 Hz IMU and pressure readings')
    pad = rows[:25]
    gravity = [median([r[j] for r in pad]) for j in range(3)]
    axis = max(range(3), key=lambda i: abs(gravity[i]))
    sign = math.copysign(1, gravity[axis])
    force = [r[axis]*sign/1024 for r in rows]
    p = [r[6] for r in rows]
    p0 = median(p[:25])
    if not 0.75 < math.hypot(*gravity)/1024 < 1.25:
        raise ValueError('first 250 ms are not stationary')
    # Observable boost is a proxy, not a measured motor burn. Detect both
    # transitions from counts so no simulator truth or filtered state leaks in.
    start = next((k for k in range(25, len(rows)-5) if min(force[k:k+5]) > 1.5), None)
    if start is None:
        raise ValueError('no sustained boost')
    end = next((k for k in range(start+15, len(rows)-8) if max(force[k:k+8]) < 1), None)
    if end is None:
        raise ValueError('no end of boost')
    boost = force[start:end]
    gyro = sorted(math.hypot(*r[3:6]) * 0.07 for r in rows[start:end])
    # Median over a moving half second suppresses single-sample pressure spikes.
    def altitude(k):
        return 44330 * (1 - (median(p[k:k+50]) / p0) ** (1/5.257))

    windows = [(k+25, altitude(k)) for k in range(end, len(p)-49, 25)]
    if not windows:
        raise ValueError('no coast data')
    apex, peak = max(windows, key=lambda row: row[1])
    # Two-second differences, away from the opening and impact. Fixed altitude
    # bands let us use the very same observations even without a terminal state.
    def descent(lower, upper):
        values = [(h - h2)/2 for (k, h), (_, h2) in zip(windows, windows[8:])
                  if k >= apex+800 and lower < h2 < h < upper]
        return median(values) if len(values) >= 4 else None

    shock = [math.hypot(*r[:3])/1024 for r in rows[apex:apex+800]]
    metrics = dict(
        pad_pa=p0, noise_pa=pstdev(p[:25]), pad_rms_g=pstdev(force[:25]),
        pad_bias_g=math.hypot(*gravity)/1024-1, pad_gyro_dps=median(math.hypot(*r[3:6])*0.07 for r in pad),
        # Separate sensor offset from movement in the pad window. Treating a
        # static rate as independent white noise can block gyro calibration.
        gyro_quiet_dps=median(pstdev(r[k] for r in pad)*.07 for k in range(3, 6)),
        tilt_deg=math.degrees(math.acos(abs(gravity[axis])/math.hypot(*gravity))),
        burn_s=(end-start)/100, peak_g=sorted(boost)[int(.99*len(boost))], boost_g=mean(boost),
        boost_rms_g=residual(boost), gyro_dps=gyro[int(.90*len(gyro))], boost_noise_pa=residual(p[start:end]),
        peak_m=peak, coast_s=(apex-end)/100,
        drogue_mps=descent(max(500, 0.45*peak), 0.90*peak), main_mps=descent(30, 150),
        main_m=altitude(main-25) if main and 25 <= main <= len(p)-25 else None,
        shock_g=max(shock) if len(shock) == 800 else None,
        opening_s=shock.index(max(shock))/100 if len(shock) == 800 else None)
    profile = {k: round(v, 6) if v is not None else None for k, v in metrics.items()}
    profile['gyro_bias_dps'] = [round(median(r[k] for r in pad)*.07, 6) for k in range(3, 6)]
    # Amplitude and duration are scored separately from shape. Use equal
    # fractions of each detected boost, irrespective of its sample count.
    profile['boost_shape'] = [round(mean(boost[j*len(boost)//BINS:(j+1)*len(boost)//BINS])
                                    / metrics['boost_g'], 6) for j in range(BINS)]
    return profile


def digest(data):
    return hashlib.sha256(data).hexdigest()


def calibrate(folder):
    manifest = (folder/'manifest.json').read_bytes()
    profiles, excluded, seen = [], [], set()
    for item in json.loads(manifest)['flights']:
        path = item['path']
        if Path(path).name != path or not path.endswith('.cfl'):
            raise ValueError('expected a local CFL filename')
        raw = (folder/path).read_bytes()
        sha = digest(raw)
        if sha != item['sha256'] or len(raw) != item['size']:
            raise ValueError(f'{path}: checksum or size mismatch')
        if sha in seen:
            raise ValueError(f'{path}: duplicate flight')
        seen.add(sha)
        rows, main, audit = decode(raw)
        record = dict(id=item['id'], title=item['title'], sha256=sha, **audit)
        if rows is None:
            excluded.append(record)
        else:
            profiles.append(dict(record, **features(rows, main)))
    return dict(version=1, manifest_sha256=digest(manifest),
                observed_max_m=max(p['peak_m'] for p in profiles), profiles=profiles, excluded=excluded)


# Each validation feature must be observable in sensor bytes alone. In particular,
# main_m is an onboard decision, so it can inform a profile but is never scored.
METRICS = (
    ('burn_s', 'Boost duration', 's'),
    ('boost_g', 'Mean boost force', 'g'),
    ('peak_g', 'Boost force p99', 'g'),
    ('boost_rms_g', 'Boost vibration', 'g'),
    ('gyro_dps', 'Boost rotation p90', '°/s'),
    ('noise_pa', 'Pad pressure noise', 'Pa'),
    ('boost_noise_pa', 'Boost pressure residual', 'Pa'),
    ('pad_rms_g', 'Pad acceleration noise', 'g'),
    ('coast_s', 'Coast to pressure apex', 's'),
    ('peak_m', 'Pressure height above pad', 'm'),
    ('shock_g', 'Peak force after apex', 'g'),
    ('opening_s', 'Time to peak after apex', 's'),
    ('drogue_mps', 'Upper descent speed', 'm/s'),
    ('main_mps', 'Low descent speed', 'm/s'),
)


def direction(old, new):
    if old is None or new is None:
        return 'unavailable'
    return 'improved' if new < old else 'regressed' if new > old else 'unchanged'


def middle(values):
    return round(median(values), 6) if values else None


def ensemble(simulate, n):
    """Only consume the paired raw bytes, never the generator's event timestamps."""
    from scenarios import PAD, SAMPLE
    predictions, sampled = [], set()
    for seed in range(n):
        data, meta = simulate(seed)
        # A profile ID is used for the holdout audit only, never as a score.
        if source := meta.get('parameters', {}).get('profile_id'):
            sampled.add(source)
        # Match the real log's short pad window. The artificial stationary
        # lead-in used by firmware initialization must not affect calibration.
        predictions.append(features(list(SAMPLE.iter_unpack(data[(PAD - 75)*SAMPLE.size:]))))
    scores = {}
    support = {}
    for key, _, _ in METRICS:
        values = [p[key] for p in predictions if p[key] is not None]
        scores[key] = middle(values)
        support[key] = len(values)
    shape = [middle(values) for values in zip(*(p['boost_shape'] for p in predictions))]
    return dict(scores=scores, support=support, shape=shape, sampled=sorted(sampled))


def shape_error(actual, predicted):
    return round(100 * math.sqrt(mean((a-p)**2 for a, p in zip(actual, predicted))), 6)


def validate(calibration, seeds, classic, realistic):
    """Freeze each holdout, train only from the other flights, then score both models."""
    profiles = calibration['profiles']
    if len(profiles) < 3 or seeds < 1:
        raise ValueError('at least three recordings and one seed required')
    # The previous simulator uses no training data. Its seed results are identical
    # in all folds, so compute them once rather than ten times.
    reference = ensemble(classic, seeds)
    folds = []
    for holdout in profiles:
        training = [p for p in profiles if p['sha256'] != holdout['sha256']]
        run = ensemble(lambda seed: realistic(seed, profiles=training), seeds)
        if not set(run['sampled']) <= {p['id'] for p in training}:
            raise ValueError('generator used a profile outside its training fold')
        folds.append(dict(id=holdout['id'], **run))
    metrics = []
    for key, label, unit in METRICS:
        observed, old, new = [], [], []
        for flight, fold in zip(profiles, folds):
            value = flight[key]
            baseline, predicted = reference['scores'][key], fold['scores'][key]
            if value is None or baseline is None or predicted is None:
                continue  # score only observations supported on both sides
            observed.append(value)
            old.append(abs(value - baseline))
            new.append(abs(value - predicted))
        metrics.append(dict(key=key, label=label, unit=unit, count=len(old),
                            median=middle(observed), baseline=middle(old), realistic=middle(new),
                            direction=direction(middle(old), middle(new))))
    old_shape = middle([shape_error(p['boost_shape'], reference['shape']) for p in profiles])
    new_shape = middle([shape_error(p['boost_shape'], f['shape']) for p, f in zip(profiles, folds)])
    shape = dict(label='Normalized boost shape', unit='%', bins=BINS, count=len(folds),
                 baseline=old_shape, realistic=new_shape, direction=direction(old_shape, new_shape))
    return dict(version=1, flights=len(profiles), excluded=len(calibration['excluded']),
                observed_max_m=calibration['observed_max_m'], seeds_per_fold=seeds,
                method='Leave one recording out. Compare the median of seeds 0 through '
                       f'{seeds-1} with each held-out observation. Report the median absolute error.',
                limitations=[
                    'Only typical flights are scored. High altitude and injected faults are extrapolations.',
                    'These logs have no independent trajectory reference, known motor IDs or launch masses.',
                    'Pressure height and the post-apex force peak are proxies. Only observed intervals are scored.',
                ], metrics=metrics, shape=shape, baseline=reference, folds=folds)


def encoded(data):
    return (json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False) + '\n').encode()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--corpus', type=Path, default=CORPUS)
    parser.add_argument('--seeds', default=32, type=int, help='deterministic seeds per fold')
    parser.add_argument('--check', action='store_true', help='compare without overwriting either JSON file')
    args = parser.parse_args()
    import scenarios
    import simulator
    fingerprints = {name: digest((HERE/name).read_bytes())
                    for name in ('motors.json', 'simulator.py', 'scenarios.py', 'calibration.py')}
    calibration = calibrate(args.corpus)
    payload = encoded(calibration)
    report = validate(calibration, args.seeds, scenarios.generate, simulator.generate)
    report['model'] = simulator.VERSION
    report['sha256'] = fingerprints
    report['sha256']['calibration.json'] = digest(payload)
    for name, raw in [('calibration.json', payload), ('validation.json', encoded(report))]:
        if args.check:
            if raw != (HERE/name).read_bytes():
                raise SystemExit(f'{name} differs. Review the inputs before regenerating it.')
        else:
            (HERE/name).write_bytes(raw)
    print(f"Calibrated on {report['flights']} flights. Excluded {report['excluded']} with gaps.")
    for row in report['metrics'] + [report['shape']]:
        print(f"{row['label']:30s} {row['baseline']} → {row['realistic']} {row['unit']} ({row['direction']})")


if __name__ == '__main__':
    main()

# Copyright (C) 2026 Control and Telemetry Systems GmbH
# SPDX-License-Identifier: GPL-3.0-or-later
"""Raw 100 Hz inputs shared by native Vega and the SWD replay mailbox."""
import hashlib
import math
import random
import struct
from statistics import median

from profiles import EVENTS, TIMERS

SAMPLE = struct.Struct("<6hiiI")
LIMIT = 360_000
PAD = 1200
G = 9.81


def digest(data):
    return hashlib.sha256(data).hexdigest()


def generate(seed):
    """Vertical point mass. Plan recovery independently of the firmware under test."""
    rng = random.Random(seed)
    uniform = rng.uniform
    burn = rng.randint(90, 255)
    thrust = uniform(5.5, 11.5)  # specific thrust in g, rectangular pulse
    body, drogue, main = uniform(75, 155), uniform(14, 26), uniform(5, 8)
    ground_p = uniform(87000, 102000)
    axis, sign = rng.randrange(3), rng.choice([-1, 1])
    noise_pa = uniform(1.5, 5.0)
    truth = {"liftoff_ms": (PAD + 1) * 10, "burnout_ms": (PAD + burn + 1) * 10}
    params = dict(burn_frames=burn, thrust_g=thrust, terminal_mps=[body, drogue, main],
                  pad_pa=ground_p, axis=axis, sign=sign, noise_pa=noise_pa)
    height = velocity = 0.
    apogee = opening = landed = None
    data = bytearray()
    for i in range(LIMIT):
        t = i - PAD
        if t < 0 or landed is not None:
            specific = G  # surface reaction
        else:
            if velocity < 0 and apogee is None:
                apogee = i
                truth.update(apogee_ms=(i + 1) * 10, peak_m=height)
            if apogee is not None and height <= 200 and opening is None:
                opening = i
                truth["below_main_ms"] = (i + 1) * 10
            # Ramp drag area over 0.8 seconds at each canopy opening.
            inv_v2 = 1 / body**2
            if apogee is not None:
                inv_v2 += min(1., (i - apogee) / 80) * (1 / drogue**2 - 1 / body**2)
            if opening is not None:
                inv_v2 += min(1., (i - opening) / 80) * (1 / main**2 - 1 / drogue**2)
            drive = thrust if t < burn else 0.
            density_ratio = (1 - height / 44330.) ** 4.257
            specific = G * (drive - velocity * abs(velocity) * density_ratio * inv_v2)
            accel = specific - G
            height += velocity * .01 + .00005 * accel
            velocity += accel * .01
            if height <= 0 and velocity < 0:
                height = velocity = 0.
                landed = i
                truth["contact_ms"] = (i + 1) * 10
                specific = G
        # Body-fixed IMU measures specific force. Quantize after adding noise.
        acc = [round(uniform(-4, 4)) for _ in range(3)]
        acc[axis] = max(-32768, min(32767, round(sign * specific * 1024 / G) + acc[axis]))
        pressure = round(ground_p * (1 - height / 44330.) ** 5.257 + uniform(-noise_pa, noise_pa))
        gyro = [round(uniform(-2, 2)) for _ in range(3)]
        data.extend(SAMPLE.pack(*acc, *gyro, pressure, 2000, 3))
        if landed is not None and i - landed == 600:
            return bytes(data), dict(source="vertical-v1", seed=seed, parameters=params, truth=truth)
    raise ValueError("trajectory exceeded the replay limit")


def recorded(log, allow_gaps=False, align_jitter=False):
    """Consume cats-estimator-lab's decode-only JSON, never its estimated states as inputs."""
    if not isinstance(log, dict):
        raise ValueError("expected an Estimator Lab log object")
    log = log.get("log", log)
    if not isinstance(log, dict) or any(not isinstance(log.get(k), list) for k in ("rawImu", "rawBaro")):
        raise ValueError("expected rawImu and rawBaro arrays")
    if not isinstance(log.get("states", []), list) or any(
            not isinstance(s, dict) or type(s.get("ts")) is not int or type(s.get("value")) is not int
            for s in log.get("states", [])):
        raise ValueError("invalid recorded phase observations")

    max_jitter = 0

    def index(rows, phase):
        nonlocal max_jitter
        result = {}
        for row in rows:
            if not isinstance(row, dict) or type(row.get("sensorId")) is not int:
                raise ValueError("expected a raw sensor row with a numeric sensorId")
            if row["sensorId"] != 0:
                continue
            ts = row["ts"]
            if type(ts) is not int or ts < 0:
                raise ValueError("timestamps must be nonnegative integer milliseconds")
            if align_jitter:
                # Estimator Lab timing_gaps uses nominal 0/5 ms phases and
                # integer jitter of at most 2 ms. Never interpolate counts.
                delta = (ts - phase + 5) % 10 - 5
                if abs(delta) > 2:
                    raise ValueError("timestamp outside the simulator's ±2 ms jitter range")
                max_jitter = max(max_jitter, abs(delta))
                ts -= delta
            if result and ts <= next(reversed(result)):
                raise ValueError("duplicate or nonmonotonic sensor timestamp")
            result[ts] = row
        if not result:
            raise ValueError("missing raw Vega sensor 0")
        return result

    imu, baro = index(log["rawImu"], 0), index(log["rawBaro"], 5)
    # Estimator Lab's 100 Hz simulator uses a separate barometer grid half
    # a sample later. Preserve that offset in metadata when pairing by cycle.
    offset = (next(iter(baro)) - next(iter(imu))) % 10
    if offset == 5:
        baro = {t - offset: row for t, row in baro.items()}
    else:
        offset = 0
    times = imu.keys() | baro.keys()
    start, stop = min(times), max(times)
    if any((t - start) % 10 for t in times) or stop - start >= 10 * (LIMIT - PAD):
        raise ValueError("expected at most one hour on a single 10 ms sample grid")
    data = bytearray()
    missing = 0
    for t in range(start, stop + 1, 10):
        a, b = imu.get(t), baro.get(t)
        if not (a and b):
            if not allow_gaps:
                raise ValueError(f"unpaired or missing raw sample at {t} ms; inspect it or use --allow-gaps")
            missing += 1
        if a and any(not isinstance(a[k], list) or len(a[k]) != 3 for k in ("accelCounts", "gyroCounts")):
            raise ValueError(f"expected two three-axis readings at {t} ms")
        axes = a["accelCounts"] + a["gyroCounts"] if a else [0] * 6
        pair = [b["pressureCounts"], b["temperatureCounts"]] if b else [0, 0]
        try:
            data.extend(SAMPLE.pack(*axes, *pair, int(bool(a)) + 2 * int(bool(b))))
        except struct.error as error:
            raise ValueError(f"invalid raw counts at {t} ms") from error

    # The file normally starts only ~750 ms before detected launch. Reuse the
    # first quarter second to estimate the stationary sensor baselines.
    if len(data) < SAMPLE.size * 25:
        raise ValueError("missing pad history")
    prefix = data[:25 * SAMPLE.size]
    for x, y, z, *_, valid in SAMPLE.iter_unpack(prefix):
        if valid != 3 or not 0.75 < math.hypot(x, y, z) / 1024 < 1.25:
            raise ValueError("cannot reconstruct a stationary pad from the first 250 ms")
    # Repeating a single vibration transient every 250 ms can prevent READY
    # forever. Use a labelled synthetic pad and keep every measured count.
    baseline = [int(median(column)) for column in zip(*SAMPLE.iter_unpack(prefix))]
    pad = bytearray()
    for i in range(PAD):
        row = baseline.copy()
        row[max(range(3), key=lambda k: abs(row[k]))] += 1 if i % 2 else -1
        row[6] += 1 if i % 2 else -1
        try:
            pad.extend(SAMPLE.pack(*row))
        except struct.error as error:
            raise ValueError("stationary pad baseline outside sensor range") from error
    return bytes(pad + data), dict(
        source="cats-estimator-lab", firmware=log.get("firmware"), first_recorded_ms=start,
        barometer_offset_ms=offset, max_jitter_removed_ms=max_jitter, pad_method="median-first-25-plus-minus-one",
        pad_frames=PAD, incomplete_frames=missing, trailing_bytes=log.get("trailingBytes"),
        warnings=log.get("warnings", []) + log.get("sensorWarnings", []),
        recorded_phases=log.get("states", []))


def _expected_events(result):
    """Merge phase transitions with one-shot timers started by the worker."""
    phases = [(t, -1, phase - 1) for t, phase in result["phases"]]
    cfg = result.get("configuration", {})
    if not any(cfg.get(f"timer{i}_duration") for i in TIMERS):
        return [event for _, _, event in phases]

    # A later start replaces a pending callback. Phase tasks run before the
    # timer service at the same tick. Timers with equal deadlines use FIFO.
    candidates = phases.copy()
    end = result["frames"] * 10
    for i in TIMERS:
        prefix = f"timer{i}_"
        duration = cfg[prefix + "duration"]
        if not duration:
            continue
        start, target = (EVENTS.index(cfg[prefix + field]) for field in ("start", "trigger"))
        starts = [(t, n) for n, (t, event) in enumerate(result["events"]) if event == start]
        for (t, order), (next_start, _) in zip(starts, starts[1:] + [(end + 1, 0)]):
            if t + duration < next_start:
                candidates.append((t + duration, order * len(TIMERS) + i, target))

    admitted = []
    for _, order, event in sorted(candidates):
        if order >= 0 and 1 not in admitted:  # timer service requires READY
            continue
        if event >= 7 or event not in admitted:
            admitted.append(event)
        if event == 6:  # TOUCHDOWN closes event admission
            break
    return admitted


def assess(result, meta):
    """Separate repeatable functional checks from observations with no ground truth."""
    findings = []
    phases = result["phases"]
    actual = [v for _, v in phases]
    expected = _expected_events(result)
    for key in ("queued", "events"):
        if [v for _, v in result[key]] != expected:
            findings.append(f"{key} disagree with phase transitions and timers")
    if actual != list(range(1, len(actual) + 1)):
        findings.append("skipped or repeated phase")
    times = {v: t for t, v in phases}
    if any(mask & 6 and t < times.get(3, math.inf) for t, mask in result["outputs"]):
        findings.append("channel selected before liftoff")
    result["worker_delay_ms"] = [b - a for (a, _), (b, _) in zip(result["queued"], result["events"])]
    if meta["source"] in ("vertical-v1", "sensor-v1"):
        stress = meta.get("parameters", {}).get("mode") == "stress"
        truth = meta["truth"]
        if actual != list(range(1, 8)):
            findings.append("incomplete phase sequence during stress" if stress else "nominal trajectory did not complete all phases")
        for phase, name in [(3, "liftoff"), (5, "apogee"), (7, "contact")]:
            if phase in times and times[phase] < truth[name + "_ms"]:
                findings.append(f"premature phase {phase} before modeled {name}")
        if stress:
            # A drop can legitimately trip the matching sensor and filter bits.
            # Never mask unrelated errors or flags still present at the end.
            fault = meta["parameters"]["fault"]["id"]
            expected_flags = {"gap": 0x6120, "freeze": 0x4100, "slow": 0x2020}.get(fault, 0)
            if result["error_mask"]:
                findings.append(f"unresolved firmware flags after stress: 0x{result['error_mask']:x}")
            unexpected = result["errors_seen"] & ~expected_flags
            if unexpected:
                findings.append(f"unexpected firmware flags during stress: 0x{unexpected:x}")
        elif result["errors_seen"]:
            findings.append("firmware error during nominal trajectory")
    else:
        # Align recorded phase observations with the *first* native raw frame.
        observed = {s["value"]: s["ts"] for s in meta["recorded_phases"]}
        missing = sorted(set(observed) - set(actual))
        if missing:
            findings.append(f"recorded phases absent from replay: {missing}")
        if 3 not in actual and 3 not in observed:
            findings.append("no liftoff in replay")
        offset = meta["first_recorded_ms"] - (meta["pad_frames"] + 1) * 10
        result["phase_delta_ms"] = {str(v): t + offset - observed[v] for t, v in phases if v in observed}
    return findings

# Copyright (C) 2026 Control and Telemetry Systems GmbH
# SPDX-License-Identifier: GPL-3.0-or-later
"""Seeded sensor inputs for Vega. Recovery is independent of the firmware under test."""
from functools import lru_cache
import json
import math
from pathlib import Path
import random
from statistics import median, NormalDist

from scenarios import LIMIT, PAD, SAMPLE, digest, generate as classic

HERE = Path(__file__).resolve().parent
G = 9.80665
DT = .01
VERSION = "sensor-v1"
MOTORS = json.loads((HERE / "motors.json").read_bytes())["motors"]
HIGH = {"O3400", "O6000"}
FAULTS = {
    "gap": "Missing sensor frames", "freeze": "Frozen pressure", "spike": "Pressure spike",
    "vent": "Blocked pressure port", "clip": "Accelerometer saturation", "rotation": "Sudden rotation",
    "late": "Late drogue", "failed": "Drogue failure", "slow": "IMU delayed at liftoff",
}
SEVERITY = ("mild", "moderate", "severe")
# A fixed, bounded noise table keeps 100 Hz sweeps inexpensive, including long descents.
NOISE = tuple(NormalDist().inv_cdf((i + .5) / 256) for i in range(256))


@lru_cache(maxsize=1)
def calibration():
    return json.loads((HERE / "calibration.json").read_bytes())


@lru_cache(maxsize=1)
def model_hash():
    return digest(b"".join((HERE / name).read_bytes() for name in
                           ("scenarios.py", "simulator.py", "calibration.json", "motors.json")))


def options_for(options):
    cfg = dict(mode="realistic", altitude="typical", motor="auto", fault="auto", severity="moderate")
    if options is not None:
        if not isinstance(options, dict) or not options.keys() <= cfg.keys():
            raise ValueError("Invalid simulation options")
        cfg.update(options)
    if (not all(isinstance(v, str) for v in cfg.values())
            or cfg["mode"] not in ("realistic", "classic", "stress")
            or cfg["altitude"] not in ("typical", "mid", "high")
            or cfg["fault"] not in ("auto", *FAULTS)
            or cfg["severity"] not in SEVERITY):
        raise ValueError("Unsupported simulation mode, altitude, fault or severity")
    if cfg["mode"] == "classic":
        return {"mode": "classic"}
    if cfg["motor"] != "auto" and not any(m["id"] == cfg["motor"] and
                                          (m["id"] in HIGH) == (cfg["altitude"] != "typical") for m in MOTORS):
        raise ValueError("Choose a motor for this altitude range")
    if cfg["mode"] != "stress":
        cfg.update(fault="auto", severity="moderate")
    return cfg


def atmosphere(height, pad_pa=101325.):
    """1976 standard atmosphere through 32 km. Relative pad pressure scales the column."""
    h = 6356766. * height / (6356766. + height)
    if h < 11000:
        temp = 288.15 - .0065 * h
        p = pad_pa * (temp / 288.15) ** 5.25588
    elif h < 20000:
        temp = 216.65
        p = pad_pa * .2233611 * math.exp((11000 - h) / 6341.62)
    else:
        temp = 216.65 + .001 * (h - 20000)
        p = pad_pa * .05403295 * (216.65 / temp) ** 34.1632
    return p, p / (287.05287 * temp), temp


@lru_cache(maxsize=24)
def thrust(motor_id):
    """Integrate each piecewise-linear measured segment across 10 ms bins."""
    points = next(m["curve"] for m in MOTORS if m["id"] == motor_id)
    bins = [0.] * math.ceil(points[-1][0] * 100)
    for (a, fa), (b, fb) in zip(points, points[1:]):
        slope = (fb - fa) / (b - a)
        for i in range(int(a * 100), math.ceil(b * 100)):
            lo, hi = max(a, i / 100), min(b, (i + 1) / 100)
            bins[i] += (fa + slope * (.5 * (hi + lo) - a)) * (hi - lo) * 100
    return tuple(bins)


def ascent(motor, mass, area, tilt, pad):
    """Vertical point mass, upward thrust component, density and transonic drag rise."""
    curve = thrust(motor["id"])
    per_newton = motor["propellant_kg"] / sum(curve)
    project = math.cos(math.radians(tilt))
    z = v = 0.
    launched = False
    for tick in range(18000):
        force = curve[tick] if tick < len(curve) else 0.
        p, rho, temp = atmosphere(z, pad)
        mach = v / math.sqrt(401.88 * temp)
        drag = .5 * rho * v * v * area * (1 + .65 * max(0., 1 - abs(mach - 1.12) / .56))
        dm = force * per_newton
        specific = (force * project - drag) / (mass - .5 * dm)
        mass -= dm
        if not launched:
            launched = specific > G
            if not launched:
                if tick >= len(curve):
                    raise ValueError("Motor curve cannot lift the selected mass")
                specific = G
        yield z, v, specific, p, rho, launched
        dv = DT * (specific - G)
        z += (v + .5 * dv) * DT
        v += dv
        if v < 0 and tick >= len(curve) - 1:
            return
    raise ValueError("Ascent exceeded the model horizon")


def trajectory(rng, profile, cfg, pad, tilt):
    extended = cfg["altitude"] != "typical"
    choices = [m for m in MOTORS if (m["id"] in HIGH) == extended]
    if cfg["motor"] != "auto":
        choices = [m for m in choices if m["id"] == cfg["motor"]]
    if extended:
        motor = rng.choice(choices)
        diameter = motor["diameter_mm"] / 1000
        # Cover the atmospheric layer transitions without changing existing high seeds.
        if cfg["altitude"] == "mid":
            bounds, mass_range, drag_range = (7000, 20000), (1.5, 2.6), (.19, .65)
        else:
            bounds, mass_range, drag_range = (20000, 30000), (1.25, 1.6), (.168, .29)
        # Extrapolated sensor tests. Reject out-of-band trajectories instead of
        # truncating an ascent or rescaling the motor curve.
        for _ in range(64):
            mass = motor["mass_kg"] * rng.uniform(*mass_range)
            area = .85 * diameter**2 * rng.uniform(*drag_range)
            path = list(ascent(motor, mass, area, tilt, pad))
            if bounds[0] <= path[-1][0] <= bounds[1]:
                return motor, mass, area, path
        raise ValueError("No flight in the selected altitude band for this seed")
    # Keep a profile's measured combination of boost, pressure apex and duration
    # together. Compare several draws to this training flight only. No flight has
    # a documented motor or launch mass. The selected analog is illustrative.
    best = None
    for motor in rng.sample(choices, min(4, len(choices))):
        thrust_n = motor["impulse_ns"] / motor["burn_s"]
        mass = thrust_n / (G * profile["boost_g"]) * rng.uniform(.85, 1.06) + .5 * motor["propellant_kg"]
        mass = max(motor["mass_kg"] * 1.5, mass)
        area = math.pi * (motor["diameter_mm"] * .001 * rng.uniform(.58, .9)) ** 2 * rng.uniform(.4, .69)
        path = list(ascent(motor, mass, area, tilt, pad))
        burn = len(thrust(motor["id"]))
        boost = sum(p[2] for p in path[:burn]) / (G * burn)
        score = sum(math.log(actual / profile[key]) ** 2 for actual, key in (
            (motor["burn_s"], "burn_s"), (path[-1][0], "peak_m"), (boost, "boost_g")))
        if best is None or score < best[0]:
            best = score, motor, mass, area, path
    return best[1:]


def choose_fault(seed, cfg, launch, apex, opening, motor):
    if cfg["mode"] != "stress":
        return None
    kind = cfg["fault"]
    if kind == "auto":
        kind = random.Random(f"single-fault:{seed}").choice(list(FAULTS))
    level = SEVERITY.index(cfg["severity"])
    durations = {
        "gap": (3, 9, 29), "freeze": (12, 50, 200), "spike": (2, 5, 12),
        "vent": (100, 300, 600), "clip": (3, 10, 30), "rotation": (15, 50, 100),
        "late": (100, 300, 600), "failed": (0, 0, 0), "slow": (4, 12, 30),
    }
    n = durations[kind][level]
    start = launch + 32
    magnitude = f"{n} frames"
    if kind == "gap":
        # Real raw-channel gaps start ~325 ms after liftoff, with 9 and 29 pairs absent.
        magnitude = f"{n} missing pairs"
    if kind == "clip":
        curve = thrust(motor["id"])
        start = max(launch, curve.index(max(curve)))
        magnitude = "Axial accelerometer at full scale"
    if kind == "rotation":
        magnitude = f"{(450, 1100, 2000)[level]} °/s"
    if kind == "spike":
        start = apex - 50
        magnitude = f"+{(150, 750, 3000)[level]} Pa"
    if kind == "vent":
        start = apex - n // 2
        magnitude = "Pressure port isolated"
    if kind == "slow":
        start = launch
        magnitude = "IMU holds the pad reading"
    if kind in ("late", "failed"):
        start = opening
        magnitude = f"+{n/100:g} s" if kind == "late" else "No drogue through main deployment"
    return dict(id=kind, name=FAULTS[kind], severity=cfg["severity"],
                start_ms=(PAD + start + 1) * 10, duration_ms=n * 10, magnitude=magnitude)


def generate(seed, options=None, *, profiles=None):
    """Return the existing 24-byte sensor stream and its model metadata."""
    cfg = options_for(options)
    if cfg["mode"] == "classic":
        return classic(seed)
    profiles = calibration()["profiles"] if profiles is None else profiles
    rng = random.Random(seed)
    f = rng.choice(profiles)

    def varied(key, lower, upper):
        value = f[key] if f[key] is not None else median(p[key] for p in profiles if p[key] is not None)
        return min(upper, max(lower, value * rng.uniform(.88, 1.12)))

    pad = round(f["pad_pa"] + rng.uniform(-400., 400.))
    tilt = varied("tilt_deg", .2, 14.)
    motor, mass, area, path = trajectory(rng, f, cfg, pad, tilt)
    launch = next(i for i, row in enumerate(path) if row[-1])
    apex = len(path) - 1
    peak = path[apex][0]
    opening = apex + round(100 * varied("opening_s", .12, 5.))
    drop_speed = varied("drogue_mps", 10, 52)
    main_speed = min(.95 * drop_speed, varied("main_mps", 4, 13))
    main_height = min(peak * .7, varied("main_m", 120, 550))
    shock = varied("shock_g", 1.5, 24)
    params = dict(mode=cfg["mode"], altitude=cfg["altitude"], version=VERSION, profile=f["title"],
                  profile_id=f["id"], motor=motor, mass_kg=mass, drag_area_m2=area, burn_s=motor["burn_s"],
                  main_m=main_height, main_mps=main_speed, drogue_mps=drop_speed, tilt_deg=tilt,
                  pad_pa=pad, noise_pa=varied("noise_pa", 2, 25), boost_rms_g=varied("boost_rms_g", .01, .45),
                  gyro_dps=varied("gyro_dps", 5, 900), axis=rng.randrange(3), sign=rng.choice([-1, 1]),
                  extrapolated=peak > max(p["peak_m"] for p in profiles) or peak < min(p["peak_m"] for p in profiles),
                  fault=choose_fault(seed, cfg, launch, apex, opening, motor))
    fault = params["fault"]
    kind = fault["id"] if fault else None
    if kind == "late":
        opening += fault["duration_ms"] // 10
    failed = kind == "failed"

    def ms(t):
        return (PAD + t + 1) * 10

    truth = dict(liftoff_ms=ms(launch), burnout_ms=ms(len(thrust(motor["id"]))),
                 peak_m=peak, apogee_ms=ms(apex), drogue_ms=None if failed else ms(opening))
    # Density-corrected terminal speeds and finite inflation. Firmware decisions
    # cannot feed back into the modeled sensor stream.
    main = contact = None
    z, v = peak, 0.
    rho0 = atmosphere(0, pad)[1]
    body = .5 * area / (mass - motor["propellant_kg"])
    drogue, canopy = G / (rho0 * drop_speed**2), G / (rho0 * main_speed**2)
    if failed:
        drogue = body
    for t in range(apex + 1, LIMIT - PAD - 600):
        if main is None and z <= main_height:
            main = t
            truth["below_main_ms"] = ms(t)
            if failed:
                fault["duration_ms"] = max(0, t - opening) * 10
        p, rho, _ = atmosphere(z, pad)
        drag = body + (drogue - body) * min(1., max(0., (t - opening) / 80))
        if main is not None:
            drag += (canopy - drag) * min(1., (t - main) / 95)
        specific = -rho * drag * v * abs(v)
        path.append((z, v, specific, p, rho, True))
        dv = DT * (specific - G)
        z += (v + .5 * dv) * DT
        v += dv
        if z <= 0:
            contact = t + 1
            truth["contact_ms"] = ms(contact)
            break
    if contact is None:
        raise ValueError("Flight is longer than the one-hour replay limit")
    raw = sensors(seed, path, f, params, opening, main, shock)
    step = max(1, len(path) // 140)
    samples = sorted({0, launch, apex, main, len(path)-1, *range(0, len(path), step)})
    height = [[0, 0]] + [[ms(i), round(path[i][0], 2)] for i in samples] + [[ms(contact), 0], [ms(contact + 600), 0]]
    return raw, dict(source=VERSION, seed=seed, parameters=params, truth=truth, modeled_height=height)


def count(x, limit=32767):
    return max(-limit - 1, min(limit, round(x)))


def sensors(seed, path, flight, params, opening, main, shock):
    """Body-axis IMU and vented pressure on the shared 100 Hz acquisition grid."""
    rng = random.Random(f"sensor-stream:{seed}")
    axis, sign = params["axis"], params["sign"]
    fault = params["fault"]
    kind = fault["id"] if fault else None
    start = fault["start_ms"] // 10 - PAD - 1 if fault else -PAD - 1
    stop = start + fault["duration_ms"] // 10 if fault else start
    level = SEVERITY.index(fault["severity"]) if fault else 0
    n = PAD + len(path) + 601
    data = bytearray(n * SAMPLE.size)
    bias = flight["pad_bias_g"] * rng.uniform(.8, 1.2)
    burn = math.ceil(params["burn_s"] * 100)
    tilt = math.radians(params["tilt_deg"])
    spin = params["gyro_dps"] * rng.choice([-1, 1])
    # Real logs cover only the last ~750 ms before launch. The preceding
    # calibration lead-in is stationary, not twelve seconds of ignition vibration.
    pad_noise = flight["pad_rms_g"]
    gyro_bias = flight["gyro_bias_dps"]
    # Quiet-axis scatter models stationary noise. Motion just before liftoff
    # belongs only to the short observed portion of pad history.
    gyro_noise = flight["gyro_quiet_dps"]
    vent = pad = params["pad_pa"]
    response = DT / (DT + rng.uniform(.018, .08))
    noise_pa = params["noise_pa"]
    boost_noise = max(noise_pa, flight["boost_noise_pa"])
    boost_rms = params["boost_rms_g"]
    # Draw these last. A recovery fault can change the stream length, but
    # the control and stress flight must be byte-identical before the fault.
    noise = rng.randbytes(8 * n)
    phase = 0.
    acc = [0, 0, 0]
    gyro = [0, 0, 0]
    for i in range(n):
        t = i - PAD
        j = i * 8
        valid = 3
        boosting = 0 <= t < burn
        if 0 <= t < len(path):
            _, v, force, pressure, density, _ = path[t]
            # Dynamic port pressure and a one-pole vent response precede sensor noise.
            pressure += .5 * density * v * v * (.009 + .004 * math.sin(phase))
            rate = spin * (.8 + .2 * math.sin(t * .07)) if boosting else spin * (.28 + .19 * math.sin(t * .026))
            phase += rate * (math.pi / 18000)
            axial = force / G
            lateral = .012 * math.sin(t * .05)
            sigma = boost_rms if boosting else max(.008, pad_noise)
            if t >= opening:
                # Approximate swinging under canopy. Recovery shocks are sensed locally.
                axial *= math.cos(.25 * math.sin(t * .035))
                lateral += .23 * math.sin(t * .035)
                sigma = max(sigma, .035)
            if kind != "failed" and 0 <= t - opening < 12:
                axial += shock * math.exp(-(t-opening) / 3) * math.cos((t-opening) * 1.4)
            if 0 <= t - main < 12:
                axial += .5 * shock * math.exp(-(t-main) / 3) * math.cos((t-main) * 1.4)
        else:
            pressure, rate = pad, 0.
            sigma = min(pad_noise, .003) if t < -75 else pad_noise
            axial, lateral = math.cos(tilt), math.sin(tilt)
            if 0 <= t - len(path) < 16:
                axial += min(30., -path[-1][1] * 1.7) * math.exp(-(t-len(path)) / 3)
        if not (kind == "vent" and start <= t < stop):
            vent += (pressure - vent) * response
        pa = round(vent + (boost_noise if boosting else noise_pa) * NOISE[noise[j]])
        acc[axis] = count(sign * (axial + bias + sigma * NOISE[noise[j+1]]) * 1024)
        acc[axis-1] = count((lateral * math.cos(phase) + sigma * NOISE[noise[j+2]]) * 1024)
        acc[axis-2] = count((lateral * math.sin(phase) + sigma * NOISE[noise[j+3]]) * 1024)
        scatter = flight["pad_gyro_dps"] / 1.54 if -75 <= t < 0 else gyro_noise
        gyro[axis] = count((gyro_bias[axis] + rate + scatter * NOISE[noise[j+4]]) / .07, 28571)
        gyro[axis-1] = count((gyro_bias[axis-1] + rate * .12 * math.cos(phase) + scatter * NOISE[noise[j+5]]) / .07, 28571)
        gyro[axis-2] = count((gyro_bias[axis-2] + rate * .12 * math.sin(phase) + scatter * NOISE[noise[j+6]]) / .07, 28571)
        if start <= t < stop:
            if kind == "gap":
                valid = 0
            elif kind == "freeze":
                pa = previous_pa
            elif kind == "spike":
                pa += (150, 750, 3000)[level]
            elif kind == "clip":
                acc[axis] = 32767 if sign > 0 else -32768
            elif kind == "rotation":
                gyro[axis] = round((450, 1100, 2000)[level] / .07)
            elif kind == "slow":
                acc, gyro = list(pad_imu[:3]), list(pad_imu[3:])
        if t == -1:
            pad_imu = (*acc, *gyro)
        previous_pa = pa
        SAMPLE.pack_into(data, i * SAMPLE.size, *acc, *gyro, pa, 2000, valid)
    return bytes(data)

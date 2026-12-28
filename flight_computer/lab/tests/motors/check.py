# Copyright (C) 2026 Control and Telemetry Systems GmbH
# SPDX-License-Identifier: GPL-3.0-or-later
"""Verify the offline motor data. Only --online contacts ThrustCurve.org."""
import argparse
import hashlib
from itertools import pairwise
import json
import math
from pathlib import Path
import time
from urllib.parse import urlencode
from urllib.request import urlopen


def require(condition, message):
    if not condition:
        raise ValueError(message)


def check(m):
    name = m["name"]
    curve = m["curve"]
    require(0 < m["propellant_kg"] < m["mass_kg"] and m["diameter_mm"] > 0, name)
    require(curve[0] == [0, 0] and curve[-1] == [m["burn_s"], 0], name)
    require(all(math.isfinite(v) and v >= 0 for point in curve for v in point), name)
    require(all(a[0] < b[0] for a, b in pairwise(curve)), name)
    require(max(f for t, f in curve) == m["peak_n"] > 0, name)
    # Several integrals sit on rounding boundaries. Python 3.12 changed float sum().
    impulse = math.fsum((t2 - t1) * (f1 + f2) / 2 for (t1, f1), (t2, f2) in pairwise(curve))
    require(round(impulse, 6) == m["impulse_ns"], name)
    require(abs(impulse / m["cert_impulse_ns"] - 1) < 0.01, name)
    require(m["license"] == "PD", name)


def api(action, params):
    url = "https://www.thrustcurve.org/api/v1/" + action + ".json?" + urlencode(params, doseq=True)
    with urlopen(url, timeout=30) as response:
        return json.load(response)["results"]


def verify_sources(motors):
    records = {r["motorId"]: r for r in api("search", {"maxResults": 2000})}
    time.sleep(1)  # Respect the service's request rate.
    query = {"motorId": [m["motor_id"] for m in motors], "data": "samples"}
    files = {f["source_url"]: f for f in api("download", query)}
    for m in motors:
        r, f = records[m["motor_id"]], files[m["source"]]
        name = m["name"]
        require(f["motorId"] == r["motorId"] and r["commonName"] == m["id"], name)
        require(name == r["manufacturerAbbrev"] + " " + r["designation"], name)
        require(f["source"] == "cert" and f["license"] == "PD" and f["format"] == m["format"], name)
        require(r["diameter"] == m["diameter_mm"] and r["certOrg"] == m["cert_org"], name)
        require(round(r["totalWeightG"] / 1000, 8) == m["mass_kg"], name)
        require(round(r["propWeightG"] / 1000, 8) == m["propellant_kg"], name)
        require(r["totImpulseNs"] == m["cert_impulse_ns"], name)
        samples = [[v["time"], v["thrust"]] for v in f["samples"]]
        if samples[0][0] > 0:
            samples.insert(0, [0, 0])
        require(samples == m["curve"], name)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--online", action="store_true")
    args = parser.parse_args()
    raw = (Path(__file__).resolve().parents[2] / "motors.json").read_bytes()
    digest = hashlib.sha256(raw.replace(b"\r\n", b"\n")).hexdigest()
    catalog = json.loads(raw)
    motors = catalog["motors"]
    require(len({m["id"] for m in motors}) == len(motors) == 10, "Expected ten unique curves")
    for motor in motors:
        check(motor)
    if args.online:
        verify_sources(motors)
    require(digest == "2766a0f4c525037d488da648c11870a7648746cff2cecd7985de59d5df233805",
            "Motor snapshot changed. Review source, version and calibration before updating the pin.")
    print("All ten thrust curves passed", "including source comparison." if args.online else "offline checks.")

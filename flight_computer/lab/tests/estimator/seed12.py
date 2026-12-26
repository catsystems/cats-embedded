# Copyright (C) 2026 Control and Telemetry Systems GmbH
# SPDX-License-Identifier: GPL-3.0-or-later
"""Compare both native builds on a single full-length high-altitude replay."""
import sys

from cases import describe
from simulator import generate
from vega import run_case

data, model = generate(12, {"mode": "realistic", "altitude": "high"})
meta = describe(data, model)
truth = meta["truth"]
assert meta["frames"] == 106922 and truth["apogee_ms"] == 86400

# Both builds use the same 31-sample apogee confirmation. The baseline's
# first 16 negative estimates are interrupted before a new run at 84.920 s.
for binary, timing, peak in [(sys.argv[1], -1180, 24821), (sys.argv[2], 970, 29261)]:
    result = run_case(binary, data, meta)
    assert [phase for _, phase in result["phases"]] == list(range(1, 8))
    assert result["errors_seen"] == 0
    assert result["queued"] == result["events"]
    drogue = next(t for t, phase in result["phases"] if phase == 5)
    delta = drogue - truth["apogee_ms"]
    assert abs(delta - timing) <= 10, (binary, delta)
    assert abs(result["max_height_m"] - peak) < 1, (binary, result["max_height_m"])
    print(f"Seed 12 · {binary} · Drogue {delta:+d} ms relative to modeled apogee")

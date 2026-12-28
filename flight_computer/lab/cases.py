# Copyright (C) 2026 Control and Telemetry Systems GmbH
# SPDX-License-Identifier: GPL-3.0-or-later
"""A case is an immutable raw input plus the results obtained with that input."""
import gzip
import json
from pathlib import Path

from scenarios import LIMIT, SAMPLE, digest

FORMAT = "vega-raw-v1"


def save(path, obj):
    with path.open("x") as stream:
        json.dump(obj, stream, indent=2, allow_nan=False)
        stream.write("\n")


def describe(data, meta):
    return dict(meta, format=FORMAT, sha256=digest(data), frames=len(data) // SAMPLE.size)


def validate(meta, data):
    if (not isinstance(meta, dict) or meta.get("format") != FORMAT
            or not 0 < len(data) <= SAMPLE.size * LIMIT or len(data) % SAMPLE.size
            or type(meta.get("frames")) is not int or meta["frames"] != len(data) // SAMPLE.size
            or meta.get("sha256") != digest(data)):
        raise ValueError("case size, format or SHA-256 mismatch")
    if any(row[-1] > 3 for row in SAMPLE.iter_unpack(data)):
        raise ValueError("unknown sensor validity bits")


def store_input(directory, data, meta, runner):
    validate(meta, data)
    save(directory / "case.json", meta)
    save(directory / "runner.json", runner)
    with (directory / "input.bin").open("xb") as stream:
        stream.write(data)


def archive(directory, index, data, meta, native):
    # Each finished seed survives cancellation independently. No regeneration
    # is required, even if Python or the model subsequently changes.
    seed = meta["seed"]
    with (directory / "inputs" / f"{seed}.bin.gz").open("xb") as stream:
        stream.write(gzip.compress(data, compresslevel=1, mtime=0))
    row = dict(seed=seed, case=meta, native=native)
    index.write(json.dumps(row, separators=(",", ":"), allow_nan=False) + "\n")
    index.flush()


def load_case(directory: Path, seed=None):
    runner = json.loads((directory / "runner.json").read_bytes())
    if not isinstance(runner, dict):
        raise ValueError("expected runner metadata")
    if seed is None:
        if (directory / "cases.jsonl").exists():
            raise ValueError("select a sweep flight with --seed N")
        meta = json.loads((directory / "case.json").read_bytes())
        native = json.loads((directory / "native.json").read_bytes())
        with (directory / "input.bin").open("rb") as stream:
            data = stream.read(SAMPLE.size * LIMIT + 1)
    else:
        with (directory / "cases.jsonl").open() as rows:
            for line in rows:
                row = json.loads(line)
                if not isinstance(row, dict) or type(row.get("seed")) is not int:
                    raise ValueError("invalid sweep index")
                if row["seed"] == seed:
                    break
            else:
                raise ValueError(f"seed {seed} was not found in the sweep")
        meta, native = row["case"], row["native"]
        if not isinstance(meta, dict) or meta.get("seed") != seed:
            raise ValueError("sweep index and case seed disagree")
        with gzip.open(directory / "inputs" / f"{seed}.bin.gz", "rb") as stream:
            data = stream.read(SAMPLE.size * LIMIT + 1)
    validate(meta, data)
    if not isinstance(native, dict) or native.get("input_sha256") != meta["sha256"]:
        raise ValueError("native result belongs to a different flight")
    if not isinstance(native.get("findings"), list) or not all(isinstance(s, str) for s in native["findings"]):
        raise ValueError("invalid native findings")
    # A crashed native run can still supply a test input. If there is a
    # comparison baseline, check it before allowing an active bench run.
    if "phases" in native:
        if native.get("frames") != meta["frames"] or type(native.get("errors_seen")) is not int:
            raise ValueError("invalid native result or frame count")
        for key in ("phases", "queued", "events", "outputs"):
            if not isinstance(native.get(key), list) or any(
                    not isinstance(pair, list) or len(pair) != 2 or not all(type(x) is int for x in pair)
                    for pair in native[key]):
                raise ValueError(f"invalid native {key} timeline")
    return data, meta, native, runner

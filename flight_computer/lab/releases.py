# Copyright (C) 2026 Control and Telemetry Systems GmbH
# SPDX-License-Identifier: GPL-3.0-or-later
"""Offline comparison of complete, unpadded Vega production .bin files."""

import argparse
import hashlib
import json
from pathlib import Path
import re


MANIFEST = Path(__file__).with_name("releases.json")
DOWNLOAD = "https://github.com/catsystems/cats-embedded/releases/download"


def references() -> list[dict]:
    """One reference per distinct published image, newest release first."""
    images = json.loads(MANIFEST.read_bytes())["images"]
    if not images:
        raise ValueError("Empty Vega release manifest")
    seen = set()
    rows = []
    for image in images:
        assets = image["assets"]
        if (not assets or not re.fullmatch(r"[0-9A-Za-z.-]+", image["version"])
                or type(image["prerelease"]) is not bool
                or type(image["size"]) is not int or not 0 < image["size"] <= 512 * 1024
                or not re.fullmatch("[0-9a-f]{64}", image["sha256"])):
            raise ValueError("Invalid Vega release metadata")
        for asset in assets:
            tag = asset["tag"]
            if (tag in seen or not re.fullmatch(r"[0-9A-Za-z.-]+", tag)
                    or not re.fullmatch(r"[0-9A-Za-z._-]+\.bin", asset["name"])):
                raise ValueError("Invalid or duplicate Vega release asset")
            seen.add(tag)
        first = assets[0]
        rows.append(dict(version=image["version"], prerelease=image["prerelease"],
                         size=image["size"], sha256=image["sha256"], tag=first["tag"],
                         tags=[a["tag"] for a in assets],
                         url=f"{DOWNLOAD}/{first['tag']}/{first['name']}"))
    return rows


def compare(binary: bytes) -> list[dict]:
    """Positive delta means the local application grew. Match requires both checks."""
    size = len(binary)
    digest = hashlib.sha256(binary).hexdigest()
    return [dict(row, delta=size - row["size"],
                 matches=size == row["size"] and digest == row["sha256"])
            for row in references()]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("image", type=Path)
    parser.add_argument("--expect", help="Require an exact match to this firmware version or release tag")
    args = parser.parse_args()
    try:
        data = args.image.read_bytes()
        rows = compare(data)
    except (OSError, KeyError, ValueError, TypeError) as error:
        parser.error(str(error))
    if args.expect is not None:
        rows = [r for r in rows if args.expect == r["version"] or args.expect in r["tags"]]
        if not rows:
            parser.error("Unknown Vega version or release tag")
    print(json.dumps(dict(size=len(data), sha256=hashlib.sha256(data).hexdigest(), releases=rows), indent=2))
    if args.expect is not None and not any(r["matches"] for r in rows):
        raise SystemExit(1)

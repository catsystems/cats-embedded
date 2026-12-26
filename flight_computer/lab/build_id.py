# Copyright (C) 2026 Control and Telemetry Systems GmbH
# SPDX-License-Identifier: GPL-3.0-or-later
"""Distinguish Observatory targets even with uncommitted firmware changes."""
import hashlib
from pathlib import Path

Import("env")

project = Path(env["PROJECT_DIR"])
digest = hashlib.sha256(env["PIOENV"].encode())
files = [project / name for name in ("platformio.ini", "pre_config.py", "lab/build_id.py")]
for folder in ("src", "lib", "lab"):
    files.extend(p for p in (project / folder).rglob("*")
                 if p.is_file() and p.suffix.lower() in {".c", ".cpp", ".h", ".hpp", ".s", ".ld", ".a"}
                 and not {"native", "tests"}.intersection(p.relative_to(project).parts))
for path in sorted(files):
    digest.update(path.relative_to(project).as_posix().encode() + b"\0")
    digest.update(hashlib.sha256(path.read_bytes()).digest())
build_id = int(digest.hexdigest()[:8], 16) or 1
env.Append(CPPDEFINES=[("CATS_TRACE_BUILD_ID", f"0x{build_id:08x}u")])

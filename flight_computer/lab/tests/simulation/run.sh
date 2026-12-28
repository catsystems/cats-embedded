#!/usr/bin/env bash
# Copyright (C) 2026 Control and Telemetry Systems GmbH
# SPDX-License-Identifier: GPL-3.0-or-later
set -euo pipefail
cd "$(dirname "$0")/../.."
PYTHONPATH="$PWD" python3 -B tests/simulation/test.py

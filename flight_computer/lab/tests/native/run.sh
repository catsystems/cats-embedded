#!/usr/bin/env bash
# Copyright (C) 2026 Control and Telemetry Systems GmbH
# SPDX-License-Identifier: GPL-3.0-or-later
set -eu
cd "$(dirname "$0")/../.."
PYTHONPATH="$PWD" python3 -B tests/native/test.py
PYTHONPATH="$PWD" python3 -B tests/native/cases_test.py
PYTHONPATH="$PWD" python3 -B tests/native/profiles_test.py

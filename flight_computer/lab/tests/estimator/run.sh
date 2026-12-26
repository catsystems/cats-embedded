#!/usr/bin/env bash
# Copyright (C) 2026 Control and Telemetry Systems GmbH
# SPDX-License-Identifier: GPL-3.0-or-later
set -eu
cd "$(dirname "$0")/../../.."
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT

"${CXX:-c++}" -std=c++20 -Wall -Wextra -Werror -Wno-missing-field-initializers \
  -DCATS_TRACE -DCATS_ESTIMATOR_EXPERIMENT -DFIRMWARE_VERSION='"test"' -Isrc/target/VEGA -Ilab/native/mocks \
  -Ilab -Isrc -Itests/recorder_queue/mocks -Ilib/FreeRTOS/Source/CMSIS_RTOS_V2 \
  lab/tests/estimator/test.cpp src/control/{data_processing,kalman_filter}.cpp -o "$work/test"
"$work/test"

lab/native/build.sh "$work/current"
lab/native/build.sh --experimental-estimator "$work/experiment"
PYTHONPATH="$PWD/lab" python3 -B lab/tests/estimator/seed12.py "$work/current" "$work/experiment"

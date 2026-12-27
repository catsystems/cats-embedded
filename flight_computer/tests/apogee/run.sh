#!/usr/bin/env bash
# Copyright (C) 2026 Control and Telemetry Systems GmbH
# SPDX-License-Identifier: GPL-3.0-or-later
set -eu
cd "$(dirname "$0")"
test_bin="$(mktemp)"
trap 'rm -f -- "$test_bin"' EXIT
"${CXX:-c++}" -std=c++20 -Wall -Wextra -Werror -Imocks -I../recorder_queue/mocks -I../../src \
  -I../../lib/FreeRTOS/Source/CMSIS_RTOS_V2 test.cpp ../../src/control/flight_phases.cpp -o "$test_bin"
"$test_bin"

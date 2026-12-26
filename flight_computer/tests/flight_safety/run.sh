#!/usr/bin/env bash
# Copyright (C) 2026 Control and Telemetry Systems GmbH
# SPDX-License-Identifier: GPL-3.0-or-later
set -eu
cd "$(dirname "$0")"
binary="$(mktemp)"
trap 'rm -f -- "$binary"' EXIT
"${CXX:-c++}" -std=c++20 -Wall -Wextra -Werror -Wno-missing-field-initializers -fsanitize=undefined \
  -fno-sanitize-recover=all -Imocks -I../../src -I../recorder_queue/mocks \
  -I../../lib/FreeRTOS/Source/CMSIS_RTOS_V2 test.cpp ../../src/control/flight_phases.cpp \
  ../../src/tasks/task_peripherals.cpp -o "$binary"
"$binary"
for coast_ms in 1490 1500 1510; do
  "$binary" "$coast_ms"
done
echo "Preflight, apogee, event admission, retry and test-session checks passed."

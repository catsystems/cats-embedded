#!/usr/bin/env bash
# Copyright (C) 2026 Control and Telemetry Systems GmbH
# SPDX-License-Identifier: GPL-3.0-or-later
# Compile the production task and wire types, using in-memory RTOS queues and file writes.
set -eu
cd "$(dirname "$0")"
test_bin="$(mktemp)"
trap 'rm -f -- "$test_bin"' EXIT
# The target uses unsigned long for uint32_t in its log format strings.
"${CXX:-c++}" -std=c++20 -Wall -Wextra -Werror -Wno-format -Wno-missing-field-initializers -Imocks -I../../src \
  -I../../lib/FreeRTOS/Source/CMSIS_RTOS_V2 -I../../lib/LittleFS \
  test.cpp ../../src/flash/recorder.cpp ../../src/tasks/task_recorder.cpp -o "$test_bin"
for scenario in prefill backlog split timeout empty full stop_race counter_open counter_write counter_close counter_rename \
  file_open header page tail nospace sync close stats config after_sync; do
  "$test_bin" "$scenario"
done
echo "Recorder queue regression tests passed."

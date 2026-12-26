#!/usr/bin/env bash
# Copyright (C) 2026 Control and Telemetry Systems GmbH
# SPDX-License-Identifier: GPL-3.0-or-later
# Compile the production config loader and timer setup with simulated LittleFS and CMSIS calls.
set -eu
cd "$(dirname "$0")"
test_bin="$(mktemp)"
trap 'rm -f -- "$test_bin"' EXIT
"${CXX:-c++}" -std=c++20 -fshort-enums -O2 -Wall -Wextra -Werror -fsanitize=undefined -fno-sanitize-recover=all \
  -Imocks -I../../src -I../recorder_queue/mocks -I../../lib/FreeRTOS/Source/CMSIS_RTOS_V2 -I../../lib/LittleFS \
  test.cpp ../../src/config/cats_config.cpp ../../src/init/config.cpp -o "$test_bin"
"$test_bin"
echo "Configuration and timer regression tests passed."

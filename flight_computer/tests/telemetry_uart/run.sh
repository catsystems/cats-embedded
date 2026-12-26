#!/usr/bin/env bash
# Copyright (C) 2026 Control and Telemetry Systems GmbH
# SPDX-License-Identifier: GPL-3.0-or-later
# Host regression test. No board, PlatformIO, or cross compiler needed.
set -eu
cd "$(dirname "$0")"
test_bin="$(mktemp)"
trap 'rm -f -- "$test_bin"' EXIT
"${CXX:-c++}" -std=c++20 -Wall -Wextra -Werror -Imocks -I../../src \
  test.cpp ../../src/tasks/telemetry_uart.cpp ../../src/comm/fifo.cpp -o "$test_bin"
"$test_bin"

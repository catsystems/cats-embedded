#!/usr/bin/env bash
# Copyright (C) 2026 Control and Telemetry Systems GmbH
# SPDX-License-Identifier: GPL-3.0-or-later
set -eu
cd "$(dirname "$0")/../../.."
binary=$(mktemp)
trap 'rm -f -- "$binary"' EXIT
# Same failure controls as the uninstrumented UART regression, now checking the trace.
"${CXX:-c++}" -std=c++20 -Wall -Wextra -Werror -DCATS_TRACE -include lab/tests/uart/clock.hpp \
  -Itests/telemetry_uart/mocks -Ilab -Isrc lab/tests/uart/observe.cpp \
  tests/telemetry_uart/test.cpp src/tasks/telemetry_uart.cpp src/comm/fifo.cpp -o "$binary"
"$binary"

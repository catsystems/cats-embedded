#!/usr/bin/env bash
# Copyright (C) 2026 Control and Telemetry Systems GmbH
# SPDX-License-Identifier: GPL-3.0-or-later
# Run on the host. The parser, CRC, GNSS state and command handling use production code.
set -eu
cd "$(dirname "$0")"
test_bin="$(mktemp)"
trap 'rm -f -- "$test_bin"' EXIT
"${CXX:-c++}" -std=c++20 -Wall -Wextra -Werror -Imocks -I../../src \
  test.cpp ../../src/tasks/telemetry_protocol.cpp ../../src/util/crc.cpp -o "$test_bin"
"$test_bin"

#!/usr/bin/env bash
# Copyright (C) 2026 Control and Telemetry Systems GmbH
# SPDX-License-Identifier: GPL-3.0-or-later
set -eu
cd "$(dirname "$0")"
tmp="$(mktemp -d)"
trap 'rm -rf -- "$tmp"' EXIT
# Use the production class, UART parser and CRCs. Provide task dependencies from the host fixture.
mkdir -p "$tmp"/{tasks,config,drivers,util}
cp ../../src/tasks/task_telemetry.hpp "$tmp/tasks/"
touch "$tmp"/{arm_math.h,config/{cats_config,globals}.hpp,drivers/adc.hpp,util/{battery.hpp,log.h,task_util.hpp}}
touch "$tmp"/tasks/{task,task_buzzer,task_peripherals,task_state_est}.hpp
"${CXX:-c++}" -std=c++20 -Wall -Wextra -Werror -fsanitize=undefined -fno-sanitize-recover=all \
  -I"$tmp" -I../../src test.cpp ../../src/util/crc.cpp -o "$tmp/test"
for mode in flight empty disabled nolink test gnss; do
  "$tmp/test" "$mode"
done
echo "Telemetry frame regression tests passed."

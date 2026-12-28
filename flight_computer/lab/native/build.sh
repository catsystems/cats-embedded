#!/usr/bin/env bash
# Copyright (C) 2026 Control and Telemetry Systems GmbH
# SPDX-License-Identifier: GPL-3.0-or-later
set -eu
flags=()
if [[ ${1-} == --experimental-estimator ]]; then
  flags+=(-DCATS_ESTIMATOR_EXPERIMENT)
  shift
fi
if [[ $# != 1 ]]; then
  echo "Usage: $0 [--experimental-estimator] OUTPUT_EXECUTABLE" >&2
  exit 2
fi
output=$1
[[ $output = /* ]] || output=$PWD/$output
cd "$(dirname "$0")/../.."

# Keep every production translation unit intact. The mock headers intercept only
# hardware and RTOS boundaries. Unused persistence functions are discarded.
"${CXX:-c++}" -std=c++20 -O2 -ffp-contract=off -fshort-enums -ffunction-sections -fdata-sections \
  -Wall -Wextra -Werror -Wno-missing-field-initializers -DFIRMWARE_VERSION='"native"' \
  -DCATS_TRACE -DCATS_NATIVE "${flags[@]}" -Ilab/native/mocks -Ilab -Isrc -Isrc/target/VEGA \
  -Itests/recorder_queue/mocks -Ilib/FreeRTOS/Source/CMSIS_RTOS_V2 -Ilib/LittleFS \
  lab/native/runner.cpp src/tasks/task_{sensor_read,preprocessing,state_est,flight_fsm,peripherals}.cpp \
  src/control/{calibration,data_processing,flight_phases,kalman_filter,orientation_filter}.cpp \
  src/drivers/{pwm,servo}.cpp \
  src/config/{cats_config,globals}.cpp src/init/config.cpp src/util/{actions,enum_str_maps,error_handler,math_util}.cpp \
  -Wl,--gc-sections -o "$output"

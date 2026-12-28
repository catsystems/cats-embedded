#!/usr/bin/env bash
# Copyright (C) 2026 Control and Telemetry Systems GmbH
# SPDX-License-Identifier: GPL-3.0-or-later
set -eu
cd "$(dirname "$0")/../../.."
binary=$(mktemp)
trap 'rm -f -- "$binary"' EXIT

# Keep the mock HAL in a separate translation unit so GNU ld wraps real calls.
"${CXX:-c++}" -std=c++20 -O2 -Wall -Wextra -Werror -Wno-missing-field-initializers \
  -ffunction-sections -fdata-sections -DCATS_REPLAY -DCATS_TRACE -DFIRMWARE_VERSION='"test"' \
  -Ilab/tests/isolation -Ilab/native/mocks -Ilab -Isrc -Isrc/target/VEGA \
  -Itests/recorder_queue/mocks -Ilib/FreeRTOS/Source/CMSIS_RTOS_V2 \
  lab/tests/isolation/{test,hal}.cpp lab/isolation.cpp src/config/globals.cpp \
  src/util/actions.cpp \
  -Wl,--gc-sections,--wrap=HAL_GPIO_WritePin,--wrap=HAL_TIM_PWM_Start -o "$binary"
"$binary"
echo "Vega replay output isolation checks passed."

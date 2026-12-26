#!/usr/bin/env bash
# Copyright (C) 2026 Control and Telemetry Systems GmbH
# SPDX-License-Identifier: GPL-3.0-or-later
# Use the vendored LittleFS and an in-memory flash device. No physical storage is mounted.
set -eu
cd "$(dirname "$0")"
work="$(mktemp -d)"
trap 'rm -f -- "$work/lfs.o" "$work/lfs_util.o" "$work/check" && rmdir "$work"' EXIT
for src in lfs lfs_util; do
  "${CC:-cc}" -std=c17 -O2 -DpvPortMalloc=malloc -DvPortFree=free -DLFS_NO_ERROR -DLFS_NO_WARN -DLFS_NO_DEBUG \
    -I../../lib/LittleFS -c "../../lib/LittleFS/$src.c" -o "$work/$src.o"
done
"${CXX:-c++}" -std=c++20 -fshort-enums -O2 -Wall -Wextra -Werror -fsanitize=undefined -fno-sanitize-recover=all \
  -Imocks -I../../src -I../recorder_queue/mocks -I../../lib/FreeRTOS/Source/CMSIS_RTOS_V2 -I../../lib/LittleFS \
  powerloss.cpp ../../src/config/cats_config.cpp "$work/lfs.o" "$work/lfs_util.o" -o "$work/check"
"$work/check"

#!/usr/bin/env bash
# Copyright (C) 2026 Control and Telemetry Systems GmbH
# SPDX-License-Identifier: GPL-3.0-or-later
set -euo pipefail
cd "$(dirname "$0")/../../.."
dir=$(mktemp -d)
trap 'rm -rf -- "$dir"' EXIT
flags=(-DLFS_NO_DEBUG -DLFS_NO_WARN -DLFS_NO_ERROR -Wall -Wextra -Werror -Wno-missing-field-initializers -fsanitize=undefined -fno-sanitize-recover=all
  -DCATS_REPLAY -DCATS_TRACE -DCATS_TRACE_BUILD_ID=101 -DFIRMWARE_VERSION='"test"' -Ilab -Isrc -Ilib/LittleFS)
for unit in lfs_util lfs; do
  "${CC:-cc}" -std=c17 "${flags[@]}" -DpvPortMalloc=malloc -DvPortFree=free -c "lib/LittleFS/$unit.c" -o "$dir/$unit.o"
done
host=(-std=c++20 -Ilab/native/mocks "${flags[@]}" -Isrc/target/VEGA
  -Itests/recorder_queue/mocks -Ilib/FreeRTOS/Source/CMSIS_RTOS_V2 -ffunction-sections -fdata-sections -Wno-format)
"${CXX:-c++}" "${host[@]}" \
  lab/tests/replay/test.cpp src/tasks/task_recorder.cpp "$dir/lfs_util.o" -Wl,--gc-sections -o "$dir/input"
"$dir/input"
echo "Replay prefill, CRC, wrap, invalid input, underrun and end-of-stream checks passed."
"${CXX:-c++}" "${host[@]}" -include cmsis_os.h lab/tests/replay/storage.cpp lab/storage.cpp src/config/cats_config.cpp "$dir"/*.o \
  -Wl,--gc-sections,--wrap=lfs_file_open -o "$dir/storage"
"$dir/storage"
echo "LittleFS read-only startup, scratch recording, collision and cleanup checks passed."

#!/usr/bin/env bash
# Copyright (C) 2026 Control and Telemetry Systems GmbH
# SPDX-License-Identifier: GPL-3.0-or-later
# Production W25Q driver, LittleFS, boot logic, and a memory-only SPI device.
set -eu
cd "$(dirname "$0")"
work="$(mktemp -d)"
trap 'rm -f -- "$work"/*.o "$work/test"; rmdir "$work"' EXIT
flags=(-Imocks -I../../src -I../../lib/LittleFS -DLFS_THREADSAFE -DLFS_NO_DEBUG -DLFS_NO_WARN -DLFS_NO_ERROR
  -DpvPortMalloc=malloc -DvPortFree=free)
for unit in ../../lib/LittleFS/lfs.c ../../lib/LittleFS/lfs_util.c ../../src/usb/msc/emfat.c ../../src/usb/msc_disk.c; do
  "${CC:-cc}" -std=c11 "${flags[@]}" -c "$unit" -o "$work/$(basename "$unit").o"
done
"${CXX:-c++}" -std=c++20 -Wall -Wextra -Werror -Wno-missing-field-initializers "${flags[@]}" \
    test.cpp ../../src/drivers/w25q.cpp ../../src/flash/lfs_custom.cpp ../../src/init/system.cpp \
    ../../src/flash/storage_access.cpp "$work"/*.o -o "$work/test"
"$work/test"

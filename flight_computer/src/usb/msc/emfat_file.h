/// Copyright (C) 2020, 2026 Control and Telemetry Systems GmbH
///
/// SPDX-License-Identifier: GPL-3.0-or-later
///
/// Additional notice:
/// This file was adapted from Betaflight (https://github.com/betaflight/betaflight),
/// released under GNU General Public License v3.0.

#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

bool emfat_init_files(void);
uint32_t emfat_capacity_sectors(void);
bool emfat_read_sector(uint32_t lba, uint8_t *data);
void emfat_invalidate_files(void);

#ifdef __cplusplus
}
#endif

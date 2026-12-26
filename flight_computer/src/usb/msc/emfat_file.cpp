/// Copyright (C) 2020, 2026 Control and Telemetry Systems GmbH
///
/// SPDX-License-Identifier: GPL-3.0-or-later
///
/// Additional notice:
/// This file was adapted from Betaflight (https://github.com/betaflight/betaflight),
/// released under GNU General Public License v3.0.

#include "emfat_file.h"

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "emfat.h"
#include "lfs.h"

#include "flash/lfs_custom.hpp"

#define CMA_TIME EMFAT_ENCODE_CMA_TIME(1U, 1U, 2023U, 13U, 0U, 0U)
#define CMA \
  { CMA_TIME, CMA_TIME, CMA_TIME }

static bool lfs_read_file(uint8_t *dest, int size, uint32_t offset, emfat_entry_t *entry) {
  if (offset >= entry->curr_size) {
    return true;  // Unused sectors are already zero-filled by the MSC callback.
  }
  char filename[32]{};
  const bool flight = entry->name[0] == 'f';
  snprintf(filename, sizeof(filename), flight ? "/flights/flight_%05lu" : "/stats/stats_%05lu.txt",
           static_cast<unsigned long>(entry->lfs_flight_idx));
  lfs_file_t file{};
  if (lfs_file_open(&lfs, &file, filename, LFS_O_RDONLY) != 0) {
    return false;
  }
  const auto length = static_cast<lfs_ssize_t>(std::min<uint32_t>(size, entry->curr_size - offset));
  const bool ok =
      lfs_file_size(&lfs, &file) == static_cast<lfs_soff_t>(entry->curr_size) &&
      lfs_file_seek(&lfs, &file, static_cast<lfs_soff_t>(offset), LFS_SEEK_SET) == static_cast<lfs_soff_t>(offset) &&
      lfs_file_read(&lfs, &file, dest, length) == length;
  return lfs_file_close(&lfs, &file) == 0 && ok;
}

static const char readme_file[] =
    "Welcome to CATS!\r\n\r\n"
    "To get started please visit our website: https://catsystems.io.\r\n\r\n"
    "To erase log files and to plot your flights, please use the CATS Configurator.\r\n\r\n"
    "You can find the latest version on our Github: https://github.com/catsystems/cats-configurator/releases\r\n\r\n"
    "The number of logs exposed via Mass Storage Controller is limited to 50 flight log files and 50 stats files.\r\n";
#define README_SIZE_BYTES (sizeof(readme_file) - 1)

static bool readme_read_proc(uint8_t *dest, int size, uint32_t offset, emfat_entry_t *entry) {
  if (offset < entry->curr_size) {
    const auto length = std::min<uint32_t>(size, entry->curr_size - offset);
    memcpy(dest, readme_file + offset, length);
  }
  return true;
}

constexpr uint8_t PREDEFINED_ENTRY_COUNT = 2;
constexpr uint8_t README_FILE_IDX = 1;

// We are limited to 50 flight logs & 50 stats files due to RAM memory limits
constexpr uint32_t kMaxNumVisibleLogs = 100;
static_assert(kMaxNumVisibleLogs > 0 && kMaxNumVisibleLogs % 2 == 0,
              "Maximum number of visible logs has to be divisible by 2!");

#define EMFAT_MAX_ENTRY (PREDEFINED_ENTRY_COUNT + kMaxNumVisibleLogs)

// NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables)
static char logNames[EMFAT_MAX_ENTRY][8 + 1 + 3 + 1] = {"", "readme.txt"};

static const emfat_entry_t entriesPredefined[] = {{
                                                      logNames[0],  // name
                                                      true,         // dir
                                                      ATTR_DIR,     // attr
                                                      0,            // level
                                                      0,            // offset
                                                      0,            // number
                                                      0,            // curr_size
                                                      0,            // max_size
                                                      0,            // user_data
                                                      CMA,          // cma_time[3]
                                                      nullptr,      // readcb
                                                      nullptr       // writecb
                                                  },
                                                  {
                                                      logNames[1],        // name
                                                      false,              // dir
                                                      ATTR_READ,          // attr
                                                      1,                  // level
                                                      0,                  // offset
                                                      0,                  // number
                                                      README_SIZE_BYTES,  // curr_size
                                                      README_SIZE_BYTES,  // max_size
                                                      0,                  // user_data
                                                      CMA,                // cma_time[3]
                                                      readme_read_proc,   // readcb
                                                      nullptr             // writecb
                                                  }};

// NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables)
// emfat_init scans through the last entry until a null name.
static emfat_entry_t entries[EMFAT_MAX_ENTRY + 1]{};
static emfat_t emfat{};
static uint32_t indexed_counter = 0;
// NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)

constexpr uint32_t cmaTime = CMA_TIME;

static void emfat_set_entry_cma(emfat_entry_t *entry) {
  // Set file creation/modification/access times to be the same, either the default date or that from the RTC
  // In practise this will be when the filesystem is mounted as the date is passed from the host over USB
  entry->cma_time[0] = cmaTime;
  entry->cma_time[1] = cmaTime;
  entry->cma_time[2] = cmaTime;
}

enum log_type_e { FLIGHT_LOG, STATS_LOG };

static bool emfat_add_log(uint32_t index, const lfs_info &info, log_type_e type) {
  if (index >= EMFAT_MAX_ENTRY || info.type != LFS_TYPE_REG) {
    return false;
  }
  const bool flight = type == FLIGHT_LOG;
  const char *prefix = flight ? "flight_" : "stats_";
  const auto n = strlen(prefix);
  if (strncmp(info.name, prefix, n) != 0) {
    return false;
  }
  // Accept canonical filenames that fit the FAT 8.3 name, without narrowing the flight number.
  uint32_t number = 0;
  const char *digits = info.name + n;
  size_t count = 0;
  while (count < 6 && digits[count] >= '0' && digits[count] <= '9') {
    number = number * 10 + static_cast<uint32_t>(digits[count++] - '0');
  }
  if (count < 5 || (count == 6 && digits[0] == '0') || strcmp(digits + count, flight ? "" : ".txt") != 0) {
    return false;
  }
  auto &entry = entries[index];
  snprintf(logNames[index], sizeof(logNames[index]), flight ? "fl%03lu.cfl" : "st%03lu.txt",
           static_cast<unsigned long>(number));
  entry.name = logNames[index];
  entry.level = 1;
  entry.number = static_cast<int32_t>(index);
  entry.lfs_flight_idx = number;
  entry.curr_size = info.size;
  entry.max_size = info.size;
  entry.readcb = lfs_read_file;
  emfat_set_entry_cma(&entry);
  return true;
}

static bool add_logs_from_path(uint32_t &index, const char *path, log_type_e type) {
  lfs_dir_t dir{};
  if (lfs_dir_open(&lfs, &dir, path) != 0) {
    return false;
  }
  lfs_info info{};
  const auto limit = index + kMaxNumVisibleLogs / 2;
  int result = 0;
  while (index < limit && (result = lfs_dir_read(&lfs, &dir, &info)) > 0) {
    if (emfat_add_log(index, info, type)) {
      ++index;
    }
  }
  return lfs_dir_close(&lfs, &dir) == 0 && result >= 0;
}

// Caller holds exclusive storage access for invalidation or a USB lease while rebuilding.
extern "C" void emfat_invalidate_files() { emfat = {}; }

static bool build_catalog() {
  if (emfat.disk_sectors != 0 && indexed_counter == flight_counter) {
    return true;
  }
  emfat_invalidate_files();
  memset(entries, 0, sizeof(entries));
  for (size_t i = 0; i < PREDEFINED_ENTRY_COUNT; i++) {
    entries[i] = entriesPredefined[i];
    emfat_set_entry_cma(&entries[i]);
  }
  uint32_t index = PREDEFINED_ENTRY_COUNT;
  if (!add_logs_from_path(index, "/flights/", FLIGHT_LOG) || !add_logs_from_path(index, "/stats/", STATS_LOG)) {
    return false;
  }
  const auto used = lfs_fs_size(&lfs);
  const auto *cfg = get_lfs_cfg();
  if (used < 0 || static_cast<lfs_size_t>(used) > cfg->block_count) {
    return false;
  }
  const auto free_bytes = (cfg->block_count - used) * cfg->block_size;
  entries[README_FILE_IDX].max_size = std::max<uint32_t>(README_SIZE_BYTES, free_bytes);
  indexed_counter = flight_counter;
  return emfat_init(&emfat, "CATS", entries);
}

extern "C" uint32_t emfat_capacity_sectors() {
  if (!storage_usb_begin()) {
    return 0;
  }
  const auto sectors = build_catalog() ? emfat.disk_sectors : 0;
  storage_usb_end();
  return sectors;
}

extern "C" bool emfat_init_files() { return emfat_capacity_sectors() != 0; }

extern "C" bool emfat_read_sector(uint32_t lba, uint8_t *data) {
  if (!storage_usb_begin()) {
    return false;
  }
  const bool ok = indexed_counter == flight_counter && emfat_read(&emfat, data, lba, 1);
  storage_usb_end();
  return ok;
}

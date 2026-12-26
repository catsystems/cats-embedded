/// Copyright (C) 2020, 2026 Control and Telemetry Systems GmbH
///
/// SPDX-License-Identifier: GPL-3.0-or-later

#include "init/system.hpp"
#include <atomic>

#include "drivers/w25q.hpp"
#include "flash/lfs_custom.hpp"
#include "util/log.h"

namespace {
// NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables)
std::atomic_bool mounted{false};

bool load_counter() {
  const int result = lfs_file_open(&lfs, &fc_file, "flight_counter", LFS_O_RDONLY);
  if (result == LFS_ERR_NOENT) {
    // First recording on provisioned media creates the counter. Flight files use exclusive creation.
    flight_counter = 0;
    return true;
  }
  if (result != 0) {
    return false;
  }
  uint32_t value{};
  const bool valid = lfs_file_size(&lfs, &fc_file) == sizeof(value) &&
                     lfs_file_read(&lfs, &fc_file, &value, sizeof(value)) == sizeof(value);
  if (lfs_file_close(&lfs, &fc_file) != 0 || !valid) {
    return false;
  }
  flight_counter = value;
  return true;
}

bool ensure_directory(const char *path) {
  lfs_info info{};
  const int result = lfs_stat(&lfs, path, &info);
  if (result == LFS_ERR_NOENT) {
    return lfs_mkdir(&lfs, path) == 0;
  }
  return result == 0 && info.type == LFS_TYPE_DIR;
}
}  // namespace

extern "C" bool storage_ready() { return mounted; }

bool unmount_storage() {
  if (!mounted.exchange(false)) {
    return true;
  }
  // A recorder request that raced the maintenance check owns the mount.
  if (recorder_busy()) {
    mounted = true;
    return false;
  }
  return lfs_unmount(&lfs) == 0;
}

bool init_storage() {
  if (mounted) {
    return true;
  }
  if (w25q_init() != W25Q_OK) {
    log_error("Flash initialization failed");
    return false;
  }
  // A failed read cannot distinguish an empty flash from an existing filesystem.
  // Formatting requires an explicit maintenance action.
  const int err = lfs_mount(&lfs, get_lfs_cfg());
  if (err != 0) {
    log_error("LittleFS mount failed: %d", err);
    return false;
  }
  if (!load_counter() || !ensure_directory("flights") || !ensure_directory("stats") || !ensure_directory("configs")) {
    log_error("Invalid or inaccessible flight storage");
    lfs_unmount(&lfs);
    return false;
  }
  cwd[0] = '/';
  cwd[1] = '\0';
  mounted = true;
  return true;
}

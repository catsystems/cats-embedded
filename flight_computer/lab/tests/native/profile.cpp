// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later
#include <cassert>
#include <cstdlib>
#include <cstring>

#include "config/cats_config.hpp"
#include "flash/lfs_custom.hpp"
#include "util/error_handler.hpp"

// The bench must validate the existing file, but only alter the RAM copy.
static cats_config_t saved;
lfs_t lfs{};
int lfs_file_open(lfs_t*, lfs_file_t*, const char* path, int mode) {
  assert(mode == LFS_O_RDONLY && !std::strcmp(path, "config"));
  return 0;
}
lfs_soff_t lfs_file_size(lfs_t*, lfs_file_t*) { return sizeof(saved); }
lfs_ssize_t lfs_file_read(lfs_t*, lfs_file_t*, void* data, lfs_size_t size) {
  assert(size == sizeof(saved));
  std::memcpy(data, &saved, size);
  return size;
}
lfs_ssize_t lfs_file_write(lfs_t*, lfs_file_t*, const void*, lfs_size_t) { std::abort(); }
int lfs_file_close(lfs_t*, lfs_file_t*) { return 0; }
static cats_error_e error = CATS_ERR_OK;
void add_error(cats_error_e flag) { error = flag; }

int main() {
  cc_defaults(true, true);
  saved = global_cats_config;
  saved.enable_testing_mode = true;
  saved.telemetry_settings.enable_telemetry = true;
  assert(cc_load() && error == CATS_ERR_OK);
  const auto& cfg = global_cats_config;
  assert(!cfg.enable_testing_mode && !cfg.telemetry_settings.enable_telemetry);
  assert(cfg.control_settings.liftoff_acc_threshold == 36 && cfg.control_settings.main_altitude == 150);
  assert(cfg.rec_mask == 0x2468ace0 && cfg.rec_speed_idx == 1);
  assert(cfg.initial_servo_position[0] == 250 && cfg.initial_servo_position[1] == 750);
  assert(cfg.timers[0].duration == 123 && cfg.timers[0].trigger_event == EV_CUSTOM_1);
  assert(cfg.action_array[EV_APOGEE][3] == 500);
  assert(saved.enable_testing_mode && saved.control_settings.main_altitude == 200);
  saved.rec_speed_idx = NUM_REC_SPEEDS;
  assert(!cc_load() && error == CATS_ERR_NON_USER_CFG);
}

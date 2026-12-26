/// Copyright (C) 2020, 2026 Control and Telemetry Systems GmbH
///
/// SPDX-License-Identifier: GPL-3.0-or-later

#include "config/cats_config.hpp"
#ifdef CATS_REPLAY
#include "profile.hpp"
#endif

#include "flash/lfs_custom.hpp"
#include "lfs.h"
#include "util/actions.hpp"
#include "util/enum_str_maps.hpp"
#include "util/error_handler.hpp"

#include <cstring>

const cats_config_t DEFAULT_CONFIG = {
    .config_version = CONFIG_VERSION,
    .rec_mask = UINT32_MAX,
    .timers = {},
    .action_array =
        {// EV_CALIBRATE
         {},
         // EV_READY
         {ACT_SET_RECORDER_STATE, REC_FILL_QUEUE},
         // EV_LIFTOFF
         {ACT_SET_RECORDER_STATE, REC_WRITE_TO_FLASH},
         // EV_MAX_V
         {},
         // EV_APOGEE
         {ACT_HIGH_CURRENT_ONE, 1, ACT_OS_DELAY, 2000, ACT_HIGH_CURRENT_ONE, 0},
         // EV_MAIN_DEPLOYMENT
         {ACT_HIGH_CURRENT_TWO, 1, ACT_OS_DELAY, 2000, ACT_HIGH_CURRENT_TWO, 0},
         // EV_TOUCHDOWN
         {ACT_SET_RECORDER_STATE, REC_OFF}},
    .initial_servo_position = {0, 0},
    .telemetry_settings =
        {
            .link_phrase = {},
            .test_phrase = {},
            .power_level = 20,
            .enable_telemetry = false,
            .adaptive_power = OFF,
        },
    .control_settings =
        {
            .liftoff_acc_threshold = 35,
            .main_altitude = 200,
        },
    .buzzer_volume = 100U,
    .battery_type = LI_ION,
    .rec_speed_idx = 0,
    .enable_testing_mode = false,
    /* Assume that when the user starts the board for the first time the default config will be considered theirs. */
    .is_set_by_user = true};

// NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables)
cats_config_t global_cats_config = {};

lfs_file_t config_file;
// NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)

/** cats config initialization **/

void cc_init() {
  /* Fill lookup_table_speeds with the string representation of the available speeds. The speeds are placed in the array
   * in descending order and are dependent on CONTROL_SAMPLING_FREQ. */
  init_recorder_speed_map();
}

void cc_defaults(bool use_default_outputs, bool set_by_user) {
  memcpy(&global_cats_config, &DEFAULT_CONFIG, sizeof(global_cats_config));
  /* Remove APOGEE & MAIN_DEPLOYMENT actions */
  if (!use_default_outputs) {
    memset(global_cats_config.action_array[EV_APOGEE], 0, sizeof(global_cats_config.action_array[EV_APOGEE]));
    memset(global_cats_config.action_array[EV_MAIN_DEPLOYMENT], 0,
           sizeof(global_cats_config.action_array[EV_MAIN_DEPLOYMENT]));
  }

  global_cats_config.is_set_by_user = set_by_user;
}

/** persistence functions **/

bool cc_load() {
#ifdef CATS_REPLAY
  // A bench boot must never provision storage or repair the saved settings.
  if (lfs_file_open(&lfs, &config_file, "config", LFS_O_RDONLY) != 0) return false;
  const bool read =
      lfs_file_size(&lfs, &config_file) == sizeof(global_cats_config) &&
      lfs_file_read(&lfs, &config_file, &global_cats_config, sizeof(global_cats_config)) == sizeof(global_cats_config);
  if (lfs_file_close(&lfs, &config_file) != 0 || !read || global_cats_config.config_version != CONFIG_VERSION ||
      global_cats_config.rec_speed_idx >= NUM_REC_SPEEDS) {
    add_error(CATS_ERR_NON_USER_CFG);
    return false;
  }
  cc_defaults(true, true);
  bench_profile::apply(global_cats_config);
  return global_cats_config.rec_speed_idx < NUM_REC_SPEEDS;
#else
  bool ret = true;
  ret &= lfs_file_open(&lfs, &config_file, "config", LFS_O_RDONLY | LFS_O_CREAT) >= 0;
  ret &=
      lfs_file_read(&lfs, &config_file, &global_cats_config, sizeof(global_cats_config)) == sizeof(global_cats_config);
  ret &= lfs_file_close(&lfs, &config_file) >= 0;

  /* Check if the read config makes sense */
  if (global_cats_config.config_version != CONFIG_VERSION) {
    log_error("Configuration changed or error in config!");
    cc_defaults(true, false);
    ret &= cc_save();
  }

  if (!global_cats_config.is_set_by_user) {
    /* Emit an error if the config is not set by user every time the system boots up. */
    add_error(CATS_ERR_NON_USER_CFG);
    log_warn("Configuration not set by user!");
  }

  return ret;
#endif
}

bool cc_format_save() {
  /* TODO: format lfs and try saving. */
  return cc_save();
}

bool cc_save() {
#ifdef CATS_REPLAY
  return false;
#else
  lfs_file_open(&lfs, &config_file, "config", LFS_O_WRONLY | LFS_O_CREAT);
  lfs_file_rewind(&lfs, &config_file);
  /* Config saving is successful if the entire global_cats_config struct is written. */
  const bool ret =
      lfs_file_write(&lfs, &config_file, &global_cats_config, sizeof(global_cats_config)) == sizeof(global_cats_config);
  lfs_file_close(&lfs, &config_file);
  if (!ret) {
    log_error("Error while saving configuration file!");
  }
  return ret;
#endif
}

/**
 * Returns the number of actions configured for an event
 * @param event -
 * @return number of actions mapped to event
 */
uint16_t cc_get_num_actions(cats_event_e event) {
  uint16_t i{0};
  uint16_t nr_actions{0};
  if (event > (NUM_EVENTS - 1)) {
    return 0;
  }
  // Count the number of entries
#if defined(CATS_REPLAY) || defined(CATS_NATIVE)
  // A full eight-action profile has no terminator.
  while (i < std::size(global_cats_config.action_array[event]) && global_cats_config.action_array[event][i] != 0) {
#else
  while ((global_cats_config.action_array[event][i] != 0) && (i < 16)) {
#endif
    i += 2;
  }
  nr_actions = i / 2;
  return nr_actions;
}

/**
 * Returns the action parameters
 * @param event
 * @param id
 * @param action
 * @return
 */
bool cc_get_action(cats_event_e event, uint16_t act_idx, config_action_t* action) {
  if ((action == nullptr) || (cc_get_num_actions(event) < (act_idx + 1))) {
    return false;
  }

  // NOLINTNEXTLINE(bugprone-implicit-widening-of-multiplication-result)
  const int16_t idx = global_cats_config.action_array[event][act_idx * 2];
  const int16_t arg = global_cats_config.action_array[event][act_idx * 2 + 1];

  if (idx > 0 && idx <= NUM_ACTION_FUNCTIONS) {
    action->action_idx = idx;
    action->arg = arg;
    return true;
  }
  return false;
}

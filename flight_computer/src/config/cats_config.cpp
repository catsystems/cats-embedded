/// Copyright (C) 2020, 2026 Control and Telemetry Systems GmbH
///
/// SPDX-License-Identifier: GPL-3.0-or-later

#include "config/cats_config.hpp"

#include "flash/lfs_custom.hpp"
#include "lfs.h"
#include "util/actions.hpp"
#include "util/enum_str_maps.hpp"
#include "util/error_handler.hpp"
#include "util/log.h"

#include <cstring>
#include <type_traits>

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

namespace {

// Check the object representation before any typed access to values read from storage.
// A noncanonical bool or an out-of-range enum must never be evaluated as such.
bool valid_flag(const bool& flag) {
  static_assert(sizeof(bool) == sizeof(uint8_t));
  uint8_t value{};
  memcpy(&value, &flag, sizeof(value));
  return value <= 1;
}

bool valid_phrase(const char (&phrase)[kMaxConnPhraseChars + 1]) {
  const auto* end = static_cast<const char*>(memchr(phrase, '\0', sizeof(phrase)));
  return end != nullptr && (end == phrase || (end - phrase) >= kMinConnPhraseChars);
}

bool valid_action(int16_t id, int16_t arg) {
  if (id <= ACT_NO_OP || id >= NUM_ACTION_FUNCTIONS) {
    return false;
  }
  switch (id) {
    case ACT_OS_DELAY:
      return arg >= 0;
    case ACT_HIGH_CURRENT_ONE:
    case ACT_HIGH_CURRENT_TWO:
    case ACT_LOW_LEVEL_ONE:
      return arg == 0 || arg == 1;
    case ACT_SERVO_ONE:
    case ACT_SERVO_TWO:
      return arg >= 0 && arg <= 1000;
    case ACT_SET_RECORDER_STATE:
      return arg >= REC_OFF && arg <= REC_WRITE_TO_FLASH;
    default:
      return false;
  }
}

}  // namespace

bool cc_validate(const cats_config_t& config) {
  const auto& radio = config.telemetry_settings;
  std::underlying_type_t<adaptive_power_e> adaptive{};
  memcpy(&adaptive, &radio.adaptive_power, sizeof(adaptive));

  // Match the settings supported by the CLI. A test-mode config can have an empty radio phrase.
  const auto& control = config.control_settings;
  if (config.config_version != CONFIG_VERSION || control.liftoff_acc_threshold < 30 ||
      control.liftoff_acc_threshold > 80 || control.main_altitude < 10 || config.buzzer_volume > 100 ||
      config.rec_speed_idx >= NUM_REC_SPEEDS || config.battery_type > ALKALINE || radio.power_level < 16 ||
      radio.power_level > 30 || (adaptive != OFF && adaptive != ON) || !valid_flag(radio.enable_telemetry) ||
      !valid_flag(config.enable_testing_mode) || !valid_flag(config.is_set_by_user) ||
      !valid_phrase(radio.link_phrase) || !valid_phrase(radio.test_phrase)) {
    return false;
  }
  for (const int16_t position : config.initial_servo_position) {
    if (position < 0 || position > 1000) {
      return false;
    }
  }
  for (const auto& timer : config.timers) {
    if (timer.start_event >= NUM_EVENTS || timer.trigger_event >= NUM_EVENTS || timer.duration > 1200000U) {
      return false;
    }
  }
  for (const auto& row : config.action_array) {
    for (uint16_t i = 0; i < ACTIONS_PER_EVENT; ++i) {
      // Zero terminates a variable-length sequence, including rows edited by older CLI versions.
      if (row[2 * i] == ACT_NO_OP) {
        break;
      }
      if (!valid_action(row[2 * i], row[2 * i + 1])) {
        return false;
      }
    }
  }
  return true;
}

bool cc_load() {
  lfs_file_t file{};
  if (lfs_file_open(&lfs, &file, "config", LFS_O_RDONLY) != 0) {
    return false;
  }

  cats_config_t loaded{};
  const bool complete = lfs_file_size(&lfs, &file) == sizeof(loaded) &&
                        lfs_file_read(&lfs, &file, &loaded, sizeof(loaded)) == sizeof(loaded);
  const bool closed = lfs_file_close(&lfs, &file) == 0;
  if (!complete || !closed || !cc_validate(loaded)) {
    return false;
  }

  global_cats_config = loaded;
  if (!global_cats_config.is_set_by_user) {
    add_error(CATS_ERR_NON_USER_CFG);
    log_warn("Configuration not set by user!");
  }
  return true;
}

bool cc_format_save() {
  // The legacy CLI retry is subject to the same checks and must never format storage.
  return cc_save();
}

bool cc_save() {
  if (!cc_validate(global_cats_config)) {
    return false;
  }

  // Commit only a complete replacement. An interrupted save leaves the previous config in place.
  constexpr char pending[] = "config.pending";
  lfs_file_t file{};
  if (lfs_file_open(&lfs, &file, pending, LFS_O_WRONLY | LFS_O_CREAT | LFS_O_TRUNC) != 0) {
    return false;
  }
  const bool written =
      lfs_file_write(&lfs, &file, &global_cats_config, sizeof(global_cats_config)) == sizeof(global_cats_config);
  const bool synced = written && lfs_file_sync(&lfs, &file) == 0;
  const bool closed = lfs_file_close(&lfs, &file) == 0;
  return synced && closed && lfs_rename(&lfs, pending, "config") == 0;
}

uint16_t cc_get_num_actions(cats_event_e event) {
  if (event >= NUM_EVENTS) {
    return 0;
  }
  uint16_t count = 0;
  const auto& row = global_cats_config.action_array[event];
  while (count < ACTIONS_PER_EVENT && row[2 * count] != ACT_NO_OP) {
    ++count;
  }
  return count;
}

bool cc_get_action(cats_event_e event, uint16_t act_idx, config_action_t* action) {
  if (action == nullptr || act_idx >= cc_get_num_actions(event)) {
    return false;
  }
  const auto& row = global_cats_config.action_array[event];
  const int16_t id = row[2 * act_idx];
  const int16_t arg = row[2 * act_idx + 1];
  if (!valid_action(id, arg)) {
    return false;
  }
  *action = {.action_idx = id, .arg = arg};
  return true;
}

/// Copyright (C) 2020, 2026 Control and Telemetry Systems GmbH
///
/// SPDX-License-Identifier: GPL-3.0-or-later

#include "config.hpp"

#include "config/cats_config.hpp"
#include "config/globals.hpp"
#include "tasks/task_peripherals.hpp"
#include "util/enum_str_maps.hpp"
#include "util/error_handler.hpp"
#include "util/log.h"

namespace {

bool create_event_map() {
  // Bounded by the on-disk format. Even empty events have a valid list.
  static event_action_map_elem_t events[NUM_EVENTS]{};
  static peripheral_act_t actions[NUM_EVENTS][ACTIONS_PER_EVENT]{};
  for (uint32_t i = 0; i < NUM_EVENTS; ++i) {
    const auto event = static_cast<cats_event_e>(i);
    const uint16_t count = cc_get_num_actions(event);
    for (uint16_t j = 0; j < count; ++j) {
      config_action_t action{};
      if (!cc_get_action(event, j, &action)) {
        return false;
      }
      actions[i][j] = {.action = static_cast<action_function_e>(action.action_idx), .action_arg = action.arg};
    }
    events[i] = {.num_actions = static_cast<uint8_t>(count), .action_list = actions[i]};
  }
  event_action_map = events;
  return true;
}

void timer_callback(void* argument) {
  auto* timer = static_cast<cats_timer_t*>(argument);
  const uint32_t session = timer->test_session;
  timer->test_session = 0;
  if (trigger_timer_event(timer->execute_event, session) != osOK) {
    add_error(CATS_ERR_EVENT);
  }
}

bool init_timers() {
  for (uint32_t i = 0; i < NUM_TIMERS; ++i) {
    const auto& config = global_cats_config.timers[i];
    if (config.duration == 0) {
      continue;
    }
    auto& timer = ev_timers[i];
    timer.timer_init_event = static_cast<cats_event_e>(config.start_event);
    timer.execute_event = static_cast<cats_event_e>(config.trigger_event);
    timer.timer_duration_ticks = config.duration;
    timer.timer_id = osTimerNew(timer_callback, osTimerOnce, &timer, nullptr);
    if (timer.timer_id == nullptr) {
      // No timer has been started yet. Release any created before allocation failed.
      for (auto& previous : ev_timers) {
        if (previous.timer_id != nullptr) {
          osTimerDelete(previous.timer_id);
          previous.timer_id = nullptr;
        }
      }
      add_error(CATS_ERR_EVENT);
      return false;
    }
  }
  return true;
}

}  // namespace

bool load_and_set_config() {
  HAL_Delay(100);
  cc_init();
  bool initialized = true;
  for (const auto* speed : recorder_speed_map) {
    if (speed == nullptr) {
      initialized = false;
    }
  }
  if (initialized && cc_load() && create_event_map() && init_timers()) {
    log_info("Config initialization complete.");
    return true;
  }

  // Leave storage unchanged. The CLI can repair settings without activating any actions.
  event_action_map = nullptr;
  cc_defaults(false, false);
  add_error(CATS_ERR_NON_USER_CFG);
  log_error("Cannot initialize configuration. Flight disabled.");
  return false;
}

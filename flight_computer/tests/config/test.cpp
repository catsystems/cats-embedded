/// Copyright (C) 2026 Control and Telemetry Systems GmbH
///
/// SPDX-License-Identifier: GPL-3.0-or-later

#include <array>
#include <cassert>
#include <cstring>

#include "config/cats_config.hpp"
#include "config/globals.hpp"
#include "flash/lfs_custom.hpp"
#include "init/config.hpp"
#include "tasks/task_peripherals.hpp"
#include "util/enum_str_maps.hpp"
#include "util/error_handler.hpp"
#include "util/log.h"

namespace {
static_assert(sizeof(cats_config_t) == 380);
enum class Fault { None, Open, ShortFile, LongFile, Read, Write, Sync, Close, Rename, SpeedMap, Timer, Event };
Fault fault = Fault::None;
cats_config_t saved{};
cats_config_t staged{};
bool opened = false;
unsigned open_calls = 0;
unsigned replaced = 0;
unsigned deleted = 0;
unsigned created = 0;
uint32_t errors = 0;
osTimerFunc_t callback = nullptr;
void* context = nullptr;
}  // namespace

lfs_t lfs{};
event_action_map_elem_t* event_action_map = nullptr;
cats_timer_t ev_timers[NUM_TIMERS]{};
std::array<char*, NUM_REC_SPEEDS> recorder_speed_map{};
void init_recorder_speed_map() {
  static char speed[] = "100Hz";
  recorder_speed_map.fill(fault == Fault::SpeedMap ? nullptr : speed);
}
void log_raw(const char*, ...) {}
void add_error(cats_error_e error) { errors |= error; }

int lfs_file_open(lfs_t*, lfs_file_t*, const char* path, int flags) {
  ++open_calls;
  assert(!opened);
  if (flags == LFS_O_RDONLY) {
    assert(strcmp(path, "config") == 0);
  } else {
    assert(flags == (LFS_O_WRONLY | LFS_O_CREAT | LFS_O_TRUNC));
    assert(strcmp(path, "config.pending") == 0);
  }
  opened = fault != Fault::Open;
  return opened ? 0 : LFS_ERR_IO;
}
lfs_soff_t lfs_file_size(lfs_t*, lfs_file_t*) {
  assert(opened);
  if (fault == Fault::ShortFile) {
    return sizeof(saved.config_version);
  }
  return sizeof(saved) + (fault == Fault::LongFile);
}
lfs_ssize_t lfs_file_read(lfs_t*, lfs_file_t*, void* data, lfs_size_t size) {
  assert(opened && size == sizeof(saved));
  assert(fault != Fault::ShortFile && fault != Fault::LongFile);
  if (fault == Fault::Read) {
    size = sizeof(saved.config_version);
  }
  memcpy(data, &saved, size);
  return size;
}
lfs_ssize_t lfs_file_write(lfs_t*, lfs_file_t*, const void* data, lfs_size_t size) {
  assert(opened && size == sizeof(staged));
  memcpy(&staged, data, size);
  return size - (fault == Fault::Write);
}
int lfs_file_sync(lfs_t*, lfs_file_t*) {
  assert(opened && fault != Fault::Write);
  return fault == Fault::Sync ? LFS_ERR_IO : 0;
}
int lfs_file_close(lfs_t*, lfs_file_t*) {
  assert(opened);
  opened = false;
  return fault == Fault::Close ? LFS_ERR_IO : 0;
}
int lfs_rename(lfs_t*, const char* from, const char* to) {
  assert(!opened && strcmp(from, "config.pending") == 0 && strcmp(to, "config") == 0);
  assert(fault == Fault::Rename || fault == Fault::None);
  if (fault == Fault::Rename) {
    return LFS_ERR_IO;
  }
  ++replaced;
  saved = staged;
  return 0;
}

osTimerId_t osTimerNew(osTimerFunc_t fn, osTimerType_t type, void* arg, const osTimerAttr_t*) {
  assert(type == osTimerOnce && fn && arg);
  if (fault == Fault::Timer && created == 1) {
    return nullptr;
  }
  ++created;
  callback = fn;
  context = arg;
  return arg;
}
osStatus_t osTimerDelete(osTimerId_t id) {
  assert(id);
  ++deleted;
  return osOK;
}
osStatus_t trigger_timer_event(cats_event_e event, uint32_t session) {
  assert(event == EV_CUSTOM_2 && session == 42);
  return fault == Fault::Event ? osErrorResource : osOK;
}

int main() {
  cc_defaults(true, true);
  const auto valid = global_cats_config;
  saved = valid;
  assert(cc_validate(valid));
  global_cats_config.control_settings.main_altitude = 450;
  for (auto f : {Fault::Open, Fault::ShortFile, Fault::LongFile, Fault::Read, Fault::Close}) {
    fault = f;
    assert(!cc_load() && !opened && !replaced);
    assert(global_cats_config.control_settings.main_altitude == 450);
  }
  for (auto f : {Fault::Open, Fault::Write, Fault::Sync, Fault::Close, Fault::Rename}) {
    fault = f;
    assert(!cc_save() && !opened && !replaced);
    assert(saved.control_settings.main_altitude == 200);
  }
  fault = Fault::None;
  assert(cc_save() && replaced == 1 && saved.control_settings.main_altitude == 450);
  assert(cc_load() && global_cats_config.control_settings.main_altitude == 450);

  // The on-disk boolean representation is untrusted. Reading a malformed flag as bool is undefined.
  uint8_t bad = 2;
  memcpy(&saved.enable_testing_mode, &bad, 1);
  assert(!cc_load());
  saved = valid;
  memset(&saved.telemetry_settings.adaptive_power, 0xff, sizeof(saved.telemetry_settings.adaptive_power));
  assert(!cc_load());
  saved = valid;
  memset(saved.telemetry_settings.link_phrase, 'x', sizeof(saved.telemetry_settings.link_phrase));
  assert(!cc_load());
  saved = valid;
  saved.control_settings.liftoff_acc_threshold = 0;
  assert(!cc_load());
  saved = valid;
  saved.rec_speed_idx = NUM_REC_SPEEDS;
  assert(!cc_load());
  saved = valid;
  saved.timers[0] = {1200001, EV_LIFTOFF, EV_CUSTOM_1};
  assert(!cc_load());
  saved.timers[0] = {20, NUM_EVENTS, EV_CUSTOM_1};
  assert(!cc_load());
  saved.timers[0] = {20, EV_LIFTOFF, NUM_EVENTS};
  assert(!cc_load());
  saved = valid;
  saved.action_array[EV_READY][1] = -1;
  assert(!cc_load());
  saved = valid;
  saved.config_version--;
  assert(!load_and_set_config() && !event_action_map && replaced == 1);
  assert(errors & CATS_ERR_NON_USER_CFG);
  assert(!cc_get_num_actions(EV_APOGEE) && !cc_get_num_actions(EV_MAIN_DEPLOYMENT));

  global_cats_config = valid;
  auto& row = global_cats_config.action_array[EV_CUSTOM_2];
  for (uint16_t i = 0; i < ACTIONS_PER_EVENT; ++i) {
    row[2 * i] = ACT_OS_DELAY;
    row[2 * i + 1] = 10;
  }
  config_action_t action{};
  assert(cc_get_num_actions(EV_CUSTOM_2) == ACTIONS_PER_EVENT);
  assert(cc_get_action(EV_CUSTOM_2, ACTIONS_PER_EVENT - 1, &action) && action.arg == 10);
  assert(!cc_get_action(EV_CUSTOM_2, ACTIONS_PER_EVENT, &action));
  assert(!cc_get_action(static_cast<cats_event_e>(NUM_EVENTS), 0, &action));
  row[0] = NUM_ACTION_FUNCTIONS;
  const auto old_opens = open_calls;
  assert(!cc_get_action(EV_CUSTOM_2, 0, &action) && !cc_save() && old_opens == open_calls);

  saved = valid;
  saved.timers[0] = {1200000, EV_LIFTOFF, EV_CUSTOM_1};
  saved.timers[1] = {500, EV_CUSTOM_1, EV_CUSTOM_2};
  fault = Fault::SpeedMap;
  assert(!load_and_set_config() && !event_action_map);
  fault = Fault::Timer;
  assert(!load_and_set_config() && !event_action_map && created == 1 && deleted == 1);
  assert(errors & CATS_ERR_EVENT);
  fault = Fault::None;
  errors = 0;
  assert(load_and_set_config() && event_action_map && !errors);
  assert(event_action_map[EV_READY].action_list[0].action == ACT_SET_RECORDER_STATE);
  assert(event_action_map[EV_CALIBRATE].num_actions == 0);
  assert(ev_timers[0].timer_duration_ticks == 1200000 && ev_timers[1].timer_init_event == EV_CUSTOM_1);
  ev_timers[1].test_session = 42;
  callback(context);
  assert(!errors);
  assert(ev_timers[1].test_session == 0);
  fault = Fault::Event;
  ev_timers[1].test_session = 42;
  callback(context);
  assert(errors & CATS_ERR_EVENT);
}

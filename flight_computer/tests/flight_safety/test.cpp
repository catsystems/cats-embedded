// SPDX-License-Identifier: GPL-3.0-or-later
#include <cassert>
#include "control/flight_phases.hpp"
#include "control/preflight.hpp"
#include "tasks/task_peripherals.hpp"

cats_config_t global_cats_config{};
const peripheral_act_fp action_table[NUM_ACTION_FUNCTIONS]{};
static bool fail;
static bool locked;
static uint32_t attempts, accepted, faults, space = 16;
void record(timestamp_t, rec_entry_type_e, const void*) {}
void add_error(cats_error_e err) { faults |= err; }
int32_t osKernelLock() { assert(!locked); locked = true; return 0; }
int32_t osKernelUnlock() { assert(locked); locked = false; return 1; }
uint32_t osKernelGetTickCount() { return 10000; }
uint32_t osEventFlagsSet(osEventFlagsId_t, uint32_t flags) { return flags; }
uint32_t osEventFlagsClear(osEventFlagsId_t, uint32_t) { return 0; }
osStatus_t osTimerStart(osTimerId_t, uint32_t) { return osOK; }
uint32_t osMessageQueueGetSpace(osMessageQueueId_t) { return space; }
osStatus_t osMessageQueuePut(osMessageQueueId_t, const void*, uint8_t, uint32_t timeout) {
  assert(locked && !timeout);
  ++attempts;
  if (fail) return osErrorResource;
  ++accepted;
  return osOK;
}
osStatus_t osMessageQueueGet(osMessageQueueId_t, void*, uint8_t*, uint32_t) { std::abort(); }

int main() {
  Preflight check;
  using Result = Preflight::Result;
  FlightSample sample{};
  sample.baro_valid = sample.imu_valid = true;
  assert(check.Observe(sample, 0, 10, true) == Result::kInvalid);
  sample.data.acc.x = GRAVITY;
  sample.timestamp = UINT32_MAX - 4;
  assert(check.Observe(sample, 0, 10, true) == Result::kFresh);
  assert(check.Observe(sample, 1, 10, true) == Result::kDuplicate);
  sample.timestamp = 5;
  assert(check.Observe(sample, 6, 10, true) == Result::kFresh);
  assert(check.Observe(sample, 36, 10, true) == Result::kInvalid);
  sample.imu_valid = false;
  assert(check.Observe(sample, 6, 10, true) == Result::kInvalid);
  sample.imu_valid = true;
  sample.baro_valid = false;
  assert(check.Observe(sample, 6, 10, true) == Result::kInvalid);

  control_settings_t cfg{35, 200};
  flight_fsm_t state{};
  state.flight_state = CALIBRATING;
  assert(trigger_timer_event(EV_READY, 0) != osOK);
  fail = true;
  for (int i = 0; i < 1002; ++i) check_flight_phase(&state, sample.data.acc, {}, {}, &cfg);
  assert(state.flight_state == CALIBRATING && attempts == 1 && accepted == 0 && (faults & CATS_ERR_EVENT));
  fail = false;
  check_flight_phase(&state, sample.data.acc, {}, {}, &cfg);
  assert(state.flight_state == READY && accepted == 1);
  assert(trigger_event(EV_READY) == osOK && attempts == 2);
  space = 7;
  assert(trigger_event(EV_CUSTOM_1) != osOK && attempts == 2);
  fail = true;
  for (int i = 0; i < 11; ++i) check_flight_phase(&state, {50,0,0}, {}, {}, &cfg);
  assert(state.flight_state == READY && attempts == 3);
  fail = false;
  check_flight_phase(&state, {}, {}, {}, &cfg);
  assert(state.flight_state == THRUSTING && attempts == 4);
  fail = true;
  assert(trigger_event(EV_TOUCHDOWN) != osOK);
  fail = false;
  assert(trigger_event(EV_MAIN_DEPLOYMENT) == osOK && accepted == 3);
  assert(trigger_event(EV_TOUCHDOWN) == osOK && accepted == 4);
  assert(trigger_event(EV_CUSTOM_1) == osOK && accepted == 4);
  assert(trigger_event(EV_CUSTOM_2, false) != osOK);
  set_test_session_armed(true);
  assert(!pins);
  flight_mode_active = false;
  test_mode_active = true;
  assert(trigger_event(EV_CUSTOM_2, false) != osOK);
  set_test_session_armed(true);
  const auto old = active_test_session();
  assert(old != 0 && pins == PYRO_EN_Pin);
  assert(trigger_event(EV_CUSTOM_2, false) == osOK);
  pins |= PYRO2_Pin;
  set_test_session_armed(false);
  assert(!pins && active_test_session() == 0);
  set_test_session_armed(true);
  assert(active_test_session() != old && trigger_timer_event(EV_CUSTOM_2, old) != osOK);
}

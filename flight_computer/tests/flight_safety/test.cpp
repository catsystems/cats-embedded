// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later
#include <cassert>
#include <cmath>
#include <cstdlib>
#include <initializer_list>
#include "control/flight_phases.hpp"
#include "control/preflight.hpp"
#include "tasks/task_peripherals.hpp"

cats_config_t global_cats_config{};
const peripheral_act_fp action_table[NUM_ACTION_FUNCTIONS]{};
static bool fail;
static bool locked;
static uint32_t attempts, accepted, faults, space = 16;
static uint32_t now = 10000;
static cats_event_e last_event{};
void record(timestamp_t, rec_entry_type_e, const void*) {}
void add_error(cats_error_e err) { faults |= err; }
int32_t osKernelLock() { assert(!locked); locked = true; return 0; }
int32_t osKernelUnlock() { assert(locked); locked = false; return 1; }
uint32_t osKernelGetTickCount() { return now; }
uint32_t osEventFlagsSet(osEventFlagsId_t, uint32_t flags) { return flags; }
uint32_t osEventFlagsClear(osEventFlagsId_t, uint32_t) { return 0; }
osStatus_t osTimerStart(osTimerId_t, uint32_t) { return osOK; }
uint32_t osMessageQueueGetSpace(osMessageQueueId_t) { return space; }
osStatus_t osMessageQueuePut(osMessageQueueId_t, const void* data, uint8_t, uint32_t timeout) {
  assert(locked && !timeout);
  ++attempts;
  if (fail) return osErrorResource;
  last_event = static_cast<const peripheral_event_t*>(data)->event;
  ++accepted;
  return osOK;
}
osStatus_t osMessageQueueGet(osMessageQueueId_t, void*, uint8_t*, uint32_t) { std::abort(); }

static void check_apogee(uint32_t coast_ms) {
  const control_settings_t cfg{35, 200};
  flight_fsm_t state{.flight_state = COASTING};
  auto step = [&](float v) {
    now += 10;
    check_flight_phase(&state, {}, {}, {.height = 500, .velocity = v}, &cfg);
  };
  for (int i = 0; i < 155; ++i) step(i % 5 == 0 ? -1.0F : 1.0F);
  assert(state.flight_state == COASTING && attempts == 0);
  for (float interruption : {0.0F, 0.01F, NAN, INFINITY, -INFINITY}) {
    for (unsigned i = 0; i < APOGEE_SAFETY_COUNTER; ++i) step(-0.1F);
    step(interruption);
    assert(state.flight_state == COASTING && attempts == 0);
  }

  // 31 samples span 300 ms at 100 Hz. Keep the original guard decision across an enqueue retry.
  state.thrust_trigger_time = now + 310 - coast_ms;
  for (unsigned i = 0; i < APOGEE_SAFETY_COUNTER; ++i) step(-1);
  assert(attempts == 0);
  fail = true;
  step(-1);
  assert(state.flight_state == COASTING && attempts == 1 && accepted == 0);
  fail = false;
  step(1);
  step(-1);
  const bool early = coast_ms < 1500;
  assert(state.flight_state == (early ? TOUCHDOWN : DROGUE));
  assert(last_event == (early ? EV_TOUCHDOWN : EV_APOGEE) && accepted == 1);
}

int main(int argc, char** argv) {
  if (argc > 1) {
    check_apogee(std::strtoul(argv[1], nullptr, 10));
    return 0;
  }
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

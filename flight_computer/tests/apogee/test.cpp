// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later

#include "config/cats_config.hpp"
#include "control/flight_phases.hpp"
#include "tasks/task_peripherals.hpp"

#include <cassert>
#include <limits>

cats_config_t global_cats_config{};
static uint32_t tick;
static cats_event_e last_event;

uint32_t osKernelGetTickCount() { return tick; }
uint32_t osEventFlagsClear(osEventFlagsId_t, uint32_t) { return 0; }
uint32_t osEventFlagsSet(osEventFlagsId_t, uint32_t flags) { return flags; }
osStatus_t trigger_event(cats_event_e event, bool) {
  last_event = event;
  return osOK;
}

static void sample(flight_fsm_t &fsm, float velocity) {
  tick += 10;
  check_flight_phase(&fsm, {}, {}, {500.0F, velocity, -1.0F}, &global_cats_config.control_settings);
}

static flight_fsm_t burnout() {
  flight_fsm_t fsm{};
  fsm.flight_state = THRUSTING;
  tick = 3000;
  for (int i = 0; i < 11; ++i) sample(fsm, 10.0F);
  assert(fsm.flight_state == COASTING && last_event == EV_MAX_V && fsm.thrust_trigger_time == tick);
  return fsm;
}

static void interrupted(float interruption) {
  auto fsm = burnout();
  for (int i = 0; i < 200; ++i) sample(fsm, (i % 2 == 0) ? -1.0F : 1.0F);
  assert(fsm.flight_state == COASTING && last_event == EV_MAX_V);
  for (int i = 0; i < 30; ++i) sample(fsm, -1.0F);
  sample(fsm, interruption);
  for (int i = 0; i < 30; ++i) sample(fsm, -1.0F);
  assert(fsm.flight_state == COASTING && last_event == EV_MAX_V);
  sample(fsm, -1.0F);
  assert(fsm.flight_state == DROGUE && last_event == EV_APOGEE);
}

static void lockout(uint32_t elapsed, flight_fsm_e phase, cats_event_e event) {
  auto fsm = burnout();
  tick += elapsed - 310;
  for (int i = 0; i < 31; ++i) sample(fsm, -1.0F);
  assert(fsm.flight_state == phase && last_event == event);
}

static void interrupted_across_lockout() {
  auto fsm = burnout();
  // A zero at 1310 ms moves confirmation from 1480 ms to 1620 ms, past the 1500 ms guard.
  for (int elapsed = 10; elapsed < 1620; elapsed += 10) {
    const float velocity = elapsed < 1170 ? 1.0F : -1.0F;
    sample(fsm, elapsed == 1310 ? 0.0F : velocity);
    assert(fsm.flight_state == COASTING && last_event == EV_MAX_V);
  }
  sample(fsm, -1.0F);
  assert(fsm.flight_state == DROGUE && last_event == EV_APOGEE);
}

int main() {
  interrupted(1.0F);
  interrupted(0.0F);
  interrupted(std::numeric_limits<float>::quiet_NaN());
  interrupted(-std::numeric_limits<float>::infinity());
  lockout(1490, TOUCHDOWN, EV_TOUCHDOWN);
  lockout(1500, DROGUE, EV_APOGEE);
  interrupted_across_lockout();
}

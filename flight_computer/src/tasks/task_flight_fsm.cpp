/// Copyright (C) 2020, 2026 Control and Telemetry Systems GmbH
///
/// SPDX-License-Identifier: GPL-3.0-or-later

#include "tasks/task_flight_fsm.hpp"
#include "cmsis_os.h"
#include "config/cats_config.hpp"
#include "config/globals.hpp"
#include "control/flight_phases.hpp"
#include "tasks/task_peripherals.hpp"
#include "util/enum_str_maps.hpp"
#include "util/log.h"
#include "util/task_util.hpp"

namespace task {

[[noreturn]] void FlightFsm::Run() noexcept {
  const control_settings_t settings = global_cats_config.control_settings;

  fsm_flag_id = osEventFlagsNew(nullptr);
  if (fsm_flag_id == nullptr) {
    add_error(CATS_ERR_EVENT);
    for (;;) {
      osDelay(1000);
    }
  }
  osEventFlagsSet(fsm_flag_id, CALIBRATING);

  while (trigger_event(EV_CALIBRATE) != osOK) {
    osDelay(10);
  }
  Preflight preflight{};

  flight_fsm_t flight_state = {.flight_state = CALIBRATING};

  uint32_t tick_count = osKernelGetTickCount();
  constexpr uint32_t tick_update = sysGetTickFreq() / CONTROL_SAMPLING_FREQ;
  while (true) {
    const auto sample = m_task_preprocessing.GetFlightSample();
    const bool calibrating = flight_state.flight_state == CALIBRATING;
    const bool retry = flight_state.pending_state != INVALID;
    const auto result = flight_state.flight_state > READY || retry
                            ? Preflight::Result::kFresh
                            : preflight.Observe(sample, osKernelGetTickCount(), tick_update, calibrating);
    if (result == Preflight::Result::kFresh) {
      // Gyro calibration runs concurrently with the stationary qualification.
      if (calibrating && !sample.gyro_calibrated && flight_state.memory[0] >= TIME_THRESHOLD_CALIB_TO_READY) {
        flight_state.memory[0] = TIME_THRESHOLD_CALIB_TO_READY - 1;
      }
      check_flight_phase(&flight_state, sample.data.acc, sample.data.gyro,
                         m_task_state_estimation.GetEstimationOutput(), &settings);
    } else {
      flight_state.state_changed = false;
      if (result == Preflight::Result::kInvalid) {
        flight_state.memory[0] = 0;
        flight_state.memory[1] = 0;
      }
    }

    if (flight_state.state_changed) {
      log_info("State Changed FlightFSM to %s", GetStr(flight_state.flight_state, fsm_map));
      log_sim("State Changed FlightFSM to %s", GetStr(flight_state.flight_state, fsm_map));
      record(tick_count, FLIGHT_STATE, &flight_state.flight_state);
    }

    tick_count += tick_update;
    osDelayUntil(tick_count);
  }
}

}  // namespace task

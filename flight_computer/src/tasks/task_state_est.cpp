/// Copyright (C) 2020, 2026 Control and Telemetry Systems GmbH
///
/// SPDX-License-Identifier: GPL-3.0-or-later

#ifdef CATS_REPLAY
#include "bench.hpp"
#endif
#include "config/globals.hpp"
#include "tasks/task_state_est.hpp"
#include "util/task_util.hpp"
#include "util/trace_hooks.h"

namespace task {

// NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables)
StateEstimation* global_state_estimation = nullptr;

void StateEstimation::GetEstimationInputData() {
  /* After apogee we assume that the linear acceleration is zero. This assumption is true if the parachute has been
   * ejected. If this assumption is not done, the linear acceleration will be bad because of movement of the rocket
   * due to parachute forces. */
  const state_estimation_input_t input = m_task_preprocessing.GetEstimationInput();

  if (m_fsm_enum < DROGUE) {
    m_filter.measured_acceleration = input.acceleration_z;
  } else {
    m_filter.measured_acceleration = 0;
  }

  m_filter.measured_AGL = input.height_AGL;

  /* Do Orientation Filter */
  quaternion_kinematics(&m_orientation_filter, m_task_preprocessing.GetSIData().gyro);
}

estimation_output_t StateEstimation::GetEstimationOutput() const noexcept {
  estimation_output_t output = {};
  output.height = m_filter.x_bar_data[0];
  output.velocity = m_filter.x_bar_data[1];
  output.acceleration = m_filter.measured_acceleration + m_filter.x_bar_data[2];
  return output;
}

/**
 * @brief Function implementing the task_preprocessing thread.
 * @param argument: Not used
 * @retval None
 */
[[noreturn]] void StateEstimation::Run() noexcept {
  osDelay(1000);

  /* Initialize Kalman Filter */
  init_filter_struct(&m_filter);
  initialize_matrices(&m_filter);

  /* initialize Orientation State Estimation */
  init_orientation_filter(&m_orientation_filter);
  reset_orientation_filter(&m_orientation_filter);

  uint32_t tick_count = osKernelGetTickCount();
  constexpr uint32_t tick_update = sysGetTickFreq() / CONTROL_SAMPLING_FREQ;
  while (true) {
#ifdef CATS_REPLAY
    bench_check_end();
#endif
    /* update fsm enum */
    bool fsm_updated = GetNewFsmEnum();

    /* Reset IMU when we go from CALIBRATING to READY */
    if ((m_fsm_enum == READY) && fsm_updated) {
      reset_kalman(&m_filter);
      reset_orientation_filter(&m_orientation_filter);
    }

    /* Soft reset kalman filter when we go from Ready to thrusting */
    /* Reset Orientation Estimate when going to thrusting */
    if ((m_fsm_enum == THRUSTING) && fsm_updated) {
      soft_reset_kalman(&m_filter);
      reset_orientation_filter(&m_orientation_filter);
    }

    /* Write measurement data into the filter struct */
    GetEstimationInputData();

    /* Do a Kalman Step */
    CATS_BEGIN(CATS_OP_KALMAN, tick_count);
    kalman_step(&m_filter, m_fsm_enum);
    CATS_END(CATS_OP_KALMAN, tick_count);

    orientation_info_t orientation_info{};
    /*
    log_raw("[%lu] KF: q0: %ld; q1: %ld; q2: %ld; q3: %ld", tick_count, (int32_t)(orientation_filter.estimate_data[0] *
    1000), (int32_t)(orientation_filter.estimate_data[1] * 1000), (int32_t)(orientation_filter.estimate_data[2] * 1000),
              (int32_t)(orientation_filter.estimate_data[3] * 1000));
    */
    for (uint8_t i = 0; i < 4; i++) {
      orientation_info.estimated_orientation[i] =
          static_cast<int16_t>(m_orientation_filter.estimate_data[i] * 10000.0F);
    }

    record(tick_count, ORIENTATION_INFO, &orientation_info);

    /* record filtered data */
    filtered_data_info_t filtered_data_info = {
        .filtered_altitude_AGL = m_filter.measured_AGL,
        .filtered_acceleration = m_filter.measured_acceleration,
    };

    record(tick_count, FILTERED_DATA_INFO, &filtered_data_info);

    /* Log KF outputs */
    flight_info_t flight_info = {.height = m_filter.x_bar_data[0],
                                 .velocity = m_filter.x_bar_data[1],
                                 .acceleration = m_filter.measured_acceleration + m_filter.x_bar_data[2]};
    if (m_fsm_enum >= DROGUE) {
      flight_info.acceleration = m_filter.x_bar_data[2];
    }
    CATS_MARK(CATS_TRACE_SIGNAL_FLOAT, CATS_SIGNAL_HEIGHT, __builtin_bit_cast(uint32_t, flight_info.height));
    CATS_MARK(CATS_TRACE_SIGNAL_FLOAT, CATS_SIGNAL_VELOCITY, __builtin_bit_cast(uint32_t, flight_info.velocity));
    CATS_MARK(CATS_TRACE_SIGNAL_FLOAT, CATS_SIGNAL_ACCELERATION,
              __builtin_bit_cast(uint32_t, flight_info.acceleration));
    record(tick_count, FLIGHT_INFO, &flight_info);

    // log_info("H: %ld; V: %ld; A: %ld; O: %ld", (int32_t)((float)filter.x_bar.pData[0] * 1000),
    //          (int32_t)((float)filter.x_bar.pData[1] * 1000), (int32_t)(filtered_data_info.filtered_acceleration *
    //          1000), (int32_t)((float)filter.x_bar.pData[2] * 1000));
    log_sim("[%lu]: height: %f, velocity: %f, offset: %f", tick_count, static_cast<double>(m_filter.x_bar.pData[0]),
            static_cast<double>(m_filter.x_bar.pData[1]), static_cast<double>(m_filter.x_bar_data[2]));

    tick_count += tick_update;
    osDelayUntil(tick_count);
  }
}

}  // namespace task

/// Copyright (C) 2020, 2026 Control and Telemetry Systems GmbH
///
/// SPDX-License-Identifier: GPL-3.0-or-later

#include "tasks/task_sensor_read.hpp"
#include "cmsis_os.h"
#include "config/globals.hpp"
#include "flash/recorder.hpp"

#include "sensors/ms5607.hpp"
#include "util/log.h"
#include "util/task_util.hpp"

#include "FreeRTOS.h"
#include "task.h"

namespace task {

SensorRead::Frame SensorRead::GetFrame() const noexcept {
  taskENTER_CRITICAL();
  const auto frame = m_frame;
  taskEXIT_CRITICAL();
  return frame;
}

[[noreturn]] void SensorRead::Run() noexcept {
  static_assert(NUM_IMU == 1 && NUM_BARO == 1);
  using Request = sensor::Ms5607::Request;
  constexpr uint32_t half_period = sysGetTickFreq() / (2U * CONTROL_SAMPLING_FREQ);
  Frame frame{};
  while (true) {
    // Require one complete temperature/pressure pair. Never catch up by
    // reading a conversion twice or before its conversion interval elapsed.
    bool valid = baro_initialized[0] && m_barometer->Prepare(Request::kTemperature);
    osDelay(half_period);
    valid = valid && m_barometer->Read() && m_barometer->Prepare(Request::kPressure);
    osDelay(half_period);
    frame.baro_valid = valid && m_barometer->Read();
    if (frame.baro_valid) {
      m_barometer->GetMeasurement(frame.baro.pressure, frame.baro.temperature);
    }
    imu_data_t raw{};
    frame.imu_valid = imu_initialized[0] && m_imu->ReadGyroRaw(&raw.gyro.x) && m_imu->ReadAccelRaw(&raw.acc.x);
    if (frame.imu_valid) {
      frame.imu = raw;
    }
    if (simulation_started) {
      frame.baro.pressure = global_baro_sim[0].pressure;
      frame.imu.acc = global_imu_sim[0].acc;
      frame.baro_valid = frame.imu_valid = true;
    }
    frame.timestamp = osKernelGetTickCount();
    taskENTER_CRITICAL();
    m_frame = frame;
    taskEXIT_CRITICAL();
    if (frame.baro_valid) {
      record(frame.timestamp, BARO, &frame.baro);
    }
    if (frame.imu_valid) {
      record(frame.timestamp, IMU, &frame.imu);
    }
  }
}

}  // namespace task

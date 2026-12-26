/// Copyright (C) 2020, 2026 Control and Telemetry Systems GmbH
///
/// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

#include "sensors/lsm6dso32.hpp"
#include "sensors/ms5607.hpp"

#include "config/globals.hpp"

bool init_storage();
bool unmount_storage();
bool begin_maintenance();
void end_maintenance();

template <typename Sensor>
bool init_sensor(Sensor& sensor) {
  for (uint32_t attempt = 0; attempt <= 20; ++attempt) {
    if (sensor.Init()) {
      return true;
    }
    HAL_Delay(10);
  }
  return false;
}

template <typename TImu, typename TBaro>
void init_devices(TImu& imu, TBaro& barometer) {
  imu_initialized[0] = init_sensor(imu);
  baro_initialized[0] = init_sensor(barometer);
  if (!imu_initialized[0] || !baro_initialized[0]) {
    log_error("Sensor initialization failed. Preflight inhibited.");
  }
}

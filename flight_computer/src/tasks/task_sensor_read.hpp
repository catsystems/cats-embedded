/// Copyright (C) 2020, 2026 Control and Telemetry Systems GmbH
///
/// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

#include "task.hpp"

#include "sensors/lsm6dso32.hpp"
#include "sensors/ms5607.hpp"
#include "util/log.h"
#include "util/types.hpp"

namespace task {

class SensorRead final : public Task<SensorRead, 512> {
 public:
  SensorRead() = default;
  explicit SensorRead(sensor::Lsm6dso32* imu, sensor::Ms5607* barometer) : m_imu(imu), m_barometer(barometer) {}

  struct Frame {
    imu_data_t imu{};
    baro_data_t baro{};
    uint32_t timestamp{};
    bool imu_valid{};
    bool baro_valid{};
  };
  [[nodiscard]] Frame GetFrame() const noexcept;

 private:
  [[noreturn]] void Run() noexcept override;
  sensor::Lsm6dso32* m_imu{nullptr};
  sensor::Ms5607* m_barometer{nullptr};
  Frame m_frame{};
};

}  // namespace task

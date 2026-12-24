/// Copyright (C) 2026 Control and Telemetry Systems GmbH
/// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "util/types.hpp"

struct FlightSample {
  SI_data_t data{};
  uint32_t timestamp{};
  bool imu_valid{};
  bool baro_valid{};
  bool gyro_calibrated{};
};

// Only qualify READY from independent readings. A late control task must not
// count repeated copies of the last sample as a sequence of stationary ones.
class Preflight {
 public:
  enum class Result { kInvalid, kDuplicate, kFresh };

  Result Observe(const FlightSample& sample, uint32_t now, uint32_t period, bool calibrating) {
    const auto& a = sample.data.acc;
    const float norm2 = a.x * a.x + a.y * a.y + a.z * a.z;
    // Broad gravity sanity check during stationary calibration only.
    const bool plausible = norm2 >= 0.25F * GRAVITY * GRAVITY && norm2 <= 2.25F * GRAVITY * GRAVITY;
    if (!sample.imu_valid || now - sample.timestamp > 3U * period ||
        (calibrating && (!sample.baro_valid || !plausible))) {
      seen = false;
      return Result::kInvalid;
    }
    if (seen && sample.timestamp == last) {
      return Result::kDuplicate;
    }
    const bool gap = seen && sample.timestamp - last > 3U * period;
    last = sample.timestamp;
    seen = true;
    return gap ? Result::kInvalid : Result::kFresh;
  }

 private:
  bool seen{};
  uint32_t last{};
};

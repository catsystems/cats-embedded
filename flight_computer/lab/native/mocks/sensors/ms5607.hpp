// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <cstdint>

namespace sensor {
struct Ms5607 {
  enum class Request { kTemperature, kPressure };
  void Prepare(Request) {}
  void Read() {}
  void GetMeasurement(int32_t& pressure, int32_t& temperature);
};
}  // namespace sensor

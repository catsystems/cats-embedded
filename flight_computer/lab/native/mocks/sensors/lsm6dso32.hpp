// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <cstdint>

namespace sensor {
struct Lsm6dso32 {
  void ReadGyroRaw(int16_t* xyz);
  void ReadAccelRaw(int16_t* xyz);
};
}  // namespace sensor

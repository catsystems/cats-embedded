// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#if !defined(CATS_REPLAY) && !(defined(CATS_TRACE) && defined(__linux__))
#error "The experimental estimator is restricted to isolated replay and native Flight Lab builds"
#endif

#include <cmath>

namespace experimental {
// Invert the first three U.S. Standard Atmosphere layers. Keep Vega's pressure
// reference and pad subtraction independent of the simulated environment.
inline float pressure_height(float pressure_pa, float reference_pa) {
  constexpr float kEarthRadius = 6356766.0F;
  constexpr float kPressure11 = 0.2233611F;
  constexpr float kPressure20 = 0.05403295F;
  const float ratio = pressure_pa / reference_pa;
  float geopotential;
  if (ratio >= kPressure11) {
    geopotential = (288.15F / 0.0065F) * (1.0F - powf(ratio, 1.0F / 5.25588F));
  } else if (ratio >= kPressure20) {
    geopotential = 11000.0F - 6341.62F * logf(ratio / kPressure11);
  } else {
    geopotential = 20000.0F + 216650.0F * (powf(kPressure20 / ratio, 1.0F / 34.1632F) - 1.0F);
  }
  return kEarthRadius * geopotential / (kEarthRadius - geopotential);
}
}  // namespace experimental

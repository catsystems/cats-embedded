// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later
#include <cassert>
#include <cmath>
#include <initializer_list>

#include "config/control_config.hpp"
#include "control/data_processing.hpp"
#include "control/kalman_filter.hpp"

bool get_error_by_tag(cats_error_e) { return false; }

static void test_pressure_height() {
  // Geometric altitudes in the three layers, using Vega's pressure reference.
  assert(calculate_height(P_INITIAL) == 0);
  assert(std::abs(calculate_height(54008.25F) - 5000) < 0.1F);
  assert(std::abs(calculate_height(12102.86F) - 15000) < 0.1F);
  assert(std::abs(calculate_height(1196.15F) - 30000) < 0.1F);
  // Cross both geopotential layer boundaries from both directions.
  for (const float step : {-0.1F, 0.1F}) {
    assert(std::abs(calculate_height(P_INITIAL * 0.2233611F + step) - 11019.07F) < 0.1F);
    assert(std::abs(calculate_height(P_INITIAL * 0.05403295F + step) - 20063.12F) < 0.2F);
  }
  float previous = calculate_height(1000);
  for (int pressure = 1001; pressure <= 110000; ++pressure) {
    const float current = calculate_height(static_cast<float>(pressure));
    assert(std::isfinite(current) && current < previous);
    previous = current;
  }
}

int main() {
  test_pressure_height();
  kalman_filter_t filter{};
  filter.x_bar_data[1] = 10;
  reset_kalman(&filter);
  assert(filter.x_bar_data[1] == 0);
}

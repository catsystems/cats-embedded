// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "config/cats_config.hpp"
#include "trace.h"

namespace bench_profile {
// The GUI creates this file only in the selected build's private source
// snapshot. Normal native and replay builds use the firmware defaults.
#if __has_include("selected_profile.hpp")
#include "selected_profile.hpp"
#else
inline constexpr uint32_t id = 0;
inline void apply(cats_config_t&) {}
#endif

inline void mark(const cats_config_t& config) {
  CATS_MARK(CATS_TRACE_PROFILE, CATS_PROFILE_LIFTOFF_THRESHOLD, config.control_settings.liftoff_acc_threshold);
  CATS_MARK(CATS_TRACE_PROFILE, CATS_PROFILE_MAIN_ALTITUDE, config.control_settings.main_altitude);
  CATS_MARK(CATS_TRACE_PROFILE, CATS_PROFILE_RECORDER_MASK, config.rec_mask);
  CATS_MARK(CATS_TRACE_PROFILE, CATS_PROFILE_RECORDER_SPEED, config.rec_speed_idx);
  if constexpr (id != 0) CATS_MARK(CATS_TRACE_PROFILE, CATS_PROFILE_ID, id);
}
}  // namespace bench_profile

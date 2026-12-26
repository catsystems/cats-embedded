// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "util/types.hpp"

extern cats_timer_t ev_timers[NUM_TIMERS];
extern event_action_map_elem_t* event_action_map;
inline void HAL_Delay(uint32_t) {}

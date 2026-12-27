// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "util/types.hpp"

inline osEventFlagsId_t fsm_flag_id{};
osStatus_t trigger_event(cats_event_e event, bool unique = true);

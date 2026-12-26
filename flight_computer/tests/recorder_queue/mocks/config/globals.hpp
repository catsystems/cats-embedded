// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "flash/recorder.hpp"

extern osMessageQueueId_t rec_queue;
extern osMessageQueueId_t rec_cmd_queue;
inline constexpr char code_version[] = "test";
extern volatile recorder_status_e global_recorder_status;
inline bool flight_mode_active = true;

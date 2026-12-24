// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "flash/recorder.hpp"

extern osMessageQueueId_t rec_queue;
extern osMessageQueueId_t rec_cmd_queue;
inline constexpr char code_version[] = "test";

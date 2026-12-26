// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "flash/recorder.hpp"

struct StaticTask_t {};
inline bool flight_mode_active = true;
inline bool test_mode_active{};
inline osMessageQueueId_t event_queue{};
inline osEventFlagsId_t fsm_flag_id{};
inline cats_timer_t ev_timers[NUM_TIMERS]{};
inline event_action_map_elem_t* event_action_map{};

constexpr int PYRO_EN_GPIO_Port = 0, PYRO_EN_Pin = 1, PYRO1_GPIO_Port = 0, PYRO1_Pin = 2;
constexpr int PYRO2_GPIO_Port = 0, PYRO2_Pin = 4, IO1_GPIO_Port = 0, IO1_Pin = 8;
constexpr int GPIO_PIN_RESET = 0, GPIO_PIN_SET = 1;
inline int pins = 0;
inline void HAL_GPIO_WritePin(int, int pin, int value) {
  pins = value ? pins | pin : pins & ~pin;
}

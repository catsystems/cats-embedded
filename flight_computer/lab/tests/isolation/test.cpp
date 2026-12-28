// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later
#include <cassert>
#include <cstdlib>
#include <vector>

#include "config/cats_config.hpp"
#include "config/globals.hpp"
#include "trace.h"

void bench_configure();
cats_config_t global_cats_config{};
TIM_HandleTypeDef htim3{TIM3, 910, 2123}, htim4{TIM4};
using Requests = std::vector<std::pair<uint8_t, uint32_t>>;
Requests requests;
void cats_trace_mark(uint8_t kind, uint8_t subject, uint32_t value) {
  if (kind == CATS_TRACE_OUTPUT) requests.emplace_back(subject, value);
}

void Error_Handler() { std::abort(); }
bool set_recorder_state(int16_t) { std::abort(); }
osStatus_t osDelay(uint32_t) { std::abort(); }
void driver::Servo::SetPosition(uint16_t) { std::abort(); }

int main() {
  // Before configuration, a combined write must still service flash chip select.
  HAL_GPIO_WritePin(GPIOB, 0x03f4 | FLASH_CS_Pin, GPIO_PIN_SET);
  assert(port_b.high == FLASH_CS_Pin && requests.empty());
  HAL_GPIO_WritePin(GPIOB, FLASH_CS_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(&port_c, PYRO_EN_Pin, GPIO_PIN_SET);
  assert(port_c.high == PYRO_EN_Pin);

  auto& radio = global_cats_config.telemetry_settings;
  radio = {"link", "test", 25, true, ON};
  global_cats_config.enable_testing_mode = true;
  bench_configure();
  assert(port_b.locked == 0x03f4 && !port_b.high && usb_communication_complete);
  assert(!global_cats_config.enable_testing_mode && !radio.enable_telemetry && radio.adaptive_power == OFF);
  assert(!radio.link_phrase[0] && !radio.test_phrase[0] && radio.power_level == 25);

  // Exercise the common enable and each real action handler in both states.
  for (const auto state : {GPIO_PIN_SET, GPIO_PIN_RESET}) {
    HAL_GPIO_WritePin(PYRO_EN_GPIO_Port, PYRO_EN_Pin, state);
    assert(action_table[ACT_HIGH_CURRENT_ONE](state));
    assert(action_table[ACT_HIGH_CURRENT_TWO](state));
    assert(action_table[ACT_LOW_LEVEL_ONE](state));
    assert(!port_b.high);
  }
  assert((requests == Requests{{1, 1}, {2, 1}, {3, 1}, {4, 1}, {1, 0}, {2, 0}, {3, 0}, {4, 0}}));

  requests.clear();
  driver::Pwm(SERVO_TIMER_HANDLE, SERVO_TIMER_CHANNEL_1).Start();
  driver::Pwm(SERVO_TIMER_HANDLE, SERVO_TIMER_CHANNEL_2).Start();
  driver::Pwm(BUZZER_TIMER_HANDLE, BUZZER_TIMER_CHANNEL).Start();
  assert(!htim3.started && htim4.started && (requests == Requests{{5, 910}, {6, 2123}}));
}

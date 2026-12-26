/// Copyright (C) 2026 Control and Telemetry Systems GmbH
/// SPDX-License-Identifier: GPL-3.0-or-later

#ifdef CATS_REPLAY

#include "config/cats_config.hpp"
#include "config/globals.hpp"
#include "trace.h"

namespace {
// Vega GPIOB. TIM3 drives the servos and TIM4 drives the buzzer.
constexpr uint16_t kIsolated = PYRO_EN_Pin | PYRO1_Pin | PYRO2_Pin | IO1_Pin | GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6;
bool configured = false;
}  // namespace

extern "C" void __real_HAL_GPIO_WritePin(GPIO_TypeDef* port, uint16_t pins, GPIO_PinState state);
extern "C" HAL_StatusTypeDef __real_HAL_TIM_PWM_Start(TIM_HandleTypeDef* timer, uint32_t channel);

void bench_configure() {
  // Drive the pins low before disconnecting their timer functions. A direct reference
  // to __real_ here also makes a missing GPIO --wrap option a link failure.
  __real_HAL_GPIO_WritePin(GPIOB, kIsolated, GPIO_PIN_RESET);
  GPIO_InitTypeDef outputs{};
  outputs.Pin = kIsolated;
  outputs.Mode = GPIO_MODE_OUTPUT_PP;
  outputs.Pull = GPIO_NOPULL;
  outputs.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &outputs);
  if (HAL_GPIO_LockPin(GPIOB, kIsolated) != HAL_OK) {
    Error_Handler();
  }

  // Only override RAM. The caller still requires successful configuration loading.
  // Empty phrases also prevent the boot button and radio from opening a test session.
  global_cats_config.enable_testing_mode = false;
  auto& radio = global_cats_config.telemetry_settings;
  radio = {.power_level = radio.power_level, .enable_telemetry = false, .adaptive_power = OFF};
  usb_communication_complete = true;  // Keep the health task from starting USB, CDC and the CLI.
  configured = true;
}

// Active even during target startup. Preserve unrelated pins in a combined write.
extern "C" void __wrap_HAL_GPIO_WritePin(GPIO_TypeDef* port, uint16_t pins, GPIO_PinState state) {
  if (port == GPIOB && (pins & kIsolated) != 0) {
    __real_HAL_GPIO_WritePin(port, pins & kIsolated, GPIO_PIN_RESET);
    if (configured) {
      if (pins & PYRO_EN_Pin) CATS_MARK(CATS_TRACE_OUTPUT, CATS_OUTPUT_PYRO_ENABLE, state);
      if (pins & PYRO1_Pin) CATS_MARK(CATS_TRACE_OUTPUT, CATS_OUTPUT_PYRO1, state);
      if (pins & PYRO2_Pin) CATS_MARK(CATS_TRACE_OUTPUT, CATS_OUTPUT_PYRO2, state);
      if (pins & IO1_Pin) CATS_MARK(CATS_TRACE_OUTPUT, CATS_OUTPUT_IO1, state);
    }
    pins &= ~kIsolated;
  }
  if (pins != 0) {
    __real_HAL_GPIO_WritePin(port, pins, state);
  }
}

extern "C" HAL_StatusTypeDef __wrap_HAL_TIM_PWM_Start(TIM_HandleTypeDef* timer, uint32_t channel) {
  if (timer->Instance == TIM3) {
    if (configured && (channel == TIM_CHANNEL_1 || channel == TIM_CHANNEL_2)) {
      CATS_MARK(CATS_TRACE_OUTPUT, channel == TIM_CHANNEL_1 ? CATS_OUTPUT_SERVO1 : CATS_OUTPUT_SERVO2,
                __HAL_TIM_GET_COMPARE(timer, channel));
    }
    return HAL_OK;
  }
  return __real_HAL_TIM_PWM_Start(timer, channel);
}

#endif

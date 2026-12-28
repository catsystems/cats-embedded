// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later
#include <cassert>
#include "stm32f4xx_hal.h"

void HAL_GPIO_WritePin(GPIO_TypeDef* port, uint16_t pins, GPIO_PinState state) {
  if (state == GPIO_PIN_SET) {
    assert(port != GPIOB || !(pins & 0x03f4));  // No transient highs on PB2 or PB4–9.
    port->high |= pins;
  } else {
    port->high &= ~pins;
  }
}

void HAL_GPIO_Init(GPIO_TypeDef* port, GPIO_InitTypeDef* setup) {
  assert(!(port->locked & setup->Pin) && setup->Mode == GPIO_MODE_OUTPUT_PP);
  port->outputs |= setup->Pin;
}

HAL_StatusTypeDef HAL_GPIO_LockPin(GPIO_TypeDef* port, uint16_t pins) {
  assert(port->outputs == pins);
  port->locked = pins;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef* timer, uint32_t) {
  assert(timer->Instance != TIM3);
  timer->started = true;
  return HAL_OK;
}

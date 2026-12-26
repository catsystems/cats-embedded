// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "stm32f4xx.h"

enum GPIO_PinState { GPIO_PIN_RESET, GPIO_PIN_SET };
enum HAL_StatusTypeDef { HAL_OK, HAL_ERROR };
enum { GPIO_MODE_OUTPUT_PP = 1, GPIO_NOPULL, GPIO_SPEED_FREQ_LOW };
struct GPIO_InitTypeDef {
  uint16_t Pin;
  int Mode, Pull, Speed;
};
inline uint32_t __HAL_TIM_GET_COMPARE(TIM_HandleTypeDef* timer, uint32_t channel) {
  return channel == TIM_CHANNEL_1 ? timer->ccr1 : timer->ccr2;
}
extern "C" void HAL_GPIO_WritePin(GPIO_TypeDef*, uint16_t, GPIO_PinState);
extern "C" HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef*, uint32_t);
void HAL_GPIO_Init(GPIO_TypeDef*, GPIO_InitTypeDef*);
HAL_StatusTypeDef HAL_GPIO_LockPin(GPIO_TypeDef*, uint16_t);
void HAL_TIM_PWM_Stop(TIM_HandleTypeDef*, uint32_t);
int HAL_SPI_Transmit(SPI_HandleTypeDef*, uint8_t*, uint16_t, uint32_t);
int HAL_SPI_Receive(SPI_HandleTypeDef*, uint8_t*, uint16_t, uint32_t);

// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "stm32f4xx.h"

enum GPIO_PinState { GPIO_PIN_RESET, GPIO_PIN_SET };
void HAL_GPIO_WritePin(int port, int pin, GPIO_PinState state);
inline void HAL_Delay(uint32_t) {}  // Config loader runs before the scheduler.

// Declarations only. Unexpected hardware calls must fail to link.
inline constexpr int HAL_OK = 0;
int HAL_SPI_Transmit(SPI_HandleTypeDef*, uint8_t*, uint16_t, uint32_t);
int HAL_SPI_Receive(SPI_HandleTypeDef*, uint8_t*, uint16_t, uint32_t);
enum { TIM_CHANNEL_1 = 0, TIM_CHANNEL_2 = 4, TIM_OCMODE_PWM1, TIM_OCPOLARITY_HIGH, TIM_OCFAST_DISABLE };
struct TIM_OC_InitTypeDef {
  uint32_t OCMode{}, Pulse{}, OCPolarity{}, OCFastMode{};
};
extern "C" uint32_t SystemCoreClock;
inline void HAL_TIM_PWM_Init(TIM_HandleTypeDef*) {}
void HAL_TIM_PWM_ConfigChannel(TIM_HandleTypeDef*, TIM_OC_InitTypeDef*, uint32_t);
void HAL_TIM_PWM_Start(TIM_HandleTypeDef*, uint32_t);
void HAL_TIM_PWM_Stop(TIM_HandleTypeDef*, uint32_t);

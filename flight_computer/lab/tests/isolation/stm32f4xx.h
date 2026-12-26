// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <cstdint>

// Use Vega's actual target.hpp pin assignments with in-memory GPIO and timer registers.
struct GPIO_TypeDef {
  uint16_t high{}, outputs{}, locked{};
};
inline GPIO_TypeDef port_b{}, port_c{};
inline constexpr auto GPIOB = &port_b;
inline constexpr uint16_t GPIO_PIN_2 = 1 << 2, GPIO_PIN_4 = 1 << 4, GPIO_PIN_5 = 1 << 5, GPIO_PIN_6 = 1 << 6;
inline constexpr uint16_t GPIO_PIN_7 = 1 << 7, GPIO_PIN_8 = 1 << 8, GPIO_PIN_9 = 1 << 9, GPIO_PIN_12 = 1 << 12;

enum { TIM3 = 3, TIM4, TIM_CHANNEL_1 = 0, TIM_CHANNEL_2 = 4 };
struct TIM_HandleTypeDef {
  int Instance;
  uint32_t ccr1{}, ccr2{};
  bool started{};
};
struct SPI_HandleTypeDef {};
struct RTC_HandleTypeDef {};
struct ADC_HandleTypeDef {};
struct DMA_HandleTypeDef {};
struct UART_HandleTypeDef {};
struct StaticTask_t {};
using TickType_t = uint32_t;

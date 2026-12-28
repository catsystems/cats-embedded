// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <cstdint>

// Only types and pins needed by target/VEGA/target.hpp and driver declarations.
struct TIM_HandleTypeDef {
  struct {
    uint32_t Prescaler{}, Period{};
  } Init{};
  uint32_t ccr1{}, ccr2{};
};
struct SPI_HandleTypeDef {};
struct RTC_HandleTypeDef {};
struct ADC_HandleTypeDef {};
struct DMA_HandleTypeDef {};
struct UART_HandleTypeDef {};
struct StaticTask_t {};
using TickType_t = uint32_t;

inline constexpr int GPIOB = 0;
inline constexpr int GPIO_PIN_2 = 1 << 2;
inline constexpr int GPIO_PIN_7 = 1 << 7;
inline constexpr int GPIO_PIN_8 = 1 << 8;
inline constexpr int GPIO_PIN_9 = 1 << 9;

// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <cstdint>

enum HAL_StatusTypeDef { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT };
enum HAL_UART_StateTypeDef { HAL_UART_STATE_READY = 0x20, HAL_UART_STATE_BUSY_RX = 0x22 };
constexpr uint32_t USART_CR1_RXNEIE = 1U << 5;
constexpr uint32_t USART_CR3_EIE = 1U;
constexpr uint32_t USART_SR_ORE = 1U << 3;

struct USART_TypeDef {
  uint32_t CR1{}, CR3{}, SR{};
};

struct UART_HandleTypeDef {
  USART_TypeDef* Instance;
  HAL_UART_StateTypeDef RxState{HAL_UART_STATE_READY};
  uint8_t* pRxBuffPtr{};
  uint16_t RxXferCount{};
};

extern UART_HandleTypeDef huart1;
#define TELEMETRY_UART_HANDLE huart1

inline uint32_t primask = 0;
inline uint32_t __get_PRIMASK() { return primask; }
inline void __disable_irq() { primask = 1; }
inline void __set_PRIMASK(uint32_t value) { primask = value; }
inline void __HAL_UART_CLEAR_OREFLAG(UART_HandleTypeDef* uart) { uart->Instance->SR &= ~USART_SR_ORE; }

HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef*, uint8_t*, uint16_t, uint32_t);
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef*, uint8_t*, uint16_t);
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef*);
extern "C" void HAL_UART_RxCpltCallback(UART_HandleTypeDef*);
extern "C" void HAL_UART_ErrorCallback(UART_HandleTypeDef*);

uint32_t HAL_GetTick();

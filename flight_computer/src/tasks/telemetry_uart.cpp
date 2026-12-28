/// Copyright (C) 2026 Control and Telemetry Systems GmbH
///
/// SPDX-License-Identifier: GPL-3.0-or-later

#include "tasks/telemetry_uart.hpp"
#include "util/trace_hooks.h"

#include "comm/fifo.hpp"
#include "target.hpp"

namespace task::telemetry_uart {
namespace {

// An 18-byte frame takes 1.56 ms at 115200 baud. Allow for tick rounding and recorder preemption.
constexpr uint32_t kTxTimeoutMs = 4;

// NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables)
uint8_t rx_byte;
// GNSS and link messages can arrive together between 100 ms reads. Allow two 57-byte bursts.
uint8_t buffer[128];
// Timestamp each byte on arrival so queued GNSS frames do not gain a fresh timeout when drained.
uint32_t arrival_ms[sizeof(buffer)];
fifo_t fifo{.head = 0, .tail = 0, .used = 0, .size = sizeof(buffer), .buf = buffer, .mutex = false};
bool receive_started = false;
volatile bool rx_gap = false;
// NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)

// Called in the UART interrupt or with interrupts masked. Keep bytes arriving after the gap.
void MarkGap() noexcept {
  CATS_MARK(CATS_TRACE_RX_GAP, CATS_TRACE_NONE, fifo.used);
  fifo_reset(&fifo);
  rx_gap = true;
}

bool Receiving() noexcept {
  const auto& uart = TELEMETRY_UART_HANDLE;
  return uart.RxState == HAL_UART_STATE_BUSY_RX && uart.RxXferCount == 1 &&
         (uart.Instance->CR1 & USART_CR1_RXNEIE) != 0 && (uart.Instance->CR3 & USART_CR3_EIE) != 0;
}

// USART1 runs at priority zero, above the FreeRTOS critical-section mask.
// Only mask interrupts for the non-DMA RX setup or a single FIFO operation, never for TX.
void EnsureReceive() noexcept {
  const uint32_t mask = __get_PRIMASK();
  __disable_irq();
  if (!Receiving()) {
    auto& uart = TELEMETRY_UART_HANDLE;
    if (receive_started) {
      MarkGap();
    }
    // Repair a BUSY_RX handle with missing interrupt enables, then clear any stale overrun.
    if (uart.RxState == HAL_UART_STATE_READY || HAL_UART_AbortReceive(&uart) == HAL_OK) {
      __HAL_UART_CLEAR_OREFLAG(&uart);
      if (HAL_UART_Receive_IT(&uart, &rx_byte, 1) != HAL_OK) {
        MarkGap();
      }
    }
  }
  __set_PRIMASK(mask);
}

}  // namespace

void StartReceive() noexcept {
  EnsureReceive();
  receive_started = true;
}

void Transmit(uint8_t* data, uint16_t size) noexcept {
  CATS_BEGIN(CATS_OP_UART_TX, TIM1->CNT);
  const auto result = HAL_UART_Transmit(&TELEMETRY_UART_HANDLE, data, size, kTxTimeoutMs);
  CATS_END(CATS_OP_UART_TX, result);
#ifdef CATS_TRACE
  if (result == HAL_OK && size >= 3) {
    CATS_MARK(CATS_TRACE_UART_TX, CATS_TRACE_NONE,
              (uint32_t{data[0]} << 16) | (uint32_t{data[1]} << 8) | data[size - 1]);
  } else if (result != HAL_OK) {
    static uint32_t counts[CATS_UART_ERROR + 1]{};
    const auto id = result == HAL_BUSY ? CATS_UART_BUSY : result == HAL_TIMEOUT ? CATS_UART_TIMEOUT : CATS_UART_ERROR;
    CATS_MARK(CATS_TRACE_UART_HEALTH, id, ++counts[id]);
  }
#endif
  // A TX timeout disables RX. Even a successful TX can race the one-byte rearm on HAL's shared lock.
  // If RX fails to rearm, try again on the next send.
  if (receive_started && (result != HAL_OK || !Receiving())) {
    CATS_BEGIN(CATS_OP_RX_REPAIR, Receiving());
    EnsureReceive();
    CATS_END(CATS_OP_RX_REPAIR, Receiving());
  }
}

ReadResult ReadByte(uint8_t& byte, uint32_t& received_ms) noexcept {
  const uint32_t mask = __get_PRIMASK();
  __disable_irq();
  ReadResult result = ReadResult::kEmpty;
  const uint32_t slot = fifo.tail;
  if (rx_gap) {
    rx_gap = false;
    result = ReadResult::kGap;
  } else if (fifo_read_byte(&fifo, &byte)) {
    received_ms = arrival_ms[slot];
    result = ReadResult::kByte;
  }
  __set_PRIMASK(mask);
  return result;
}

extern "C" void HAL_UART_RxCpltCallback(UART_HandleTypeDef* huart) {
  if (huart == &TELEMETRY_UART_HANDLE) {
    const uint8_t byte = rx_byte;
    const uint32_t slot = fifo.head;
    // Never wait for FIFO space or retry a busy HAL lock in the interrupt handler.
    if (HAL_UART_Receive_IT(huart, &rx_byte, 1) != HAL_OK || !fifo_write_byte(&fifo, byte)) {
      MarkGap();
    } else {
      arrival_ms[slot] = HAL_GetTick();
    }
  }
}

extern "C" void HAL_UART_ErrorCallback(UART_HandleTypeDef* huart) {
  if (huart == &TELEMETRY_UART_HANDLE) {
    MarkGap();
  }
}

}  // namespace task::telemetry_uart

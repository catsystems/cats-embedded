// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later
// Exercise the production transport and FIFO against the F4 HAL's observable state transitions.
#include <cassert>
#include <cstdio>

#include "target.hpp"
#include "tasks/telemetry_uart.hpp"

static USART_TypeDef port;
UART_HandleTypeDef huart1{&port};

namespace {
using namespace task::telemetry_uart;

uint32_t received_ms{};
uint32_t arrival_ms{};
bool in_interrupt = false;
bool locked = false;
bool rx_during_tx_lock = false;
bool fail_next_arm = false;
HAL_StatusTypeDef tx_result = HAL_OK;

void check_armed() {
  assert(!primask);
  assert(huart1.RxState == HAL_UART_STATE_BUSY_RX && huart1.RxXferCount == 1);
  assert((port.CR1 & USART_CR1_RXNEIE) && (port.CR3 & USART_CR3_EIE));
  assert(!(port.SR & USART_SR_ORE));
}

void stop_receive() {
  port.CR1 &= ~USART_CR1_RXNEIE;
  port.CR3 &= ~USART_CR3_EIE;
  huart1.RxState = HAL_UART_STATE_READY;
}

void receive(uint8_t value) {
  check_armed();
  *huart1.pRxBuffPtr = value;
  huart1.RxXferCount = 0;
  stop_receive();
  in_interrupt = true;
  HAL_UART_RxCpltCallback(&huart1);
  in_interrupt = false;
}

void send(HAL_StatusTypeDef result = HAL_OK) {
  tx_result = result;
  uint8_t message[18]{};
  Transmit(message, sizeof(message));
}

void expect_byte(uint8_t expected) {
  uint8_t value{};
  assert(ReadByte(value, received_ms) == ReadResult::kByte && value == expected);
}

void check_recovered() {
  check_armed();
  uint8_t value{};
  assert(ReadByte(value, received_ms) == ReadResult::kGap);
  assert(ReadByte(value, received_ms) == ReadResult::kEmpty);
  receive(0x55);
  expect_byte(0x55);
}
}  // namespace

uint32_t HAL_GetTick() {
  assert(in_interrupt);
  return arrival_ms;
}

HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef* uart, uint8_t* data, uint16_t size) {
  assert(uart == &huart1 && size == 1 && data);
  assert(in_interrupt || primask);
  if (locked || uart->RxState != HAL_UART_STATE_READY) {
    return HAL_BUSY;
  }
  if (fail_next_arm) {
    fail_next_arm = false;
    return HAL_ERROR;
  }
  uart->pRxBuffPtr = data;
  uart->RxXferCount = size;
  uart->RxState = HAL_UART_STATE_BUSY_RX;
  port.CR1 |= USART_CR1_RXNEIE;
  port.CR3 |= USART_CR3_EIE;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef* uart) {
  assert(uart == &huart1 && !in_interrupt && primask);
  stop_receive();
  uart->RxXferCount = 0;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef* uart, uint8_t* data, uint16_t size, uint32_t timeout) {
  assert(uart == &huart1 && data && (size == 18 || size == 7) && timeout == 4);
  assert(!primask && !in_interrupt);
  if (rx_during_tx_lock) {
    locked = true;
    receive(0x23);  // A concurrent RX completion cannot reacquire the HAL lock.
    locked = false;
    assert(!(port.CR1 & USART_CR1_RXNEIE));
  }
  if (tx_result == HAL_TIMEOUT) {
    stop_receive();  // UART_WaitOnFlagUntilTimeout also stops the other direction.
    port.SR |= USART_SR_ORE;
  }
  return tx_result;
}

int main() {
  using namespace task::telemetry_uart;
  uint8_t settings[7]{};
  Transmit(settings, sizeof(settings));
  assert(huart1.RxState == HAL_UART_STATE_READY);  // Configuration happens before RX starts.

  locked = true;
  StartReceive();
  locked = false;
  send();
  check_recovered();

  receive(0x42);
  send(HAL_BUSY);
  check_armed();
  expect_byte(0x42);  // Busy TX alone must leave healthy RX data intact.

  receive(0x50);
  send(HAL_TIMEOUT);
  receive(0x51);  // A fresh byte arrives after recovery but before the task sees the gap.
  uint8_t value{};
  assert(ReadByte(value, received_ms) == ReadResult::kGap);
  expect_byte(0x51);
  assert(ReadByte(value, received_ms) == ReadResult::kEmpty);

  fail_next_arm = true;
  send(HAL_TIMEOUT);
  assert(!fail_next_arm && !primask && huart1.RxState == HAL_UART_STATE_READY);
  send();  // Retry a failed task-level rearm on the very next transmission.
  check_recovered();

  rx_during_tx_lock = true;
  send();
  rx_during_tx_lock = false;
  check_recovered();

  port.CR1 &= ~USART_CR1_RXNEIE;  // HAL still believes RX is busy.
  send();
  check_recovered();
  port.CR3 &= ~USART_CR3_EIE;
  send();
  check_recovered();

  // A blocking overrun ends RX. A nonblocking error may leave it armed.
  stop_receive();
  port.SR |= USART_SR_ORE;
  in_interrupt = true;
  HAL_UART_ErrorCallback(&huart1);
  in_interrupt = false;
  send();
  check_recovered();

  receive(0x50);
  in_interrupt = true;
  HAL_UART_ErrorCallback(&huart1);
  in_interrupt = false;
  send();
  check_recovered();

  // A 41-byte burst on the bench overflowed the original FIFO. Cover two full message groups.
  for (unsigned i = 0; i < 114; ++i) {
    arrival_ms = UINT32_MAX - 50 + i;
    receive(i);
  }
  arrival_ms = 1000;
  send();
  for (unsigned i = 0; i < 114; ++i) {
    expect_byte(i);
    assert(received_ms == UINT32_MAX - 50 + i);
  }
  assert(ReadByte(value, received_ms) == ReadResult::kEmpty);

  for (unsigned i = 0; i < 129; ++i) {
    receive(i);
  }
  send();
  check_recovered();

  USART_TypeDef other_port{};
  UART_HandleTypeDef other{&other_port};
  receive(0x31);
  HAL_UART_RxCpltCallback(&other);
  HAL_UART_ErrorCallback(&other);
  send();
  expect_byte(0x31);
  assert(other_port.CR1 == 0 && other_port.CR3 == 0);

  __disable_irq();
  assert(ReadByte(value, received_ms) == ReadResult::kEmpty && primask);
  std::puts("Telemetry UART regression tests passed.");
}

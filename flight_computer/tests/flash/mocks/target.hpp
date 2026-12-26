// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <cstdint>

enum { HAL_OK, HAL_ERROR, GPIO_PIN_SET, GPIO_PIN_RESET, FLASH_CS_GPIO_Port, FLASH_CS_Pin,
       LED1_GPIO_Port, LED1_Pin, LED2_GPIO_Port, LED2_Pin };
inline int FLASH_SPI_HANDLE;
inline int ipsr = 0;
inline int __get_IPSR() { return ipsr; }
int HAL_SPI_Transmit(int*, uint8_t*, uint16_t, uint32_t);
int HAL_SPI_Receive(int*, uint8_t*, uint16_t, uint32_t);
void HAL_GPIO_WritePin(int, int, int);
inline void HAL_GPIO_TogglePin(int, int) {}
uint32_t HAL_GetTick();

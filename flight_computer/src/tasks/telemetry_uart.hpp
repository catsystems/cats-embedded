/// Copyright (C) 2026 Control and Telemetry Systems GmbH
///
/// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

#include <cstdint>

namespace task::telemetry_uart {

enum class ReadResult { kEmpty, kByte, kGap };

void StartReceive() noexcept;
void Transmit(uint8_t* data, uint16_t size) noexcept;
// A gap invalidates any partially assembled frame. kByte includes the ISR arrival time in HAL milliseconds.
[[nodiscard]] ReadResult ReadByte(uint8_t& byte, uint32_t& received_ms) noexcept;

}  // namespace task::telemetry_uart

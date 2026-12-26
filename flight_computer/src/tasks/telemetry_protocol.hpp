/// Copyright (C) 2026 Control and Telemetry Systems GmbH
///
/// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

#include <cstdint>

#include "util/gnss.hpp"

namespace task::telemetry_protocol {

// All times here use the same monotonic millisecond clock, including byte arrival in the ISR.
struct Frame {
  uint8_t op;
  uint8_t length;
  uint8_t data[16];
};

class Parser {
 public:
  // Message() is valid only after Push() returns true and before the next byte.
  [[nodiscard]] bool Push(uint8_t byte, uint32_t received_ms) noexcept;
  [[nodiscard]] const Frame& Message() const noexcept { return m_frame; }
  void Reset() noexcept { m_used = 0; }

 private:
  Frame m_frame{};
  uint32_t m_last_byte_ms{};
  uint8_t m_used{};
};

class GnssState {
 public:
  // True only for a new valid location. Satellite count and UTC update independently.
  [[nodiscard]] bool Update(const Frame& frame, uint32_t received_ms) noexcept;
  [[nodiscard]] gnss_position_t Position(uint32_t now) const noexcept;
  [[nodiscard]] gnss_time_t Time(uint32_t now) const noexcept;
  void Expire(uint32_t now) noexcept;

 private:
  gnss_data_t m_data{};
  uint32_t m_position_ms{};
  uint32_t m_time_ms{};
};

enum class Decision { kIgnore, kArm, kDisarm, kEvent };

class TestSession {
 public:
  TestSession(bool enabled, uint32_t passcode) noexcept : m_enabled{enabled}, m_passcode{passcode} {}
  [[nodiscard]] bool Enabled() const noexcept { return m_enabled; }
  [[nodiscard]] bool Armed() const noexcept { return m_armed; }
  [[nodiscard]] bool Expire(uint32_t now) noexcept;
  [[nodiscard]] Decision Receive(const Frame& frame, uint32_t received_ms, uint32_t now, uint8_t max_event) noexcept;
  void Reset() noexcept;

 private:
  const bool m_enabled;
  const uint32_t m_passcode;
  uint32_t m_last_control_ms{};
  bool m_armed{};
  bool m_event_ready{};
};

}  // namespace task::telemetry_protocol

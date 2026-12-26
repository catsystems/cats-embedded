/// Copyright (C) 2026 Control and Telemetry Systems GmbH
///
/// SPDX-License-Identifier: GPL-3.0-or-later

#include "tasks/telemetry_protocol.hpp"

#include <cmath>
#include <cstring>

#include "util/crc.hpp"
#include "util/telemetry_reg.hpp"

namespace task::telemetry_protocol {
namespace {

// A complete frame takes <2 ms at 115200 baud. Measure gaps on receipt, not at the 10 Hz task.
constexpr uint32_t kFrameGapMs = 20;
// Allow two periods of the 1 Hz UTC stream. The fix stream is normally faster.
constexpr uint32_t kGnssAgeMs = 2000;
constexpr uint32_t kTestTimeoutMs = 2000;
constexpr uint32_t kMaxControlAgeMs = 250;  // Two 100 ms service intervals plus scheduling margin.

bool ValidLength(uint8_t op, uint8_t length) noexcept {
  switch (op) {
    case CMD_RX:
      // The ground station sends 15 bytes. The radio may append a sixteenth byte.
      return length == 15 || length == 16;
    case CMD_INFO:
    case CMD_GNSS_TIME:
      return length == 3;
    case CMD_GNSS_LOC:
      return length == 12;  // Two floats and an int32 altitude.
    case CMD_GNSS_INFO:
      return length == 1;
    case CMD_TEMP_INFO:
      return length == 4;
    case CMD_VERSION_INFO:
      return length > 0 && length <= sizeof(Frame::data);
    default:
      return false;
  }
}

bool ValidVersion(const Frame& frame) noexcept {
  bool nonblank = false;
  for (uint8_t i = 0; i < frame.length; ++i) {
    if (frame.data[i] < 32 || frame.data[i] > 126) {
      return false;
    }
    nonblank |= frame.data[i] != ' ';
  }
  return nonblank;
}

}  // namespace

bool Parser::Push(uint8_t byte, uint32_t received_ms) noexcept {
  static_assert(sizeof(Frame) == 18);
  if (received_ms - m_last_byte_ms > kFrameGapMs) {
    Reset();
  }
  m_last_byte_ms = received_ms;
  if (m_used == 0) {
    if (byte == CMD_RX || byte == CMD_INFO || byte == CMD_GNSS_LOC || byte == CMD_GNSS_INFO || byte == CMD_GNSS_TIME ||
        byte == CMD_TEMP_INFO || byte == CMD_VERSION_INFO) {
      m_frame.op = byte;
      ++m_used;
    }
  } else if (m_used == 1) {
    if (byte > sizeof(m_frame.data)) {
      Reset();
    } else {
      // Consume the declared bytes even on an unexpected length. Payload bytes are not frame headers.
      m_frame.length = byte;
      ++m_used;
    }
  } else if (m_used < 2 + m_frame.length) {
    m_frame.data[m_used - 2] = byte;
    ++m_used;
  } else {
    const uint8_t count = m_used;
    Reset();
    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast) CRC includes the two header bytes.
    return ValidLength(m_frame.op, m_frame.length) && crc8(reinterpret_cast<const uint8_t*>(&m_frame), count) == byte &&
           (m_frame.op != CMD_VERSION_INFO || ValidVersion(m_frame));
  }
  return false;
}

bool GnssState::Update(const Frame& frame, uint32_t received_ms) noexcept {
  if (!ValidLength(frame.op, frame.length)) {
    return false;
  }
  const auto* data = frame.data;
  if (frame.op == CMD_GNSS_LOC) {
    float lat{};
    float lon{};
    static_assert(sizeof(float) == 4);
    std::memcpy(&lat, data, sizeof(lat));
    std::memcpy(&lon, data + sizeof(lat), sizeof(lon));
    if (!std::isfinite(lat) || !std::isfinite(lon) || std::fabs(lat) > 90.F || std::fabs(lon) > 180.F ||
        (lat == 0.F && lon == 0.F)) {
      return false;
    }
    m_data.position.lat = lat;
    m_data.position.lon = lon;
    m_position_ms = received_ms;
    return true;
  }
  if (frame.op == CMD_GNSS_INFO) {
    // The telemetry MCU only sends this field on change.
    m_data.position.sats = data[0];
  } else if (frame.op == CMD_GNSS_TIME && data[2] < 24 && data[1] < 60 && data[0] < 60) {
    m_data.time = {.hour = data[2], .min = data[1], .sec = data[0]};
    m_time_ms = received_ms;
  }
  return false;
}

gnss_position_t GnssState::Position(uint32_t now) const noexcept {
  return now - m_position_ms < kGnssAgeMs ? m_data.position : gnss_position_t{};
}

gnss_time_t GnssState::Time(uint32_t now) const noexcept {
  return now - m_time_ms < kGnssAgeMs ? m_data.time : gnss_time_t{};
}

void GnssState::Expire(uint32_t now) noexcept {
  // Clear stale samples permanently across tick rollover, retaining the last reported satellite count.
  if (now - m_position_ms >= kGnssAgeMs) {
    m_data.position.lat = 0.F;
    m_data.position.lon = 0.F;
  }
  m_data.time = Time(now);
}

void TestSession::Reset() noexcept {
  m_armed = false;
  m_event_ready = false;
}

bool TestSession::Expire(uint32_t now) noexcept {
  if (m_armed && now - m_last_control_ms >= kTestTimeoutMs) {
    Reset();
    return true;
  }
  return false;
}

Decision TestSession::Receive(const Frame& frame, uint32_t received_ms, uint32_t now, uint8_t max_event) noexcept {
  if (Expire(now)) {
    return Decision::kDisarm;
  }
  if (!m_enabled || frame.op != CMD_RX || !ValidLength(frame.op, frame.length) || frame.data[0] != 0x72) {
    return Decision::kIgnore;
  }

  uint32_t passcode{};
  std::memcpy(&passcode, frame.data + 1, sizeof(passcode));
  if (passcode != m_passcode) {
    return Decision::kIgnore;
  }
  const uint8_t event = frame.data[5];
  const uint8_t arm = frame.data[6];
  if (arm != 1 || now - received_ms > kMaxControlAgeMs || event > max_event) {
    Reset();
    return Decision::kDisarm;
  }
  // Require a fresh neutral command to arm and between actions. A repeated event
  // or a delayed event after disarm must not restore power or extend the lease.
  if (event == 0) {
    m_last_control_ms = received_ms;
    m_event_ready = true;
    m_armed = true;
    return Decision::kArm;
  }
  if (!m_armed || !m_event_ready) {
    return Decision::kIgnore;
  }
  m_last_control_ms = received_ms;
  m_event_ready = false;
  return Decision::kEvent;
}

}  // namespace task::telemetry_protocol

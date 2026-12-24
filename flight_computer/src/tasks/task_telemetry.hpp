/// Copyright (C) 2020, 2026 Control and Telemetry Systems GmbH
///
/// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

#include "task.hpp"
#include "task_buzzer.hpp"
#include "task_state_est.hpp"
#include "tasks/telemetry_protocol.hpp"

namespace task {

class Telemetry final : public Task<Telemetry, 1024> {
 public:
  explicit Telemetry(const StateEstimation* task_state_estimation, const Buzzer& task_buzzer) noexcept;

 private:
  [[noreturn]] void Run() noexcept override;

  struct packed_tx_msg_t {
    uint8_t state : 3;
    uint16_t timestamp : 15;
    uint8_t errors : 6;
    int32_t lat : 22;
    int32_t lon : 22;
    int32_t altitude : 17;
    int16_t velocity : 10;
    uint16_t voltage : 8;
    uint16_t pyro_continuity : 2;
    bool testing_on : 1;
    // fill up to 16 bytes
    uint8_t : 0;  // sent
    uint8_t d1;   // dummy
  } __attribute__((packed));

  void PackTxMessage(uint32_t ts, packed_tx_msg_t* tx_payload, estimation_output_t estimation_data) const noexcept;
  void ReceiveFrames() noexcept;
  void HandleTestCommand(const telemetry_protocol::Frame& frame, uint32_t received_ms) noexcept;
  void DisarmTest() noexcept;
  void SendLinkPhrase() const noexcept;
  static void SendSettings(uint8_t command, uint8_t value) noexcept;
  static void SendEnable() noexcept;
  static void SendDisable() noexcept;
  static void SendTxPayload(uint8_t* payload, uint32_t length) noexcept;
  static void RequestVersionNum() noexcept;

  const StateEstimation* m_task_state_estimation = nullptr;
  const Buzzer& m_task_buzzer;

  const bool m_radio_enabled;
  const uint32_t m_link_crc;
  telemetry_protocol::TestSession m_test_session;
  telemetry_protocol::Parser m_parser{};
  telemetry_protocol::GnssState m_gnss{};

  static constexpr float32_t k_amplifier_hot_limit{60.F};
};

}  // namespace task

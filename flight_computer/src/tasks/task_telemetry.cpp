/// Copyright (C) 2020, 2026 Control and Telemetry Systems GmbH
///
/// SPDX-License-Identifier: GPL-3.0-or-later

#include "tasks/task_telemetry.hpp"

#include <cmath>
#include <cstring>

#include "config/cats_config.hpp"
#include "config/globals.hpp"
#include "drivers/adc.hpp"
#include "tasks/task_peripherals.hpp"
#include "tasks/telemetry_uart.hpp"
#include "util/battery.hpp"
#include "util/crc.hpp"
#include "util/task_util.hpp"
#include "util/telemetry_reg.hpp"

namespace task {

namespace {
constexpr uint8_t TELE_MAX_POWER = 30;
constexpr uint32_t kDefaultPaGain = 34;

bool ValidPhrase(const char (&phrase)[kMaxConnPhraseChars + 1]) noexcept {
  const auto* end = static_cast<const char*>(std::memchr(phrase, '\0', sizeof(phrase)));
  return end != nullptr && end - phrase >= kMinConnPhraseChars;
}

uint32_t PhraseCrc(const char* phrase) noexcept {
  // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast) CRC operates on the original bytes.
  return crc32(reinterpret_cast<const uint8_t*>(phrase), std::strlen(phrase));
}

telemetry_protocol::TestSession MakeTestSession(bool radio_enabled) noexcept {
  const auto& phrase = global_cats_config.telemetry_settings.test_phrase;
  const bool enabled = test_mode_active && radio_enabled && ValidPhrase(phrase);
  return {enabled, enabled ? PhraseCrc(phrase) : 0U};
}
}  // namespace

Telemetry::Telemetry(const StateEstimation* task_state_estimation, const Buzzer& task_buzzer) noexcept
    : m_task_state_estimation{task_state_estimation},
      m_task_buzzer{task_buzzer},
      m_radio_enabled{(flight_mode_active || test_mode_active) &&
                      global_cats_config.telemetry_settings.enable_telemetry &&
                      ValidPhrase(global_cats_config.telemetry_settings.link_phrase)},
      m_link_crc{m_radio_enabled ? PhraseCrc(global_cats_config.telemetry_settings.link_phrase) : 0U},
      m_test_session{MakeTestSession(m_radio_enabled)} {}

void Telemetry::PackTxMessage(uint32_t ts, packed_tx_msg_t* tx_payload,
                              estimation_output_t estimation_data) const noexcept {
  static_assert(sizeof(packed_tx_msg_t) == 15);
  if (m_fsm_enum > INVALID) {
    tx_payload->state = m_fsm_enum;
  }

  /* If we are in testing mode, most of the tx_payload is not used.
   * Hence, use the state to inform the groundstation by setting the state
   * if the flight computer was armed or not through telemetry */
  if (m_test_session.Enabled()) {
    tx_payload->state = static_cast<uint8_t>(m_test_session.Armed());
  }

  tx_payload->timestamp = ts / 100;

  if (get_error_by_tag(CATS_ERR_NON_USER_CFG)) {
    tx_payload->errors |= 0b00'00'01U;
  }

  if (get_error_by_tag(CATS_ERR_LOG_FULL) || get_error_by_tag(CATS_ERR_STORAGE)) {
    tx_payload->errors |= 0b00'00'10U;
  }

  if (get_error_by_tag(CATS_ERR_FILTER_ACC) || get_error_by_tag(CATS_ERR_FILTER_HEIGHT)) {
    tx_payload->errors |= 0b00'01'00U;
  }

  if (get_error_by_tag(CATS_ERR_TELEMETRY_HOT)) {
    tx_payload->errors |= 0b00'10'00U;
  }

  if (get_error_by_tag(CATS_ERR_NO_PYRO)) {
    tx_payload->errors |= 0b01'00'00U;
  }

  if (get_error_by_tag(CATS_ERR_CALIB) || get_error_by_tag(CATS_ERR_EVENT)) {
    tx_payload->errors |= 0b10'00'00U;
  }

  const auto position = m_gnss.Position(HAL_GetTick());
  tx_payload->lat = static_cast<int32_t>(position.lat * 10000);
  tx_payload->lon = static_cast<int32_t>(position.lon * 10000);
  tx_payload->testing_on = m_test_session.Enabled();

  tx_payload->altitude = static_cast<int32_t>(estimation_data.height);
  tx_payload->velocity = static_cast<int16_t>(estimation_data.velocity);

  tx_payload->voltage = battery_voltage_byte();

  if (adc_get(ADC_PYRO1) > 500) {
    tx_payload->pyro_continuity |= 0b01U;
  }
  if (adc_get(ADC_PYRO2) > 500) {
    tx_payload->pyro_continuity |= 0b10U;
  }
}

void Telemetry::DisarmTest() noexcept {
  m_test_session.Reset();
  set_test_session_armed(false);
}

void Telemetry::HandleTestCommand(const telemetry_protocol::Frame& frame, uint32_t received_ms) noexcept {
  using telemetry_protocol::Decision;
  switch (m_test_session.Receive(frame, received_ms, HAL_GetTick(), EV_CUSTOM_2)) {
    case Decision::kIgnore:
      break;
    case Decision::kArm:
      set_test_session_armed(true);
      break;
    case Decision::kDisarm:
      DisarmTest();
      break;
    case Decision::kEvent:
      if (active_test_session() == 0 || trigger_event(static_cast<cats_event_e>(frame.data[5]), false) != osOK) {
        // A rejected test action must never be replayed by a repeated command.
        DisarmTest();
        add_error(CATS_ERR_EVENT);
      }
      break;
  }
}

void Telemetry::ReceiveFrames() noexcept {
  // A satellite update normally follows its location. Delay that record until the next
  // location or the end of the batch, so two fixes buffered together are both preserved.
  bool pending = false;
  uint32_t fix_ms{};
  const auto record_fix = [&]() {
    const auto position = m_gnss.Position(fix_ms);
    // The HAL clock starts earlier than the RTOS. Convert elapsed time only.
    static_assert(sysGetTickFreq() == 1000);
    const uint32_t age_ms = HAL_GetTick() - fix_ms;
    record(osKernelGetTickCount() - age_ms, GNSS_INFO, &position);
    pending = false;
  };

  while (true) {
    uint8_t ch{};
    uint32_t received_ms{};
    const auto result = telemetry_uart::ReadByte(ch, received_ms);
    if (result == telemetry_uart::ReadResult::kEmpty) {
      break;
    }
    if (result == telemetry_uart::ReadResult::kGap) {
      m_parser.Reset();
      if (m_test_session.Armed()) {
        DisarmTest();
      }
      continue;
    }
    if (!m_parser.Push(ch, received_ms)) {
      continue;
    }
    const auto& frame = m_parser.Message();
    if (frame.op == CMD_RX) {
      HandleTestCommand(frame, received_ms);
    } else if (frame.op == CMD_TEMP_INFO) {
      float temperature{};
      std::memcpy(&temperature, frame.data, sizeof(temperature));
      if (std::isfinite(temperature) && temperature > k_amplifier_hot_limit) {
        add_error(CATS_ERR_TELEMETRY_HOT);
      }
    } else if (frame.op == CMD_VERSION_INFO) {
      static_assert(sizeof(telemetry_code_version) > sizeof(frame.data));
      std::memcpy(telemetry_code_version, frame.data, frame.length);
      telemetry_code_version[frame.length] = '\0';
    } else {
      if (pending && frame.op == CMD_GNSS_LOC) {
        record_fix();
      }
      if (m_gnss.Update(frame, received_ms)) {
        pending = true;
        fix_ms = received_ms;
      }
    }
  }
  if (pending) {
    record_fix();
  }
}

[[noreturn]] void Telemetry::Run() noexcept {
  /* Give the telemetry hardware some time to initialize */
  osDelay(5000);

  /* Configure the telemetry MCU */
  SendSettings(CMD_DIRECTION, TX);
  osDelay(100);
  SendSettings(CMD_POWER_LEVEL, global_cats_config.telemetry_settings.power_level);
  osDelay(100);

  /* if we are in the testing mode, set the receiver to bidirectional mode */
  if (m_test_session.Enabled()) {
    SendSettings(CMD_MODE, BIDIRECTIONAL);
  } else {
    SendSettings(CMD_MODE, UNIDIRECTIONAL);
  }

  osDelay(100);

  /* Only start the telemetry when a link phrase is set and if the telemetry is enabled. */
  if (m_radio_enabled) {
    SendLinkPhrase();
    osDelay(100);
    SendEnable();
  } else {
    SendDisable();
  }

  /* Start the interrupt request for the UART */
  telemetry_uart::StartReceive();

  uint32_t tick_count = osKernelGetTickCount();
  constexpr uint32_t tick_update = sysGetTickFreq() / TELEMETRY_SAMPLING_FREQ;
  while (true) {
    const uint32_t now = HAL_GetTick();
    if (m_test_session.Expire(now)) {
      DisarmTest();
    }
    m_gnss.Expire(now);
    /* Get new FSM enum */
    bool fsm_updated = GetNewFsmEnum();
    packed_tx_msg_t tx_payload = {};
    estimation_output_t estimation_output = {};
    if (m_task_state_estimation != nullptr) {
      estimation_output = m_task_state_estimation->GetEstimationOutput();
    }

    if (test_mode_active) {
      if (!m_test_session.Armed()) {
        m_task_buzzer.Beep(Buzzer::BeepCode::kTesting);
      } else {
        m_task_buzzer.Beep(Buzzer::BeepCode::kTestingArmed);
      }
    }

    PackTxMessage(tick_count, &tx_payload, estimation_output);

    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast)
    SendTxPayload(reinterpret_cast<uint8_t*>(&tx_payload), sizeof(packed_tx_msg_t));

    ReceiveFrames();

    if (fsm_updated && (m_fsm_enum == THRUSTING)) {
      // The existing log uses all zeroes for unavailable UTC.
      global_flight_stats.liftoff_time = m_gnss.Time(HAL_GetTick());
    }

    /* Go to high power mode if adaptive power is enabled */
    if (global_cats_config.telemetry_settings.adaptive_power == ON) {
      if (fsm_updated && (m_fsm_enum == THRUSTING)) {
        SendSettings(CMD_POWER_LEVEL, TELE_MAX_POWER);
        // Send PA gain to update power level; 34 is already the default value on telemetry chip
        // NOTE: This line has to stay here forever as telemetry code can't be updated for all boards
        SendSettings(CMD_PA_GAIN, kDefaultPaGain);
      }
      if (fsm_updated && (m_fsm_enum == TOUCHDOWN)) {
        SendSettings(CMD_POWER_LEVEL, global_cats_config.telemetry_settings.power_level);
        // Send PA gain to update power level; 34 is already the default value on telemetry chip
        // NOTE: This line has to stay here forever as telemetry code can't be updated for all boards
        SendSettings(CMD_PA_GAIN, kDefaultPaGain);
      }
    }

    RequestVersionNum();

    tick_count += tick_update;
    osDelayUntil(tick_count);
  }
}

void Telemetry::SendLinkPhrase() const noexcept {
  uint8_t out[7];  // 1 OP + 1 LEN + 4 DATA + 1 CRC
  out[0] = CMD_LINK_PHRASE;
  out[1] = 4;
  std::memcpy(&out[2], &m_link_crc, sizeof(m_link_crc));
  out[6] = crc8(out, 6);

  telemetry_uart::Transmit(out, 7);
}

void Telemetry::SendSettings(uint8_t command, uint8_t value) noexcept {
  uint8_t out[4];  // 1 OP + 1 LEN + 1 DATA + 1 CRC
  out[0] = command;
  out[1] = 1;
  out[2] = value;
  out[3] = crc8(out, 3);

  telemetry_uart::Transmit(out, 4);
}

void Telemetry::RequestVersionNum() noexcept {
  /* Return if the code version was fetched */
  if (strlen(telemetry_code_version) > 0) {
    return;
  }
  uint8_t out[3];  // 1 OP + 1 LEN + 1 CRC
  out[0] = CMD_VERSION_INFO;
  out[1] = 0;
  out[2] = crc8(out, 2);

  telemetry_uart::Transmit(out, 3);
}

void Telemetry::SendEnable() noexcept {
  uint8_t out[3];  // 1 OP + 1 LEN + 1 CRC
  out[0] = CMD_ENABLE;
  out[1] = 0;
  out[2] = crc8(out, 2);

  telemetry_uart::Transmit(out, 3);
}

void Telemetry::SendDisable() noexcept {
  uint8_t out[3];  // 1 OP + 1 LEN + 1 CRC
  out[0] = CMD_DISABLE;
  out[1] = 0;
  out[2] = crc8(out, 2);

  telemetry_uart::Transmit(out, 3);
}

void Telemetry::SendTxPayload(uint8_t* payload, uint32_t length) noexcept {
  uint8_t out[18];  // 1 OP + 1 LEN + 15 DATA + 1 CRC
  out[0] = CMD_TX;
  out[1] = static_cast<uint8_t>(length);
  memcpy(&out[2], payload, length);
  out[length + 2] = crc8(out, length + 2);
  telemetry_uart::Transmit(out, static_cast<uint16_t>(length + 3));
}

}  // namespace task

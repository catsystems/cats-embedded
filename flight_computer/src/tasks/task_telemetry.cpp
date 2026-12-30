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
#include "util/gnss.hpp"
#include "util/log.h"
#include "util/task_util.hpp"
#include "util/telemetry_reg.hpp"

namespace task {

enum state_e {
  STATE_OP,
  STATE_LEN,
  STATE_DATA,
  STATE_CRC,
};

constexpr uint8_t INDEX_OP = 0;
constexpr uint8_t INDEX_LEN = 1;
constexpr uint8_t TELE_MAX_POWER = 30;
static constexpr uint32_t kDefaultPaGain = 34;

namespace {
constexpr uint32_t kGnssTimeoutMs = 2000;
constexpr uint32_t kTestingTimeoutMs = 2000;
// A full frame takes less than 2 ms at 115200 baud. Discard fragments across longer pauses.
constexpr uint32_t kFrameGapMs = 20;

uint32_t SecondsOfDay(gnss_time_t utc) noexcept { return utc.hour * 3600U + utc.min * 60U + utc.sec; }

void UpdateUtc(gnss_data_t& gnss, gnss_time_t utc, uint32_t received_ms) noexcept {
  // The radio sends whole seconds separately from the faster position stream.
  constexpr uint32_t kDay = 86400;
  if (gnss.time_seen) {
    const uint32_t second = SecondsOfDay(utc);
    const uint32_t delta = (second + kDay - SecondsOfDay(gnss.time)) % kDay;
    if (delta == 0) {
      gnss.resync_second = UINT32_MAX;
      return;
    }
    // Accept midnight rollover. A backward clock correction needs two consecutive seconds after expiry.
    if (delta >= kDay / 2) {
      if (gnss.time_current && received_ms - gnss.time_received_ms < kGnssTimeoutMs) {
        return;
      }
      if (second != gnss.resync_second || received_ms - gnss.resync_received_ms >= kGnssTimeoutMs) {
        gnss.resync_second = (second + 1) % kDay;
        gnss.resync_received_ms = received_ms;
        return;
      }
    }
  }
  gnss.resync_second = UINT32_MAX;
  gnss.time = utc;
  gnss.time_received_ms = received_ms;
  gnss.time_seen = true;
  gnss.time_current = true;
  log_info("[GNSS time]: %02hu:%02hu:%02hu UTC", utc.hour, utc.min, utc.sec);
}

void ExpireGnss(gnss_data_t& gnss, uint32_t now_ms) noexcept {
  if (now_ms - gnss.resync_received_ms >= kGnssTimeoutMs) {
    gnss.resync_second = UINT32_MAX;
  }
  if (now_ms - gnss.time_received_ms >= kGnssTimeoutMs) {
    gnss.time_current = false;
  }
  // Clear the fix permanently so neither a new UTC nor tick rollover can revive it.
  if (!gnss.time_current || now_ms - gnss.position_received_ms >= kGnssTimeoutMs) {
    gnss.position.lat = 0.F;
    gnss.position.lon = 0.F;
  }
}
}  // namespace

void Telemetry::PackTxMessage(uint32_t ts, gnss_data_t* gnss, packed_tx_msg_t* tx_payload,
                              estimation_output_t estimation_data) const noexcept {
  static_assert(sizeof(packed_tx_msg_t) == 15);
  if (m_fsm_enum > INVALID) {
    tx_payload->state = m_fsm_enum;
  }

  /* If we are in testing mode, most of the tx_payload is not used.
   * Hence, use the state to inform the groundstation by setting the state
   * if the flight computer was armed or not through telemetry */
  if (m_testing_enabled) {
    tx_payload->state = static_cast<uint8_t>(m_testing_armed);
  }

  tx_payload->timestamp = ts / 100;

  if (get_error_by_tag(CATS_ERR_NON_USER_CFG)) {
    tx_payload->errors |= 0b00'00'01U;
  }

  if (get_error_by_tag(CATS_ERR_LOG_FULL)) {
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

  if (get_error_by_tag(CATS_ERR_CALIB)) {
    tx_payload->errors |= 0b10'00'00U;
  }

  tx_payload->lat = static_cast<int32_t>(gnss->position.lat * 10000);
  tx_payload->lon = static_cast<int32_t>(gnss->position.lon * 10000);
  tx_payload->testing_on = m_testing_enabled;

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

void Telemetry::ExpireTesting(uint32_t now_ms) noexcept {
  if (m_testing_armed && now_ms - m_test_command_ms >= kTestingTimeoutMs) {
    HAL_GPIO_WritePin(PYRO_EN_GPIO_Port, PYRO_EN_Pin, GPIO_PIN_RESET);
    m_testing_armed = false;
    m_event_reset = false;
  }
}

void Telemetry::ParseRxMessage(const packed_rx_msg_t* rx_payload, uint32_t received_ms) noexcept {
  /* Check if Correct Header */
  if (rx_payload->header != RX_PACKET_HEADER) {
    return;
  }

  /* Check if the test phrase matches */
  if (rx_payload->passcode != m_test_phrase_crc || rx_payload->enable_testing_telemetry > 1 ||
      rx_payload->event > EV_CUSTOM_2) {
    return;
  }

  // A queued command must not extend an expired session. Always honor a valid disarm.
  const uint32_t now_ms = HAL_GetTick();
  ExpireTesting(now_ms);
  if (rx_payload->enable_testing_telemetry != 0 &&
      (now_ms - received_ms >= kTestingTimeoutMs || (rx_payload->event != 0 && !m_testing_armed))) {
    return;
  }

  /* If the testing is armed, arm pyros */
  if (rx_payload->enable_testing_telemetry != 0) {
    m_test_command_ms = received_ms;
    HAL_GPIO_WritePin(PYRO_EN_GPIO_Port, PYRO_EN_Pin, GPIO_PIN_SET);
    m_testing_armed = true;
  } else {
    HAL_GPIO_WritePin(PYRO_EN_GPIO_Port, PYRO_EN_Pin, GPIO_PIN_RESET);
    m_testing_armed = false;
  }

  /* Check if we received a zero; if we do, a new event can be triggered */
  if (rx_payload->event == 0) {
    m_event_reset = m_testing_armed;
  }

  /* Add event to eventqueue if its a valid event, if the flight computer is armed and if the last triggered event was
   * cleared by the groundstation */
  if ((rx_payload->event > EV_CALIBRATE) && m_testing_armed && m_event_reset) {
    trigger_event(static_cast<cats_event_e>(rx_payload->event), false);
    /* Event thrown, set boolean to false and wait until groundstation clears the event again before triggering new
     * events */
    m_event_reset = false;
  }
}

// NOLINTNEXTLINE(readability-function-cognitive-complexity)
[[noreturn]] void Telemetry::Run() noexcept {
  /* Give the telemetry hardware some time to initialize */
  osDelay(5000);

  // Only accept test commands in the mode selected at boot, with a configured test phrase.
  const auto& settings = global_cats_config.telemetry_settings;
  const bool link_enabled = settings.enable_telemetry && settings.link_phrase[0] != '\0' &&
                            memchr(settings.link_phrase, '\0', sizeof(settings.link_phrase)) != nullptr;
  const auto& test_phrase = settings.test_phrase;
  m_accept_test_commands = m_testing_enabled && link_enabled &&
                           memchr(test_phrase, '\0', sizeof(test_phrase)) != nullptr &&
                           strlen(test_phrase) >= kMinConnPhraseChars;
  if (m_accept_test_commands) {
    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast)
    m_test_phrase_crc = crc32(reinterpret_cast<const uint8_t*>(test_phrase), strlen(test_phrase));
  }

  /* Configure the telemetry MCU */
  SendSettings(CMD_DIRECTION, TX);
  osDelay(100);
  SendSettings(CMD_POWER_LEVEL, global_cats_config.telemetry_settings.power_level);
  osDelay(100);

  /* Use bidirectional mode only when test commands are allowed. */
  if (m_accept_test_commands) {
    SendSettings(CMD_MODE, BIDIRECTIONAL);
  } else {
    SendSettings(CMD_MODE, UNIDIRECTIONAL);
  }

  osDelay(100);

  /* Only start the telemetry when a link phrase is set and if the telemetry is enabled. */
  if (link_enabled) {
    SendLinkPhrase(strlen(settings.link_phrase));
    osDelay(100);
    SendEnable();
  } else {
    SendDisable();
  }

  /* Start the interrupt request for the UART */
  telemetry_uart::StartReceive();

  uint8_t uart_buffer[20];
  uint32_t uart_index = 0;
  state_e state = STATE_OP;
  bool valid_op = false;
  uint32_t last_byte_ms = 0;

  gnss_data_t gnss_data = {};
  bool gnss_position_received = false;

  uint32_t tick_count = osKernelGetTickCount();
  constexpr uint32_t tick_update = sysGetTickFreq() / TELEMETRY_SAMPLING_FREQ;
  while (true) {
    /* Get new FSM enum */
    bool fsm_updated = GetNewFsmEnum();
    packed_tx_msg_t tx_payload = {};
    estimation_output_t estimation_output = {};
    if (m_task_state_estimation != nullptr) {
      estimation_output = m_task_state_estimation->GetEstimationOutput();
    }

    if (m_testing_enabled) {
      ExpireTesting(HAL_GetTick());
      if (!m_testing_armed) {
        m_task_buzzer.Beep(Buzzer::BeepCode::kTesting);
      } else {
        m_task_buzzer.Beep(Buzzer::BeepCode::kTestingArmed);
      }
    }

    // Discard a partial frame if reception was interrupted. Never splice bytes across a gap.
    while (true) {
      uint8_t ch{0};
      uint32_t received_ms{};
      const auto result = telemetry_uart::ReadByte(ch, received_ms);
      if (result == telemetry_uart::ReadResult::kEmpty) {
        break;
      }
      if (result == telemetry_uart::ReadResult::kGap || received_ms - last_byte_ms > kFrameGapMs) {
        uart_index = 0;
        state = STATE_OP;
      }
      if (result == telemetry_uart::ReadResult::kGap) {
        continue;
      }
      last_byte_ms = received_ms;
      switch (state) {
        case STATE_OP:
          valid_op = CheckValidOpCode(ch);
          if (valid_op) {
            uart_buffer[INDEX_OP] = ch;
            state = STATE_LEN;
          }
          break;
        case STATE_LEN:
          if (ch <= 16) {
            uart_buffer[INDEX_LEN] = ch;
            if (ch > 0) {
              state = STATE_DATA;
            } else {
              state = STATE_CRC;
            }
          } else {
            state = STATE_OP;
          }
          break;
        case STATE_DATA:
          if ((uart_buffer[1] - uart_index) > 0) {
            uart_buffer[uart_index + 2] = ch;
            uart_index++;
          }
          if ((uart_buffer[INDEX_LEN] - uart_index) == 0) {
            state = STATE_CRC;
          }
          break;
        case STATE_CRC: {
          const uint8_t crc = crc8(uart_buffer, uart_index + 2);
          if (crc == ch) {
            // Preserve each fix in a burst, including satellite updates following that fix.
            if (gnss_position_received && uart_buffer[INDEX_OP] == CMD_GNSS_LOC) {
              record(tick_count, GNSS_INFO, &gnss_data.position);
              gnss_position_received = false;
            }
            gnss_position_received |=
                Parse(uart_buffer[INDEX_OP], &uart_buffer[2], uart_buffer[INDEX_LEN], &gnss_data, received_ms);
          }
          uart_index = 0;
          state = STATE_OP;
        } break;
        default:
          break;
      }
    }

    /* Log GNSS data if we received it in this iteration. */
    if (gnss_position_received) {
      record(tick_count, GNSS_INFO, &(gnss_data.position));
      gnss_position_received = false;
    }

    // Drain RX before checking freshness so an update already in the FIFO counts on this send.
    ExpireGnss(gnss_data, HAL_GetTick());
    PackTxMessage(tick_count, &gnss_data, &tx_payload, estimation_output);

    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast)
    SendTxPayload(reinterpret_cast<uint8_t*>(&tx_payload), sizeof(packed_tx_msg_t));

    /* Log GNSS time when changing to THRUSTING. */
    if (fsm_updated && (m_fsm_enum == THRUSTING)) {
      /* The log uses zero for unavailable UTC. */
      const auto utc = gnss_data.time_current ? gnss_data.time : gnss_time_t{};
      log_info("Logging GNSS Time: %02hu:%02hu:%02hu UTC", utc.hour, utc.min, utc.sec);
      global_flight_stats.liftoff_time = utc;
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

bool Telemetry::CheckValidOpCode(uint8_t op_code) noexcept {
  /* TODO loop over all opcodes and check if it exists */
  return op_code == CMD_GNSS_INFO || op_code == CMD_GNSS_LOC || op_code == CMD_RX || op_code == CMD_INFO ||
         op_code == CMD_GNSS_TIME || op_code == CMD_TEMP_INFO || op_code == CMD_VERSION_INFO;
}

/**
 * Parse telemetry message.
 *
 * @param op_code [in]
 * @param buffer [in]
 * @param length [in]
 * @param gnss [out]
 * @param received_ms [in] HAL tick when the frame's CRC byte arrived.
 * @return true only if the frame contains a valid GNSS position.
 */
bool Telemetry::Parse(uint8_t op_code, const uint8_t* buffer, uint32_t length, gnss_data_t* gnss,
                      uint32_t received_ms) noexcept {
  if (length < 1 || length > 16) {
    return false;
  }

  if (op_code == CMD_RX) {
    // The radio may append a sixteenth byte to the ground station's 15-byte command.
    static_assert(sizeof(packed_rx_msg_t) == 15);
    if (m_accept_test_commands && (length == sizeof(packed_rx_msg_t) || length == 16)) {
      packed_rx_msg_t rx_payload{};
      memcpy(&rx_payload, buffer, sizeof(rx_payload));
      ParseRxMessage(&rx_payload, received_ms);
    }
  } else if (op_code == CMD_GNSS_LOC && length == 12) {
    // Two floats followed by the altitude, which Vega does not use.
    float lat{};
    float lon{};
    memcpy(&lat, buffer, sizeof(lat));
    memcpy(&lon, buffer + sizeof(lat), sizeof(lon));
    if (!std::isfinite(lat) || !std::isfinite(lon) || std::fabs(lat) > 90.F || std::fabs(lon) > 180.F ||
        (lat == 0.F && lon == 0.F)) {
      return false;
    }
    gnss->position.lat = lat;
    gnss->position.lon = lon;
    gnss->position_received_ms = received_ms;
    log_info("[GNSS location]: LAT: %f, LON: %f", (double)gnss->position.lat, (double)gnss->position.lon);
    return true;
  } else if (op_code == CMD_GNSS_INFO && length == 1) {
    gnss->position.sats = buffer[0];
    log_info("[GNSS info]: sats: %u", gnss->position.sats);
  } else if (op_code == CMD_GNSS_TIME && length == 3 && buffer[2] < 24 && buffer[1] < 60 && buffer[0] < 60) {
    UpdateUtc(*gnss, {.hour = buffer[2], .min = buffer[1], .sec = buffer[0]}, received_ms);
  } else if (op_code == CMD_TEMP_INFO && length == sizeof(m_amplifier_temperature)) {
    memcpy(&m_amplifier_temperature, buffer, sizeof(m_amplifier_temperature));
    if (m_amplifier_temperature > k_amplifier_hot_limit) {
      add_error(CATS_ERR_TELEMETRY_HOT);
    }
  } else if (op_code == CMD_VERSION_INFO && length < sizeof(telemetry_code_version)) {
    memcpy(telemetry_code_version, buffer, length);
    telemetry_code_version[length] = '\0';
  }

  return false;
}

void Telemetry::SendLinkPhrase(uint32_t length) noexcept {
  const char* phrase = global_cats_config.telemetry_settings.link_phrase;
  // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast) char* and uint8_t* are interchangeable
  uint32_t uplink_phrase_crc = crc32(reinterpret_cast<const uint8_t*>(phrase), length);
  uint8_t out[7];  // 1 OP + 1 LEN + 4 DATA + 1 CRC
  out[0] = CMD_LINK_PHRASE;
  out[1] = 4;
  memcpy(&out[2], &uplink_phrase_crc, 4);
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

// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later

#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <string_view>
#include <vector>

using float32_t = float;
#include "tasks/telemetry_uart.hpp"
#include "util/crc.hpp"
#include "util/gnss.hpp"
#include "util/telemetry_reg.hpp"

constexpr int kMinConnPhraseChars = 4;
enum { INVALID, THRUSTING, TOUCHDOWN, ON, ADC_PYRO1, ADC_PYRO2, GNSS_INFO, PYRO_EN_GPIO_Port, PYRO_EN_Pin };
enum { GPIO_PIN_RESET, GPIO_PIN_SET };
enum cats_event_e { EV_CALIBRATE, EV_CUSTOM_2 = 8 };
struct {
  bool enable_testing_mode{};
  struct {
    char test_phrase[12]{};
    char link_phrase[12]{"link"};
    bool enable_telemetry{true};
    uint8_t power_level{}, adaptive_power{};
  } telemetry_settings;
} global_cats_config;
struct {
  gnss_time_t liftoff_time{};
} global_flight_stats;
char telemetry_code_version[20]{};
struct estimation_output_t {
  float height{}, velocity{};
};
namespace task {
template <typename T, int Size>
struct Task {
  virtual void Run() noexcept = 0;
  void Start() { Run(); }
  int m_fsm_enum = THRUSTING;
  bool GetNewFsmEnum() { return true; }
};
struct StateEstimation {
  estimation_output_t GetEstimationOutput() const { return {}; }
};
struct Buzzer {
  enum class BeepCode { kTesting, kTestingArmed };
  void Beep(BeepCode) const {}
};
}  // namespace task

#define log_info(...)         ((void)0)
#define get_error_by_tag(tag) false
constexpr int CATS_ERR_TELEMETRY_HOT = 1;
constexpr int TELEMETRY_SAMPLING_FREQ = 10;
constexpr int sysGetTickFreq() { return 1000; }
struct Cycle {
  uint32_t ms;
  bool expect_fix;
  uint32_t queued_ms{};
  bool expect_armed{};
  unsigned expect_events{};
  std::vector<uint8_t> input{};
};
std::vector<Cycle> cycles{{0, false}};
size_t cycle{}, offset{}, sent{};
uint32_t HAL_GetTick() { return UINT32_MAX - 1000 + cycles[cycle].ms; }
int battery_voltage_byte() { return 0; }
int adc_get(int) { return 0; }
uint32_t osKernelGetTickCount() { return 5300 + cycles[cycle].ms; }
void osDelay(uint32_t) {}
void osDelayUntil(uint32_t);

unsigned power_ons{}, events{}, hot{};
bool enabled{};
void add_error(int) { ++hot; }
void HAL_GPIO_WritePin(int, int, int level) {
  power_ons += level;
  enabled = level == GPIO_PIN_SET;
}
void trigger_event(cats_event_e event, bool unique) {
  assert(event == EV_CUSTOM_2 && !unique);
  ++events;
}
std::vector<gnss_position_t> fixes;
void record(uint32_t ts, int type, const void* value) {
  assert(ts == 5300 + 100 * cycle && type == GNSS_INFO);
  fixes.push_back(*static_cast<const gnss_position_t*>(value));
}

#include "tasks/task_telemetry.cpp"

namespace task::telemetry_uart {
void StartReceive() noexcept {}
void Transmit(uint8_t* bytes, uint16_t size) noexcept {
  if (bytes[0] != CMD_TX) return;
  ++sent;
  assert(size == 18 && bytes[1] == 15 && crc8(bytes, 17) == bytes[17]);
  if (global_cats_config.enable_testing_mode && cycles.size() > 1) {
    const auto& step = cycles[cycle];
    assert(enabled == step.expect_armed && events == step.expect_events);
    assert((bytes[2] & 7U) == step.expect_armed);
  }
  // Two 22-bit coordinates follow the 2-byte UART header and the first 24 payload bits.
  uint64_t coords{};
  std::memcpy(&coords, bytes + 5, 6);
  const uint64_t fix = cycles.size() > 1 ? 480000 | (10000ULL << 22) : (uint64_t(-30000) & 0x3fffff) << 22;
  assert((coords & ((1ULL << 44) - 1)) == (cycles[cycle].expect_fix ? fix : 0));
}
ReadResult ReadByte(uint8_t& byte, uint32_t& received_ms) noexcept {
  const auto& step = cycles[cycle];
  if (offset == step.input.size()) return ReadResult::kEmpty;
  byte = step.input[offset++];
  received_ms = HAL_GetTick() - step.queued_ms;
  return ReadResult::kByte;
}
}  // namespace task::telemetry_uart

void frame(uint8_t op, const void* data, uint8_t length) {
  auto& stream = cycles.back().input;
  const auto start = stream.size();
  stream.push_back(op);
  stream.push_back(length);
  const auto* bytes = static_cast<const uint8_t*>(data);
  stream.insert(stream.end(), bytes, bytes + length);
  stream.push_back(crc8(stream.data() + start, length + 2));
}

void gnss_cycles() {
  // Exercise the real packet across HAL tick wrap.
  const float fix[]{48, 1, 0}, missing[]{0, 0, 0}, bad[]{48, NAN, 0};
  frame(CMD_GNSS_LOC, fix, 12);  // No UTC yet.
  cycles.push_back({50, true, 50});
  frame(CMD_GNSS_LOC, fix, 12);
  frame(CMD_GNSS_TIME, "\x3b\x3b\x17", 3);  // 23:59:59, received at 0 ms.
  cycles.push_back({1000, true});
  frame(CMD_GNSS_TIME, "\0\0\0", 3);  // Midnight is valid.
  frame(CMD_GNSS_INFO, "\x08", 1);
  frame(CMD_GNSS_LOC, missing, 12);
  frame(CMD_GNSS_LOC, bad, 12);
  frame(CMD_GNSS_LOC, fix, 8);
  frame(CMD_GNSS_LOC, fix, 12);
  cycles.back().input.back() ^= 1;  // Bad CRC.
  cycles.push_back({1999, true});
  cycles.push_back({2000, false});  // UTC alone cannot keep the fix alive.
  cycles.push_back({2100, true});
  frame(CMD_GNSS_LOC, fix, 12);
  frame(CMD_GNSS_TIME, "\0\0\0", 3);  // Duplicate.
  cycles.push_back({2500, true});
  frame(CMD_GNSS_TIME, "\x3b\x3b\x17", 3);  // Out of order.
  frame(CMD_GNSS_LOC, fix, 12);
  cycles.push_back({2999, true});
  cycles.push_back({3000, false});  // Positions alone cannot keep UTC alive.
  frame(CMD_GNSS_LOC, fix, 12);
  frame(CMD_GNSS_TIME, "\0\0\0", 3);
  cycles.push_back({3100, false});
  frame(CMD_GNSS_TIME, "\x02\0\0", 3);
  cycles.push_back({3200, true});  // The preceding UTC alone could not revive a suppressed fix.
  frame(CMD_GNSS_LOC, fix, 12);
  cycles.push_back({3300, true});
  cycles.push_back({5500, false, 2100});  // A delayed read cannot make a queued fix fresh.
  frame(CMD_GNSS_LOC, fix, 12);
  frame(CMD_GNSS_TIME, "\x03\0\0", 3);
  cycles.push_back({5600, false});
  frame(CMD_GNSS_TIME, "\x02\0\0", 3);  // A delayed pair cannot refresh the last accepted second.
  frame(CMD_GNSS_TIME, "\x03\0\0", 3);
  frame(CMD_GNSS_LOC, fix, 12);
  cycles.push_back({5700, false});
  frame(CMD_GNSS_TIME, "\x05\x04\x17", 3);  // Clock correction to 23:04:05.
  frame(CMD_GNSS_LOC, fix, 12);
  cycles.push_back({6700, true});
  frame(CMD_GNSS_TIME, "\x06\x04\x17", 3);
  frame(CMD_GNSS_LOC, fix, 12);
  cycles.push_back({8700, true, 20});  // A queued update counts even at the old deadline.
  frame(CMD_GNSS_TIME, "\x08\x04\x17", 3);
  frame(CMD_GNSS_LOC, fix, 12);
  cycles.push_back({10680, false});
  frame(CMD_GNSS_LOC, fix, 12);
  const auto crc = cycles.back().input.back();
  cycles.back().input.pop_back();
  cycles.push_back({10780, false});  // A late CRC cannot complete a truncated frame.
  cycles.back().input.push_back(crc);
  frame(CMD_GNSS_TIME, "\x0a\x04\x17", 3);
  cycles.push_back({10880, true});
  frame(CMD_GNSS_LOC, fix, 12);

  // Two consecutive UTC values must also arrive close together.
  cycles.push_back({13000, false});
  frame(CMD_GNSS_TIME, "\x01\x04\x17", 3);
  cycles.push_back({15000, false});
  frame(CMD_GNSS_TIME, "\x02\x04\x17", 3);
  frame(CMD_GNSS_LOC, fix, 12);
  cycles.push_back({15500, false});
  frame(CMD_GNSS_TIME, "\x0a\x04\x17", 3);  // Repeating the old time cancels the correction.
  cycles.push_back({16000, false});
  frame(CMD_GNSS_TIME, "\x03\x04\x17", 3);
  frame(CMD_GNSS_LOC, fix, 12);
  cycles.push_back({17000, true});
  frame(CMD_GNSS_TIME, "\x04\x04\x17", 3);
  frame(CMD_GNSS_LOC, fix, 12);
}

void testing_cycles(uint8_t* command) {
  command[6] = 1;
  cycles[0].queued_ms = 2200;
  frame(CMD_RX, command, 15);  // A stale neutral command cannot arm.
  cycles.push_back({100, false, 0, true});
  frame(CMD_RX, command, 15);
  for (unsigned ms = 200; ms < 2100; ms += 100) cycles.push_back({ms, false, 0, true});
  cycles.push_back({2100, false});  // Disarm at the deadline, before transmitting.
  cycles.push_back({2200, false});
  command[5] = EV_CUSTOM_2;
  frame(CMD_RX, command, 15);

  cycles.push_back({2300, false, 0, true});
  command[5] = 0;
  frame(CMD_RX, command, 15);
  cycles.push_back({4500, false});  // First cycle after a service gap.
  command[5] = EV_CUSTOM_2;
  frame(CMD_RX, command, 16);

  cycles.push_back({6000, false, 1000, true});
  command[5] = 0;
  frame(CMD_RX, command, 15);
  cycles.push_back({7000, false});  // The last command arrived at 5000 ms.
  command[5] = EV_CUSTOM_2;
  frame(CMD_RX, command, 15);
  cycles.push_back({7100, false, 0, true, 1});
  command[5] = 0;
  frame(CMD_RX, command, 15);
  command[5] = EV_CUSTOM_2;
  frame(CMD_RX, command, 15);
  cycles.push_back({7200, false, 0, false, 1});
  command[6] = 0;
  frame(CMD_RX, command, 15);
}

bool accept{};
void osDelayUntil(uint32_t) {
  assert(sent == cycle + 1);
  if (cycles.size() > 1) {
    assert(offset == cycles[cycle].input.size());
    if (cycles[cycle].ms == 10680) assert(global_flight_stats.liftoff_time.hour == 0);
    if (++cycle == cycles.size()) std::exit(0);
    offset = 0;
    return;
  }
  // End the task after draining the entire stream in one service interval.
  assert(fixes.size() == 2 && fixes[0].lat == 48 && fixes[0].sats == 8);
  assert(fixes[1].lon == -3 && fixes[1].sats == 10);
  assert(global_flight_stats.liftoff_time.hour == 12 && global_flight_stats.liftoff_time.sec == 57);
  assert(std::strcmp(telemetry_code_version, "v3") == 0);
  assert(hot == 1);
  assert(power_ons == (accept ? 3U : 0U) && events == (accept ? 1U : 0U));
  std::exit(0);
}

int main(int, char** argv) {
  const std::string_view mode = argv[1];
  if (mode == "gnss") {
    gnss_cycles();
    task::Buzzer buzzer;
    task::Telemetry(nullptr, buzzer).Start();
    return 1;
  }
  global_cats_config.enable_testing_mode = mode != "flight";
  if (mode != "empty") std::strcpy(global_cats_config.telemetry_settings.test_phrase, "test");
  if (mode == "disabled") global_cats_config.telemetry_settings.enable_telemetry = false;
  if (mode == "nolink") global_cats_config.telemetry_settings.link_phrase[0] = 0;
  accept = mode == "test";

  uint8_t command[16]{0x72};
  const uint8_t phrase[]{'t', 'e', 's', 't'};
  const uint32_t passcode = mode == "empty" ? 0 : crc32(phrase, sizeof(phrase));
  std::memcpy(command + 1, &passcode, sizeof(passcode));
  if (mode == "timing") {
    testing_cycles(command);
    task::Buzzer buzzer;
    task::Telemetry(nullptr, buzzer).Start();
    return 1;
  }

  const float a[]{48, 1, 0}, b[]{0, -3, 0}, bad[]{NAN, 2, 0};
  cycles.back().expect_fix = true;
  frame(CMD_GNSS_INFO, "\x07", 1);
  frame(CMD_GNSS_LOC, a, 12);
  frame(CMD_GNSS_INFO, "\x08", 1);
  frame(CMD_GNSS_LOC, b, 12);
  frame(CMD_GNSS_INFO, "\x0a", 1);
  frame(CMD_GNSS_LOC, a, 8);
  frame(CMD_GNSS_LOC, bad, 12);
  frame(CMD_GNSS_INFO, "\x09", 1);
  frame(CMD_GNSS_TIME, "\x39\x20\x0c", 3);
  frame(CMD_GNSS_TIME, "\x01", 1);
  frame(CMD_GNSS_TIME, "\x01\x01\x18", 3);
  frame(CMD_VERSION_INFO, "long", 4);
  frame(CMD_VERSION_INFO, "v3", 2);
  const float temperature = 70.F;
  frame(CMD_TEMP_INFO, &temperature, 4);
  frame(CMD_TEMP_INFO, &temperature, 3);

  command[15] = 0xfe;
  command[6] = 2;
  frame(CMD_RX, command, 16);  // invalid enable value
  command[6] = 1;
  for (int len = 0; len < 15; ++len) frame(CMD_RX, command, len);
  command[5] = EV_CUSTOM_2;
  frame(CMD_RX, command, 16);  // cannot arm directly with an action
  command[5] = 0;
  frame(CMD_RX, command, 15);
  command[5] = EV_CUSTOM_2;
  frame(CMD_RX, command, 16);
  frame(CMD_RX, command, 16);  // repeating a held command must not repeat the action

  task::Buzzer buzzer;
  task::Telemetry(nullptr, buzzer).Start();
}

// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later
// Compile the actual consumer including the prefill, EOF and loss paths.
#include <algorithm>
#include <cassert>
#include <cstdint>
#include <cstdlib>
struct Clock {
  uint32_t CYCCNT;
};
Clock clock_register{};
auto* DWT = &clock_register;
extern "C" {
uint32_t SystemCoreClock = 96000000;
}
void __DMB() {}
void __NOP() { std::abort(); }
#include "cmsis_os.h"
#include "flash/lfs_custom.hpp"
#include "replay.cpp"

uint32_t bench_frame_limit() { return replay::kMaxSamples; }
cats_config_t global_cats_config{};
volatile recorder_status_e global_recorder_status = REC_OFF;
flight_stats_t global_flight_stats{};
uint32_t commands{}, markers{};
osMessageQueueId_t rec_queue = &markers;
osMessageQueueId_t rec_cmd_queue = &commands;
int32_t osKernelLock() { return 0; }
int32_t osKernelUnlock() { return 1; }
osStatus_t osMessageQueuePut(osMessageQueueId_t queue, const void* data, uint8_t, uint32_t) {
  if (queue == rec_queue) {
    assert(static_cast<const rec_elem_t*>(data)->rec_type == REC_STOP_MARKER);
    ++markers;
  } else {
    assert(queue == rec_cmd_queue);
    assert(*static_cast<const rec_cmd_type_e*>(data) == (commands ? REC_CMD_STOP : REC_CMD_WRITE));
    ++commands;
  }
  return osOK;
}
uint32_t frames{}, stops{};
void cats_trace_mark(uint8_t kind, uint8_t subject, uint32_t value) {
  if (kind == CATS_TRACE_SAMPLE) assert(value == frames++);
  if (kind == CATS_TRACE_LIFECYCLE && subject == CATS_LIFE_STOP) ++stops;
}
osStatus_t osDelay(uint32_t) { std::abort(); }

int main() {
  using namespace replay;
  auto& box = g_vega_replay;
  assert(!set_recorder_state(REC_WRITE_TO_FLASH) && commands == 0);
  box.total = 1001;
  box.published = kCapacity;
  bench_wait_for_input();
  assert(set_recorder_state(REC_WRITE_TO_FLASH) && commands == 1);
  assert(box.magic == kMagic && box.state == Running && box.stride == 24);
  assert(box.capacity == kCapacity && box.build_id == CATS_TRACE_BUILD_ID);
  imu_data_t imu{};
  baro_data_t baro{};
  const auto sample = [&] { return bench_sample(imu, baro); };
  for (uint32_t i = 0; i < box.total; ++i) {
    auto& slot = box.slots[i % kCapacity];
    slot.ax = i;
    slot.gz = -static_cast<int16_t>(i);
    slot.pressure = 99000 + i;
    slot.temperature = 113 + i;
    slot.valid = (i == 0 || i == 512) ? 0 : i == 255 ? 1 : i == 256 ? 2 : 3;
    box.published = std::min(i + kCapacity, uint32_t{box.total});
    assert(sample() && box.consumed == i + 1);
    // Missing channels start at zero and hold independently, including across a ring wrap.
    const int expected_imu = i == 256 || i == 512 ? i - 1 : i;
    const int expected_baro = i == 255 || i == 512 ? i - 1 : i;
    assert(imu.acc.x == expected_imu && imu.gyro.z == -expected_imu);
    assert(baro.pressure == (i ? 99000 + expected_baro : 0));
    assert(baro.temperature == (i ? 113 + expected_baro : 0));
  }
  assert(box.crc32 == 0x6803aee4U);  // independently computed with zlib.crc32
  assert(box.state == Complete && frames == box.total);
  assert(!set_recorder_state(REC_WRITE_TO_FLASH) && commands == 1);
  assert(!sample() && !sample());
  assert(stops == 1 && global_recorder_status == REC_OFF && commands == 2 && markers == 1);
  // Each failure is terminal even if the producer later catches up.
  box.state = Running;
  box.total = 2000;
  assert(!sample() && box.state == Underrun);
  assert(!bench_recording_allowed());
  box.published = 1010;
  assert(!sample() && box.state == Underrun);
  box.state = Running;
  box.published = 1500;
  assert(!sample() && box.state == Malformed);
  assert(!bench_recording_allowed());
  box.state = Running;
  box.published = 1002;
  box.slots[1001 % kCapacity].valid = 7;
  assert(!sample() && box.state == Malformed && box.consumed == 1001);
  assert(imu.acc.x == 1000 && baro.pressure == 100000);
}

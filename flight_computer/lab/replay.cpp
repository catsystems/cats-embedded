// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later
#include "replay.hpp"
#include <atomic>
#include "bench.hpp"
#include "config/cats_config.hpp"
#include "config/globals.hpp"
#include "lfs_util.h"
#include "profile.hpp"
#include "storage.hpp"
#include "trace.h"

extern "C" {
volatile replay::Mailbox g_vega_replay;
}

namespace {
// Give the last published sample one full period to traverse the pipeline.
std::atomic_bool ended{};
void change_state(replay::State state) {
  CATS_MARK(CATS_TRACE_REPLAY_STATE, state, g_vega_replay.consumed);
  __DMB();
  g_vega_replay.state = state;
}
}  // namespace

// Tasks and their descriptors exist, but the scheduler has not started.
// No host scheduling or USB activity can delay individual sensor conversions.
void bench_wait_for_input() {
  auto& box = g_vega_replay;
  box.build_id = CATS_TRACE_BUILD_ID;
  box.stride = sizeof(replay::Sample);
  box.capacity = replay::kCapacity;
  box.frame_limit = bench_frame_limit();
  __DMB();
  box.magic = replay::kMagic;
  // Keep the 32-bit cycle clock unambiguous during long setup waits.
  uint32_t last = DWT->CYCCNT;
  while (box.total == 0) {  // host writes total last, after prefill and verification
    if (DWT->CYCCNT - last >= SystemCoreClock * 5U) {
      CATS_MARK(CATS_TRACE_REPLAY_STATE, replay::Waiting, 0);
      last = DWT->CYCCNT;
    }
  }
  __DMB();
  if (box.total > box.frame_limit || box.total > replay::kMaxSamples || box.published > box.total ||
      box.published != (box.total < replay::kCapacity ? box.total : replay::kCapacity)) {
    change_state(replay::Malformed);
    for (;;) __NOP();
  }
  change_state(replay::Running);
  bench_profile::mark(global_cats_config);
}

bool bench_recording_allowed() { return g_vega_replay.state == replay::Running; }

// Do not infer additional phases from a held last sample. Keep the event
// worker, recorder and UART alive so that already admitted work can drain.
void bench_check_end() {
  while (ended.load()) osDelay(1000);
}

bool bench_sample(imu_data_t& imu, baro_data_t& baro) {
  if (g_vega_replay.state != replay::Running) {
    if (!ended.exchange(true)) CATS_MARK(CATS_TRACE_LIFECYCLE, CATS_LIFE_CONTROL_STOPPED, g_vega_replay.consumed);
    // Truncated logs, a lost probe or a missed touchdown must not let the
    // recorder fill the volume indefinitely. Label every synthetic stop.
    if (global_recorder_status == REC_WRITE_TO_FLASH) {
      const bool accepted = set_recorder_state(REC_OFF);
      CATS_MARK(CATS_TRACE_LIFECYCLE, CATS_LIFE_STOP, accepted);
    }
    return false;
  }
  replay::Sample s{};
  auto state = replay::take(g_vega_replay, s, [] { __DMB(); });
  if (state == replay::Running || state == replay::Complete) {
    // The two sensor slots start at zero. Missing channels retain their last replay value.
    if (s.valid & 1U) imu = {{s.ax, s.ay, s.az}, {s.gx, s.gy, s.gz}};
    if (s.valid & 2U) baro = {s.pressure, s.temperature};
    // Standard reflected CRC-32 over the actual consumed sample bytes.
    g_vega_replay.crc32 = ~lfs_crc(~g_vega_replay.crc32, &s, sizeof(s));
    CATS_MARK(CATS_TRACE_SAMPLE, s.valid, g_vega_replay.consumed - 1);
    if (state == replay::Complete) CATS_MARK(CATS_TRACE_LIFECYCLE, CATS_LIFE_INPUT_CRC, g_vega_replay.crc32);
  }
  if (state != replay::Running) change_state(state);
  return state == replay::Running || state == replay::Complete;
}

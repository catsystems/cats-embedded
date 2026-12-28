// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <cstdint>

// One SWD producer, one MCU consumer. Only the producer writes total, published
// and unconsumed slots. Never reuse a slot until the MCU advances consumed.
namespace replay {
struct Sample {
  int16_t ax, ay, az, gx, gy, gz;
  int32_t pressure, temperature;
  uint32_t valid;
};
static_assert(sizeof(Sample) == 24);

enum State : uint32_t { Waiting, Running, Complete, Underrun, Malformed };
constexpr uint32_t kCapacity = 256;
constexpr uint32_t kMagic = 0x31524756;   // VGR1
constexpr uint32_t kMaxSamples = 360000;  // one hour

struct Mailbox {
  uint32_t magic, build_id, stride, capacity;
  uint32_t total, published, consumed;
  State state;
  uint32_t frame_limit, crc32;
  Sample slots[kCapacity];
};
static_assert(sizeof(Mailbox) == 40 + kCapacity * sizeof(Sample));

// The acquire/release barriers bracket the copy, including the final slot.
template <class Barrier>
State take(volatile Mailbox& box, Sample& out, Barrier barrier) {
  if (box.state != Running) return box.state;
  const uint32_t i = box.consumed;
  const uint32_t end = box.published;
  barrier();
  if (end == i) return Underrun;
  if (end < i || end - i > kCapacity || end > box.total || box.total > kMaxSamples) return Malformed;
  const auto& s = box.slots[i % kCapacity];
  out = {s.ax, s.ay, s.az, s.gx, s.gy, s.gz, s.pressure, s.temperature, s.valid};
  if (out.valid > 3) return Malformed;
  barrier();
  box.consumed = i + 1;
  return i + 1 == box.total ? Complete : Running;
}
}  // namespace replay

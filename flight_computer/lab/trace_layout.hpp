/// Copyright (C) 2026 Control and Telemetry Systems GmbH
///
/// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

#include <cstddef>
#include <cstdint>

// Observatory ABI 1. Only the producer and its layout tests need these types.
namespace trace {
inline constexpr uint32_t kCapacity = 512;
inline constexpr uint32_t kMaxTasks = 32;

struct Record {
  uint32_t cycles;
  uint32_t value;
  uint32_t commit;
};

struct Descriptor {
  uint32_t handle;
  uint16_t id;
  uint8_t kind;
  uint8_t priority;
  char name[24];
};

struct Control {
  uint32_t magic;
  uint16_t abi;
  uint16_t record_size;
  uint32_t capacity;
  uint32_t core_clock_hz;
  uint32_t write_ticket;
  uint32_t frozen;
  uint32_t suppressed;
  uint32_t overwritten;
  uint32_t malformed;
  uint32_t transport_lost;
  uint32_t reserved[2];
  uint32_t signal_hz;
  uint32_t descriptor_count;
  uint32_t build_id;
  Descriptor descriptors[kMaxTasks];
};

static_assert(sizeof(Record) == 12, "Observatory record size");
static_assert(sizeof(Descriptor) == 32, "Observatory descriptor size");
static_assert(offsetof(Control, descriptors) == 60, "Observatory header size");
static_assert(sizeof(Control) == 1084);
static_assert((kCapacity & (kCapacity - 1)) == 0);
}  // namespace trace

// The SWD reader locates these four objects by their exact ELF names.
extern "C" {
extern const uint32_t g_cats_trace_build_id;
extern const uint32_t g_cats_trace_target_id;
extern volatile trace::Control g_cats_trace_control;
extern volatile trace::Record g_cats_trace_ring[trace::kCapacity];
}

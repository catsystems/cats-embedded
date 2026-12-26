/// Copyright (C) 2026 Control and Telemetry Systems GmbH
///
/// SPDX-License-Identifier: GPL-3.0-or-later

#include "trace.h"

#include "stm32f411xe.h"
#include "trace_layout.hpp"

namespace {
constexpr uint32_t kMagic = 0x4f544143;
constexpr uint16_t kAbi = 1;
constexpr uint32_t kVega = 1;
constexpr uint8_t kTaskDescriptor = 1;
constexpr unsigned kKindShift = 16;
constexpr unsigned kSubjectShift = 24;
static_assert(CATS_TRACE_BUILD_ID != 0, "Each trace image needs a nonzero build ID");
}  // namespace

extern "C" {
constinit const uint32_t g_cats_trace_build_id = CATS_TRACE_BUILD_ID;
constinit const uint32_t g_cats_trace_target_id = kVega;
constinit volatile trace::Control g_cats_trace_control{};
constinit volatile trace::Record g_cats_trace_ring[trace::kCapacity]{};
}

void cats_trace_init(void) {
  // Once per boot, after clock setup and before the first FreeRTOS task.
  CoreDebug->DEMCR = CoreDebug->DEMCR | CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL = DWT->CTRL | DWT_CTRL_CYCCNTENA_Msk;
  if (!(DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk)) return;

  g_cats_trace_control.abi = kAbi;
  g_cats_trace_control.record_size = sizeof(trace::Record);
  g_cats_trace_control.capacity = trace::kCapacity;
  g_cats_trace_control.core_clock_hz = SystemCoreClock;
  g_cats_trace_control.signal_hz = 100;
  g_cats_trace_control.build_id = g_cats_trace_build_id;
  __DMB();
  g_cats_trace_control.magic = kMagic;
}

void cats_trace_mark(uint8_t kind, uint8_t subject, uint32_t value) {
  const uint32_t mask = __get_PRIMASK();
  __disable_irq();
  auto* const control = &g_cats_trace_control;
  if (control->magic == kMagic && !control->frozen) {
    if (kind == CATS_TRACE_NONE || (kind <= CATS_TRACE_TASK_PRIORITY && subject == CATS_TRACE_NONE)) {
      // Task descriptors are bounded. Never alias a task onto an existing lane.
      if (control->suppressed != UINT32_MAX) control->suppressed = control->suppressed + 1;
    } else {
      const uint32_t ticket = control->write_ticket;
      auto* const slot = &g_cats_trace_ring[ticket & (trace::kCapacity - 1)];
      // Reserve before reusing a slot. Observatory checks for laps after
      // copying and waits for the low 16 bits of the ticket in the commit.
      control->write_ticket = ticket + 1;
      slot->commit = 0;
      __DMB();
      slot->cycles = DWT->CYCCNT;
      slot->value = value;
      __DMB();
      slot->commit =
          (uint32_t{subject} << kSubjectShift) | (uint32_t{kind} << kKindShift) | static_cast<uint16_t>(ticket);
      if (kind == CATS_TRACE_FAULT) control->frozen = 1;
    }
  }
  __set_PRIMASK(mask);
}

uint8_t cats_trace_task_create(const void* handle, const char* name, uint8_t priority) {
  // FreeRTOS calls traceTASK_CREATE inside its own critical section. Publish
  // complete descriptors in creation order, retaining deleted task identities.
  const uint32_t index = g_cats_trace_control.descriptor_count;
  uint8_t id = 0;
  if (index < trace::kMaxTasks) {
    id = static_cast<uint8_t>(index + 1);
    auto* const descriptor = &g_cats_trace_control.descriptors[index];
    descriptor->handle = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(handle));
    descriptor->id = id;
    descriptor->kind = kTaskDescriptor;
    descriptor->priority = priority;
    for (size_t i = 0; i < sizeof(descriptor->name) && name[i]; ++i) {
      descriptor->name[i] = name[i];
    }
    __DMB();
    g_cats_trace_control.descriptor_count = index + 1;
  }
  CATS_MARK(CATS_TRACE_TASK_CREATE, id, priority);
  return id;
}

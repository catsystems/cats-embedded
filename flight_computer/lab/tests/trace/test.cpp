// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later

#include "FreeRTOSConfig.h"
#include "util/trace_hooks.h"

#include "stm32f411xe.h"
#include "trace_layout.hpp"

#include <cassert>

extern "C" void init_from_c(void);
extern "C" void switch_from_c(void);

enum { kTestOperation = 9 };
static unsigned publication_step;

void __DMB(void) {
  if (!publication_step) return;
  auto* const slot = &g_cats_trace_ring[0];
  assert(primask == 1 && g_cats_trace_control.write_ticket == 513);
  assert(slot->commit == 0);
  if (publication_step == 1) {
    assert(slot->cycles == 99 && slot->value == 42);
  } else {
    assert(publication_step == 2 && slot->cycles == 100 && slot->value == 43);
  }
  ++publication_step;
}

int main(void) {
  auto* const h = &g_cats_trace_control;
  auto* const r = g_cats_trace_ring;
  CATS_BEGIN(kTestOperation, 1);
  assert(h->write_ticket == 0);
  init_from_c();
  assert(g_cats_trace_target_id == 1 && g_cats_trace_build_id == h->build_id);
  assert(h->abi == 1 && h->record_size == 12 && h->magic == 0x4f544143 && h->capacity == 512);
  assert(h->build_id == 0x12345678u && h->core_clock_hz == 96000000 && h->signal_hz == 100);
  assert((CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk) && (DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk));

  DWT->CYCCNT = 99;
  for (unsigned i = 0; i < 512; ++i) CATS_BEGIN(kTestOperation, 42);
  assert(h->write_ticket == 512 && r[0].commit == 0x09320000 && primask == 0);
  DWT->CYCCNT = 100;
  publication_step = 1;
  primask = 1;
  CATS_BEGIN(kTestOperation, 43);
  assert(primask == 1 && publication_step == 3 && h->write_ticket == 513);
  assert(r[0].commit == 0x09320200 && h->overwritten == 0);
  publication_step = 0;
  primask = 0;

  for (unsigned i = 513; i <= 65536; ++i) CATS_END(kTestOperation, i);
  assert(r[0].commit == 0x09330000 && r[0].value == 65536);
  h->write_ticket = UINT32_MAX;
  CATS_MARK(CATS_TRACE_PHASE, CATS_TRACE_NONE, 42);
  assert(h->write_ticket == 0 && r[511].commit == 0x0034ffff);

  switch_from_c();
  assert(h->descriptor_count == 1 && h->descriptors[0].id == 1);
  assert(h->descriptors[0].kind == 1 && h->descriptors[0].priority == 24);
  constexpr char name[] = "N4task15StateEstimationE";
  for (size_t i = 0; i < sizeof(name) - 1; ++i) assert(h->descriptors[0].name[i] == name[i]);
  assert(r[0].commit == 0x01010000 && r[0].value == 24);
  assert(r[1].commit == 0x01030001 && r[2].commit == 0x01040002);

  struct {
    const char* pcTaskName;
    unsigned uxTaskNumber, uxPriority;
  } task = {name, 0, 24};
  for (unsigned i = 1; i <= 32; ++i) traceTASK_CREATE(&task);
  assert(task.uxTaskNumber == 0 && h->descriptor_count == 32 && h->suppressed == 1);
  traceMOVED_TASK_TO_READY_STATE(&task);
  assert(h->suppressed == 2 && h->write_ticket == 34);
  h->suppressed = UINT32_MAX;
  traceTASK_DELETE(&task);
  assert(h->suppressed == UINT32_MAX);

  CATS_MARK(CATS_TRACE_FAULT, CATS_FAULT_MEMMANAGE, 77);
  assert(r[34].commit == 0x04380022);  // ABI 1: MemManage fault, ticket 34.
  assert(h->frozen && primask == 0 && h->write_ticket == 35 && r[34].value == 77);
  CATS_MARK(CATS_TRACE_PHASE, CATS_TRACE_NONE, 1);
  assert(h->write_ticket == 35 && primask == 0);
}

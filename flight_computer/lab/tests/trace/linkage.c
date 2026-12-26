// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later

#include "FreeRTOSConfig.h"
#include "util/trace_hooks.h"

#include <assert.h>

#ifdef CATS_TRACE
// Compile the scheduler's side of the interface as C, just like FreeRTOS.
void init_from_c(void) { CATS_TRACE_INIT(); }

void switch_from_c(void) {
  struct tcb {
    char pcTaskName[32];
    unsigned uxTaskNumber, uxPriority;
  } task = {"N4task15StateEstimationE", 0, 24};
  struct tcb* pxCurrentTCB = &task;
  traceTASK_CREATE(&task);
  assert(task.uxTaskNumber == 1);
  traceTASK_SWITCHED_IN();
  traceTASK_SWITCHED_OUT();
}
#else
int main(void) {
  int calls = 0;
  CATS_TRACE_INIT();
  CATS_MARK(CATS_TRACE_FAULT, undeclared_subject, ++calls);
  CATS_BEGIN(CATS_OP_SYNC, ++calls);
  CATS_END(CATS_OP_SYNC, ++calls);
  assert(calls == 0 && configUSE_TRACE_FACILITY == 0);
}
#endif

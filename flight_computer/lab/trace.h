/// Copyright (C) 2026 Control and Telemetry Systems GmbH
///
/// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

#ifndef CATS_TRACE
#error "Include util/trace_hooks.h for builds without tracing"
#endif

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void cats_trace_init(void);
void cats_trace_mark(uint8_t kind, uint8_t subject, uint32_t value);
uint8_t cats_trace_task_create(const void* handle, const char* name, uint8_t priority);

#ifdef __cplusplus
}
#endif

#define CATS_TRACE_INIT()               cats_trace_init()
#define CATS_MARK(kind, subject, value) cats_trace_mark((uint8_t)(kind), (uint8_t)(subject), (uint32_t)(value))

// CATS Observatory ABI 1. Keep wire IDs explicit and in sync with trace.md.
// The same IDs are used by FreeRTOS, isolated replay and the native runner.
enum cats_trace_kind {
  CATS_TRACE_NONE = 0,  // Empty subject. Zero is never a valid event kind.
  CATS_TRACE_TASK_CREATE = 1,
  CATS_TRACE_TASK_DELETE = 2,
  CATS_TRACE_TASK_SWITCH_IN = 3,
  CATS_TRACE_TASK_SWITCH_OUT = 4,
  CATS_TRACE_TASK_READY = 5,
  CATS_TRACE_TASK_DELAY = 7,
  CATS_TRACE_TASK_PRIORITY = 10,  // Last event in the task range.
  CATS_TRACE_QUEUE_BLOCK_SEND = 23,
  CATS_TRACE_QUEUE_BLOCK_RECEIVE = 24,
  CATS_TRACE_QUEUE_SEND_FAILED = 25,
  CATS_TRACE_ISR_ENTER = 40,
  CATS_TRACE_ISR_EXIT = 41,
  CATS_TRACE_SPAN_BEGIN = 50,
  CATS_TRACE_SPAN_END = 51,
  CATS_TRACE_PHASE = 52,
  CATS_TRACE_ERROR_STATE = 53,
  CATS_TRACE_SIGNAL_FLOAT = 54,
  CATS_TRACE_FAULT = 56,
  CATS_TRACE_UART_TX = 61,
  CATS_TRACE_UART_RX = 62,
  CATS_TRACE_UART_HEALTH = 75,
  CATS_TRACE_OUTPUT = 90,
  CATS_TRACE_REPLAY_STATE = 91,
  CATS_TRACE_SAMPLE = 92,
  CATS_TRACE_EVENT_QUEUE = 93,
  CATS_TRACE_RECORDER_DROP = 94,
  CATS_TRACE_RX_GAP = 95,
  CATS_TRACE_LIFECYCLE = 96,
  CATS_TRACE_PROFILE = 97,
  CATS_TRACE_SCRATCH_FILE = 98,
};

// Subjects are specific to the event kind. Fault IDs are Cortex-M exception
// numbers. UART health IDs are distinct from HAL status codes.
enum cats_trace_signal {
  CATS_SIGNAL_HEIGHT = 1,
  CATS_SIGNAL_VELOCITY = 2,
  CATS_SIGNAL_ACCELERATION = 3,
};

enum cats_trace_fault {
  CATS_FAULT_NMI = 2,
  CATS_FAULT_HARD = 3,
  CATS_FAULT_MEMMANAGE = 4,
  CATS_FAULT_BUS = 5,
  CATS_FAULT_USAGE = 6,
};

enum cats_trace_uart {
  CATS_UART_BUSY = 1,
  CATS_UART_TIMEOUT = 2,
  CATS_UART_ERROR = 3,
};

enum cats_trace_output {
  CATS_OUTPUT_PYRO_ENABLE = 1,
  CATS_OUTPUT_PYRO1 = 2,
  CATS_OUTPUT_PYRO2 = 3,
  CATS_OUTPUT_IO1 = 4,
  CATS_OUTPUT_SERVO1 = 5,
  CATS_OUTPUT_SERVO2 = 6,
};

enum cats_trace_life {
  CATS_LIFE_CONTROL_STOPPED = 0,
  CATS_LIFE_STOP = 1,
  CATS_LIFE_CLOSE = 2,
  CATS_LIFE_INPUT_CRC = 3,
  CATS_LIFE_CLEANUP = 4,
};

enum cats_trace_profile {
  CATS_PROFILE_LIFTOFF_THRESHOLD = 1,
  CATS_PROFILE_MAIN_ALTITUDE = 2,
  CATS_PROFILE_RECORDER_MASK = 3,
  CATS_PROFILE_RECORDER_SPEED = 4,
  CATS_PROFILE_ID = 5,
};

enum cats_trace_operation {
  CATS_OP_KALMAN = 24,
  CATS_OP_SYNC = 29,
  CATS_OP_UART_TX = 30,
  CATS_OP_RX_REPAIR = 31,
  CATS_OP_EVENT = 32,
  CATS_OP_OPEN = 33,
  CATS_OP_WRITE = 34,
  CATS_OP_CLOSE = 35,
};

#define CATS_BEGIN(operation, value) CATS_MARK(CATS_TRACE_SPAN_BEGIN, operation, value)
#define CATS_END(operation, value)   CATS_MARK(CATS_TRACE_SPAN_END, operation, value)

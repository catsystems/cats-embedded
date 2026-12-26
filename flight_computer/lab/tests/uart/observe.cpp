// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later
#include <cassert>
#include "target.hpp"
#include "trace.h"

namespace {
struct Checks {
  unsigned timeouts{}, reports{}, gaps{}, repairs{}, failed_repairs{};
  ~Checks() {
    assert(timeouts == 2 && reports == 2 && gaps > 0);
    assert(repairs > 2 && failed_repairs == 1);
  }
} checks;
}  // namespace

void cats_trace_mark(uint8_t kind, uint8_t subject, uint32_t value) {
  if (kind == CATS_TRACE_SPAN_BEGIN && subject == CATS_OP_UART_TX) assert(value == TIM1->CNT);
  if (kind == CATS_TRACE_SPAN_END && subject == CATS_OP_UART_TX && value == HAL_TIMEOUT) ++checks.timeouts;
  if (kind == CATS_TRACE_UART_HEALTH && subject == CATS_UART_TIMEOUT) {
    ++checks.reports;
    assert(value == checks.timeouts && value == checks.reports);
  }
  if (kind == CATS_TRACE_RX_GAP) ++checks.gaps;
  if (kind == CATS_TRACE_SPAN_END && subject == CATS_OP_RX_REPAIR) {
    if (value)
      ++checks.repairs;
    else
      ++checks.failed_repairs;
  }
}

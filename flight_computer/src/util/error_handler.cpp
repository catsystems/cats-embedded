/// Copyright (C) 2020, 2026 Control and Telemetry Systems GmbH
///
/// SPDX-License-Identifier: GPL-3.0-or-later

#include "util/error_handler.hpp"
#include <atomic>

#include "flash/recorder.hpp"
#include "util/log.h"

// NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables)
static std::atomic<uint32_t> errors{0};

void add_error(cats_error_e err) {
  if (err != CATS_ERR_OK) {
    const auto previous = errors.fetch_or(err);
    if ((previous & err) != err) {
      log_error("Encountered error 0x%lx", err);
      error_info_t error_info = {.error = static_cast<cats_error_e>(errors.load())};
      record(osKernelGetTickCount(), ERROR_INFO, &error_info);
    }
  }
}

void clear_error(cats_error_e err) {
  if ((errors.fetch_and(~err) & err) != 0) {
    error_info_t error_info = {.error = static_cast<cats_error_e>(errors.load())};
    record(osKernelGetTickCount(), ERROR_INFO, &error_info);
  }
}

// TODO: use __builtin_popcount(errors)
uint32_t get_error_count() {
  uint32_t count = 0;
  const uint32_t mask = 0x00000001;
  const auto snapshot = errors.load();
  for (uint32_t i = 0; i < 32; i++) {
    if ((snapshot & (mask << i)) != 0) {
      count++;
    }
  }
  return count;
}

cats_error_e get_error_by_priority(uint32_t id) {
  uint32_t count = 0;
  const uint32_t mask = 0x00000001;
  const auto snapshot = errors.load();
  for (int32_t i = 31; i >= 0; i--) {
    if ((snapshot & (mask << static_cast<uint32_t>(i))) != 0) {
      count++;
    }
    if (count == (id + 1)) {
      return static_cast<cats_error_e>(mask << static_cast<uint32_t>(i));
    }
  }
  return CATS_ERR_OK;
}

bool get_error_by_tag(cats_error_e err) {
  /* returns true if error is present */
  return (errors & err) != 0;
}

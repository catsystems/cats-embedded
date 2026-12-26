// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <cassert>
using StaticSemaphore_t = bool;
using SemaphoreHandle_t = bool*;
inline int mutex_takes = 0;
inline SemaphoreHandle_t xSemaphoreCreateMutexStatic(StaticSemaphore_t* storage) { return storage; }
inline bool xSemaphoreTake(SemaphoreHandle_t handle, int) {
  assert(!*handle);
  *handle = true;
  ++mutex_takes;
  return true;
}
inline bool xSemaphoreGive(SemaphoreHandle_t handle) {
  assert(*handle);
  *handle = false;
  return true;
}

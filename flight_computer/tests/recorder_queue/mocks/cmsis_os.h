// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <cstdlib>
#include "cmsis_os2.h"

inline void* pvPortMalloc(size_t size) { return std::malloc(size); }
inline void vPortFree(void* p) { std::free(p); }

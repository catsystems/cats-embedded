// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "cmsis_os.h"

// Match logging disabled after boot, without pulling in CDC or printf.
inline void log_raw(const char*, ...) {}
inline void log_sim(const char*, ...) {}
inline void log_debug(const char*, ...) {}
inline void log_info(const char*, ...) {}
inline void log_warn(const char*, ...) {}
inline void log_error(const char*, ...) {}

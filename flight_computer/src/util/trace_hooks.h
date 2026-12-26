/// Copyright (C) 2026 Control and Telemetry Systems GmbH
///
/// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

#ifdef CATS_TRACE
#include "trace.h"
#else
// Release and debug builds need no lab headers and never evaluate trace arguments.
#define CATS_TRACE_INIT()               ((void)0)
#define CATS_MARK(kind, subject, value) ((void)0)
#define CATS_BEGIN(operation, value)    ((void)0)
#define CATS_END(operation, value)      ((void)0)
#endif

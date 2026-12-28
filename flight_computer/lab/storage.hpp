// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#ifndef CATS_REPLAY
#error "Scratch storage is only available in the isolated replay build"
#endif

#include <cstdint>

inline constexpr char kBenchCounterPath[] = "vega-replay.count";

bool bench_mount_storage();
uint32_t bench_frame_limit();
void bench_finish_recording();

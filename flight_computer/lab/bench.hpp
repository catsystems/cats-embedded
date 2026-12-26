// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#ifndef CATS_REPLAY
#error "Vega bench controls require the isolated replay build"
#endif

#include "util/types.hpp"

void bench_configure();
void bench_wait_for_input();
bool bench_recording_allowed();
bool bench_sample(imu_data_t& imu, baro_data_t& baro);
void bench_check_end();

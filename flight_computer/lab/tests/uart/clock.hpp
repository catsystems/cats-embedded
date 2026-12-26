// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
struct FakeTimer {
  unsigned CNT = 530;
};
inline FakeTimer fake_timer;
#define TIM1 (&fake_timer)

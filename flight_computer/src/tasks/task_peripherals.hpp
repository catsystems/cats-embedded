/// Copyright (C) 2020, 2026 Control and Telemetry Systems GmbH
///
/// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

#include "cmsis_os.h"
#include "config/globals.hpp"

#include "task.hpp"

extern const uint32_t EVENT_QUEUE_SIZE;

namespace task {

class Peripherals final : public Task<Peripherals, 384> {
  const bool m_testing_enabled{global_cats_config.enable_testing_mode};
  [[noreturn]] void Run() noexcept override;
};

}  // namespace task

osStatus_t trigger_event(cats_event_e ev, bool event_unique = true);

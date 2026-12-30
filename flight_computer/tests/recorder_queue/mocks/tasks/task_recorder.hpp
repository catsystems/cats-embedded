// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

// Run the task synchronously without starting a scheduler.
namespace task {
struct Recorder {
  [[noreturn]] void Run() noexcept;
};
}  // namespace task

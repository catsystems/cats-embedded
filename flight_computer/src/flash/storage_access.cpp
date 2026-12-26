// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later

#include <atomic>

#include "drivers/w25q.hpp"
#include "flash/lfs_custom.hpp"
#include "flash/recorder.hpp"
#include "init/system.hpp"
#include "usb/msc/emfat_file.h"

namespace {
// USB requests can span several filesystem calls. Keep the catalog and
// handles valid throughout each request, including directory traversal.
// NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables)
std::atomic_flag external_access = ATOMIC_FLAG_INIT;
}  // namespace

extern "C" bool storage_usb_begin() {
  if (external_access.test_and_set()) {
    return false;
  }
  if (!storage_ready() || recorder_busy()) {
    external_access.clear();
    return false;
  }
  return true;
}

extern "C" void storage_usb_end() { external_access.clear(); }

bool begin_maintenance() {
  if (external_access.test_and_set()) {
    return false;
  }
  if (!w25q.initialized || recorder_busy() || !unmount_storage()) {
    external_access.clear();
    return false;
  }
  emfat_invalidate_files();
  return true;
}

void end_maintenance() { external_access.clear(); }

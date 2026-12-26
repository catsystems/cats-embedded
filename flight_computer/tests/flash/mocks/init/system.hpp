// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
bool init_storage();
bool unmount_storage();
bool begin_maintenance();
void end_maintenance();
inline bool recorder_busy() { return false; }

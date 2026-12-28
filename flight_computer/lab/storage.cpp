// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later
#include "storage.hpp"

#include <cstring>

#include "flash/lfs_custom.hpp"
#include "replay.hpp"
#include "trace.h"

namespace {
// Keep the real directory layout and sync workload. Only the recorder writes.
// A previous interrupted run never grants ownership of an existing file.
struct Scratch {
  const char* prefix;
  const char* path;
  bool created;
};
Scratch files[] = {{kBenchCounterPath, kBenchCounterPath, false},
                   {"flights/flight_", "flights/vega-replay.tmp", false},
                   {"stats/stats_", "stats/vega-replay.tmp", false},
                   {"configs/flight_", "configs/vega-replay.tmp", false}};

bool read_layout() {
  constexpr const char* directories[] = {"flights", "stats", "configs"};
  lfs_info info{};
  for (const auto* path : directories) {
    if (lfs_stat(&lfs, path, &info) != 0 || info.type != LFS_TYPE_DIR) return false;
  }

  uint32_t counter = 0;
  const int opened = lfs_file_open(&lfs, &fc_file, "flight_counter", LFS_O_RDONLY);
  if (opened == 0) {
    const bool valid = lfs_file_size(&lfs, &fc_file) == sizeof(counter) &&
                       lfs_file_read(&lfs, &fc_file, &counter, sizeof(counter)) == sizeof(counter);
    if (lfs_file_close(&lfs, &fc_file) != 0 || !valid || counter == UINT32_MAX) return false;
  } else if (opened != LFS_ERR_NOENT) {
    return false;
  }
  flight_counter = counter;
  return true;
}
}  // namespace

bool bench_mount_storage() {
  // Never format an unmountable volume or provision files during a replay boot.
  if (lfs_mount(&lfs, get_lfs_cfg()) != 0) return false;
  if (read_layout()) return true;
  lfs_unmount(&lfs);
  return false;
}

uint32_t bench_frame_limit() {
  lfs_info info{};
  for (const auto& item : files) {
    if (lfs_stat(&lfs, item.path, &info) != LFS_ERR_NOENT) return 0;
  }
  const auto used = lfs_fs_size(&lfs);
  const auto* cfg = get_lfs_cfg();
  if (used < 0 || static_cast<uint32_t>(used) >= cfg->block_count) return 0;
  const auto space = (cfg->block_count - used) * cfg->block_size;
  // Five periodic records use 88 bytes/frame at full rate. Budget extra
  // sporadic records, metadata, preflight history and a 256 KiB reserve.
  constexpr uint32_t reserve = 256 * 1024;
  const uint32_t frames = space > reserve ? (space - reserve) / 128 : 0;
  return frames < replay::kMaxSamples ? frames : replay::kMaxSamples;
}

extern "C" int __real_lfs_file_open(lfs_t*, lfs_file_t*, const char*, int);

extern "C" int __wrap_lfs_file_open(lfs_t* fs, lfs_file_t* file, const char* path, int flags) {
  if (flags == LFS_O_RDONLY) return __real_lfs_file_open(fs, file, path, flags);
  constexpr int create = static_cast<unsigned>(LFS_O_WRONLY) | LFS_O_CREAT | LFS_O_EXCL;
  if (fs != &lfs || flags != create) return LFS_ERR_INVAL;
  for (auto& item : files) {
    if (std::strncmp(path, item.prefix, std::strlen(item.prefix)) != 0) continue;
    const int result = __real_lfs_file_open(fs, file, item.path, flags);
    if (result == 0) item.created = true;
    return result;
  }
  return LFS_ERR_INVAL;
}

void bench_finish_recording() {
  uint32_t removed = 0;
  for (auto& item : files) {
    if (!item.created) continue;
    lfs_info info{};
    const int status = lfs_stat(&lfs, item.path, &info);
    const auto index = &item - files;
    CATS_MARK(CATS_TRACE_SCRATCH_FILE, index, status == 0 ? info.size : UINT32_MAX);
    if (lfs_remove(&lfs, item.path) == 0) {
      item.created = false;
      removed |= 1U << index;
    }
  }
  CATS_MARK(CATS_TRACE_LIFECYCLE, CATS_LIFE_CLEANUP, removed);
}

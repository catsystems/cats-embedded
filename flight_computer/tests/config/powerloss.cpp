/// Copyright (C) 2026 Control and Telemetry Systems GmbH
///
/// SPDX-License-Identifier: GPL-3.0-or-later

#include <array>
#include <cassert>
#include <cstdio>
#include <cstring>
#include <vector>

#include "config/cats_config.hpp"
#include "flash/lfs_custom.hpp"
#include "util/error_handler.hpp"
#include "util/log.h"

lfs_t lfs{};
void init_recorder_speed_map() {}
void log_raw(const char*, ...) {}
void add_error(cats_error_e) { assert(false); }

static_assert(sizeof(cats_config_t) == 380, "Match Vega ABI for config v212");

namespace {
// Snapshot a RAM-backed NOR array after each page program and sector erase during a config replacement.
constexpr uint32_t kBlockSize = 4096, kBlockCount = 32, kPageSize = 256;
using Image = std::array<uint8_t, kBlockCount * kBlockSize>;
Image memory{};
std::vector<Image> cuts;
bool capture = false;
unsigned erases = 0;
int read_flash(const lfs_config*, lfs_block_t block, lfs_off_t off, void* data, lfs_size_t size) {
  assert(block < kBlockCount && off + size <= kBlockSize);
  memcpy(data, &memory[block * kBlockSize + off], size);
  return 0;
}
int program_flash(const lfs_config*, lfs_block_t block, lfs_off_t off, const void* data, lfs_size_t size) {
  assert(block < kBlockCount && off + size <= kBlockSize && size % kPageSize == 0);
  const auto* input = static_cast<const uint8_t*>(data);
  for (unsigned n = 0; n < size; ++n) {
    memory[block * kBlockSize + off + n] &= input[n];
    if (capture && (n + 1) % kPageSize == 0) {
      cuts.push_back(memory);
    }
  }
  return 0;
}
int erase_flash(const lfs_config*, lfs_block_t block) {
  assert(block < kBlockCount);
  memset(&memory[block * kBlockSize], 0xff, kBlockSize);
  if (capture) {
    ++erases;
    cuts.push_back(memory);
  }
  return 0;
}
int sync_flash(const lfs_config*) { return 0; }
}  // namespace

int main() {
  lfs_config cfg{};
  cfg.read = read_flash;
  cfg.prog = program_flash;
  cfg.erase = erase_flash;
  cfg.sync = sync_flash;
  cfg.read_size = cfg.prog_size = kPageSize;
  cfg.block_size = kBlockSize;
  cfg.block_count = kBlockCount;
  cfg.block_cycles = 500;
  cfg.cache_size = cfg.lookahead_size = 512;

  memory.fill(0xff);
  assert(lfs_format(&lfs, &cfg) == 0);
  assert(lfs_mount(&lfs, &cfg) == 0);
  cc_defaults(true, true);
  assert(cc_save());
  assert(lfs_unmount(&lfs) == 0);
  unsigned old_count = 0;
  unsigned new_count = 0;
  for (int i = 0; i < 24; ++i) {
    cuts.clear();
    assert(lfs_mount(&lfs, &cfg) == 0 && cc_load());
    const auto before = global_cats_config;
    global_cats_config.control_settings.main_altitude++;
    global_cats_config.buzzer_volume--;
    global_cats_config.action_array[EV_APOGEE][3]++;
    const auto after = global_cats_config;
    capture = true;
    assert(cc_save());
    capture = false;
    assert(lfs_unmount(&lfs) == 0);
    const auto complete = memory;
    for (const auto& snapshot : cuts) {
      memory = snapshot;
      assert(lfs_mount(&lfs, &cfg) == 0 && cc_load());
      if (memcmp(&global_cats_config, &before, sizeof(before)) == 0) {
        ++old_count;
      } else {
        assert(memcmp(&global_cats_config, &after, sizeof(after)) == 0);
        ++new_count;
      }
      // Repair/retry with a pending temporary file left at any valid point.
      global_cats_config = after;
      assert(cc_save() && lfs_unmount(&lfs) == 0);
      assert(lfs_mount(&lfs, &cfg) == 0 && cc_load());
      assert(memcmp(&global_cats_config, &after, sizeof(after)) == 0);
      assert(lfs_unmount(&lfs) == 0);
    }
    memory = complete;
  }
  assert(old_count && new_count && erases);
  printf("LittleFS power cut replay: %u old, %u new, %u erase snapshots. All remounted and resaved.\n", old_count,
         new_count, erases);
}

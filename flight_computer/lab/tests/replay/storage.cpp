// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later
// Use the real filesystem on a RAM-backed flash device.

#include <cassert>
#include <cstring>
#include <initializer_list>

// Exercise the real recorder loop and its scratch cleanup without the scheduler.
#include "tasks/task_recorder.cpp"
#include "util/actions.hpp"

lfs_t lfs;
lfs_file_t fc_file{};
uint32_t flight_counter{};
flight_stats_t global_flight_stats{};
uint32_t samples{}, syncs{}, closed{}, removed{}, bytes[4]{};
osMessageQueueId_t rec_queue = &samples;
uint32_t osMessageQueueGetCount(osMessageQueueId_t queue) {
  assert(queue == rec_queue);
  return samples;
}
osStatus_t osMessageQueueGet(osMessageQueueId_t queue, void* data, uint8_t*, uint32_t) {
  assert(queue == rec_queue);
  auto* rec = static_cast<rec_elem_t*>(data);
  rec->rec_type = samples ? GNSS_INFO : REC_STOP_MARKER;
  if (samples) --samples;
  return osOK;
}
void add_error(cats_error_e error) { assert(error == CATS_ERR_NON_USER_CFG); }

constexpr uint32_t block_size = 4096;
uint8_t memory[256][block_size];
uint32_t mutations{};
lfs_config cfg{.read =
                   [](const lfs_config*, uint32_t block, uint32_t offset, void* out, uint32_t size) {
                     std::memcpy(out, &memory[block][offset], size);
                     return 0;
                   },
               .prog =
                   [](const lfs_config*, uint32_t block, uint32_t offset, const void* data, uint32_t size) {
                     ++mutations;
                     for (uint32_t i = 0; i < size; ++i)
                       memory[block][offset + i] &= static_cast<const uint8_t*>(data)[i];
                     return 0;
                   },
               .erase =
                   [](const lfs_config*, uint32_t block) {
                     ++mutations;
                     std::memset(memory[block], 0xff, block_size);
                     return 0;
                   },
               .sync = [](const lfs_config*) { return 0; },
               .read_size = 256,
               .prog_size = 256,
               .block_size = block_size,
               .block_count = 256,
               .block_cycles = 500,
               .cache_size = 512,
               .lookahead_size = 512};

const lfs_config* get_lfs_cfg() { return &cfg; }
extern "C" int __real_lfs_file_open(lfs_t*, lfs_file_t*, const char*, int);
extern "C" void cats_trace_mark(uint8_t kind, uint8_t subject, uint32_t value) {
  if (kind == CATS_TRACE_SPAN_END && subject == CATS_OP_SYNC) {
    assert(value != UINT32_MAX);
    ++syncs;
  }
  if (kind == CATS_TRACE_LIFECYCLE && subject == CATS_LIFE_CLOSE) closed = value;
  if (kind == CATS_TRACE_LIFECYCLE && subject == CATS_LIFE_CLEANUP) removed = value;
  if (kind == CATS_TRACE_SCRATCH_FILE) {
    assert(subject < 4);
    bytes[subject] = value;
  }
}
constexpr int create = static_cast<unsigned>(LFS_O_WRONLY) | LFS_O_CREAT | LFS_O_EXCL;
void fixture(const char* path, const void* data, int32_t length) {
  lfs_file_t file{};
  assert(__real_lfs_file_open(&lfs, &file, path, create) == 0);
  assert(lfs_file_write(&lfs, &file, data, length) == length);
  assert(lfs_file_close(&lfs, &file) == 0);
}
void fixture(const char* path, uint32_t value) { fixture(path, &value, sizeof(value)); }
uint32_t read(const char* path) {
  lfs_file_t file{};
  uint32_t value{};
  assert(lfs_file_open(&lfs, &file, path, LFS_O_RDONLY) == 0);
  assert(lfs_file_read(&lfs, &file, &value, sizeof(value)) == sizeof(value));
  assert(lfs_file_close(&lfs, &file) == 0);
  return value;
}
void check_mount(bool expected) {
  const auto before = mutations;
  assert(bench_mount_storage() == expected);
  assert(mutations == before);
}
void check_load(bool expected) {
  const auto before = mutations;
  assert(cc_load() == expected);
  assert(!cc_save());
  assert(mutations == before);
}
void verify_saved_config(const void* saved, int32_t length) {
  uint8_t actual[sizeof(cats_config_t) + 1]{};
  lfs_file_t file{};
  assert(lfs_file_open(&lfs, &file, "config", LFS_O_RDONLY) == 0);
  assert(lfs_file_size(&lfs, &file) == length);
  assert(lfs_file_read(&lfs, &file, actual, sizeof(actual)) == length);
  assert(lfs_file_close(&lfs, &file) == 0);
  assert(std::memcmp(saved, actual, length) == 0);
}
void check_config(const cats_config_t& config, int32_t length, bool valid) {
  uint8_t saved[sizeof(config) + 1]{};
  std::memcpy(saved, &config, sizeof(config));
  fixture("config", saved, length);
  check_load(valid);
  verify_saved_config(saved, length);
  if (!valid) assert(lfs_remove(&lfs, "config") == 0);
}
void record_flight(uint32_t previous) {
  const uint32_t count = 500;  // 17-byte GNSS records cross one 8192-byte checkpoint.
  samples = count;
  assert(flight_counter == previous);
  syncs = closed = removed = 0;
  assert(bench_frame_limit() > 5000);
  write_flight();
  assert(flight_counter == previous + 1 && !samples && syncs == 1 && closed == 1);
  assert(bytes[0] == sizeof(uint32_t) && bytes[1] == sizeof("test-replay") + count * 17);
  assert(bytes[2] > 0 && bytes[2] < 4096 && bytes[3] == sizeof(cats_config_t));
  assert(removed == 15 && bench_frame_limit() > 5000);
}

int main() {
  // No auto-format on blank flash and no provisioning of missing directories.
  std::memset(memory, 0xff, sizeof(memory));
  check_mount(false);
  assert(lfs_format(&lfs, &cfg) == 0);
  check_mount(false);
  assert(lfs_mount(&lfs, &cfg) == 0);
  for (const char* name : {"flights", "stats", "configs"}) assert(lfs_mkdir(&lfs, name) == 0);
  assert(lfs_unmount(&lfs) == 0);

  // A missing flight counter stays absent, including after a replay.
  check_mount(true);
  lfs_info info{};
  record_flight(0);
  assert(lfs_stat(&lfs, "flight_counter", &info) == LFS_ERR_NOENT);

  // Reject malformed and exhausted counters without attempting to repair them.
  const uint16_t partial = 7;
  fixture("flight_counter", &partial, sizeof(partial));
  assert(lfs_unmount(&lfs) == 0);
  check_mount(false);
  assert(lfs_mount(&lfs, &cfg) == 0);
  assert(lfs_remove(&lfs, "flight_counter") == 0);
  fixture("flight_counter", UINT32_MAX);
  assert(lfs_unmount(&lfs) == 0);
  check_mount(false);

  // Existing settings, counters and colliding production filenames are read-only.
  assert(lfs_format(&lfs, &cfg) == 0 && lfs_mount(&lfs, &cfg) == 0);
  for (const char* name : {"flights", "stats", "configs"}) assert(lfs_mkdir(&lfs, name) == 0);
  const auto files = {"flight_counter", "flights/flight_00100", "stats/stats_00100.txt", "configs/flight_00100.cfg"};
  for (auto path : files) fixture(path, 99);
  assert(lfs_unmount(&lfs) == 0);
  check_mount(true);
  check_load(false);
  assert(lfs_stat(&lfs, "config", &info) == LFS_ERR_NOENT);
  cc_defaults(true, true);
  auto saved = global_cats_config;
  saved.control_settings.main_altitude = 325;
  check_config(saved, sizeof(saved) - 1, false);
  check_config(saved, sizeof(saved) + 1, false);
  saved.config_version = CONFIG_VERSION - 1;
  check_config(saved, sizeof(saved), false);
  saved.config_version = CONFIG_VERSION;
  saved.rec_speed_idx = NUM_REC_SPEEDS;
  check_config(saved, sizeof(saved), false);
  saved.rec_speed_idx = NUM_REC_SPEEDS - 1;
  check_config(saved, sizeof(saved), true);
  assert(global_cats_config.control_settings.main_altitude == 200);
  assert(global_cats_config.rec_speed_idx == 0);
  record_flight(99);
  for (auto path : files) assert(read(path) == 99);
  verify_saved_config(&saved, sizeof(saved));

  // A maximum-length event has eight action/argument pairs and no sentinel.
  auto& row = global_cats_config.action_array[EV_CUSTOM_2];
  for (size_t i = 0; i < std::size(row); i += 2) row[i] = ACT_OS_DELAY;
  assert(cc_get_num_actions(EV_CUSTOM_2) == 8);
  config_action_t action{};
  assert(cc_get_action(EV_CUSTOM_2, 7, &action) && !cc_get_action(EV_CUSTOM_2, 8, &action));

  // Block even the opens used for first-boot provisioning by the normal firmware.
  lfs_file_t file{};
  constexpr int update = static_cast<unsigned>(LFS_O_RDWR) | LFS_O_CREAT;
  constexpr int save = static_cast<unsigned>(LFS_O_WRONLY) | LFS_O_CREAT;
  assert(lfs_file_open(&lfs, &file, "flight_counter", update) == LFS_ERR_INVAL);
  assert(lfs_file_open(&lfs, &file, "flight_counter", LFS_O_WRONLY) == LFS_ERR_INVAL);
  assert(lfs_file_open(&lfs, &file, "flight_counter", create) == LFS_ERR_INVAL);
  assert(lfs_file_open(&lfs, &file, "config", save) == LFS_ERR_INVAL);
  assert(lfs_file_open(&lfs, &file, "config", create) == LFS_ERR_INVAL);

  // An interrupted previous run or a name collision never authorizes deletion.
  fixture("flights/vega-replay.tmp", 123);
  fixture("vega-replay.count", 234);
  assert(bench_frame_limit() == 0);
  assert(lfs_file_open(&lfs, &file, "flights/flight_00002", create) == LFS_ERR_EXIST);
  assert(lfs_file_open(&lfs, &file, kBenchCounterPath, create) == LFS_ERR_EXIST);
  bench_finish_recording();
  assert(removed == 0 && read("flights/vega-replay.tmp") == 123 && read("vega-replay.count") == 234);
  assert(lfs_unmount(&lfs) == 0);
}

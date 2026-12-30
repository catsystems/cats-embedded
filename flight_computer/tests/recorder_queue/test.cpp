/// Copyright (C) 2026 Control and Telemetry Systems GmbH
///
/// SPDX-License-Identifier: GPL-3.0-or-later

#include <cassert>
#include <cstdlib>
#include <deque>
#include <string_view>
#include <vector>

#include "config/globals.hpp"
#include "flash/lfs_custom.hpp"
#include "tasks/task_recorder.hpp"
#include "util/log.h"

static_assert(REC_QUEUE_PRE_THRUSTING_LIMIT == 384);
static_assert(REC_QUEUE_SIZE == 1536);
static_assert(sizeof(rec_elem_t) == 20);
static_assert(sizeof(gnss_position_t) == 9);

namespace {
std::string_view scenario;
std::deque<rec_elem_t> samples;
std::deque<rec_cmd_type_e> commands;
std::vector<uint8_t> expected;
std::vector<uint8_t> written;
bool timed_out = false;
bool filling = false;
bool locked = false;
bool reject = false;
bool full_queue = false;
bool failed = false;
unsigned reads = 0;
unsigned sidecars = 0;
unsigned rejected = 0;
unsigned log_calls = 0;
size_t synced = 0;
uint32_t elapsed = 0;
lfs_file_t* flight_file = nullptr;
lfs_file_t* active_file = nullptr;

void enqueue(uint32_t ts, bool save = true) {
  assert(samples.size() < REC_QUEUE_SIZE);
  rec_elem_t sample{.ts = ts, .rec_type = GNSS_INFO, .u = {.gnss_info = {1.5F, -3.0F, static_cast<uint8_t>(ts)}}};
  record(ts, GNSS_INFO, &sample.u.gnss_info);
  if (save) {
    const auto* bytes = reinterpret_cast<const uint8_t*>(&sample);
    expected.insert(expected.end(), bytes, bytes + 17);
  }
}

void stop() {
  const bool refill = scenario == "backlog" || full_queue;
  reject = true;
  const auto before = samples.size();
  assert(!set_recorder_state(REC_OFF) && samples.size() == before && recorder_busy());
  reject = false;
  assert(set_recorder_state(refill ? REC_FILL_QUEUE : REC_OFF));
  assert(recorder_busy() && !set_recorder_state(REC_WRITE_TO_FLASH));
  if (scenario == "backlog") {
    enqueue(9999, false);  // A new preflight sample follows the end marker.
  }
}

[[noreturn]] void finish() {
  assert(!active_file && !recorder_busy() && !locked);
  const bool normal = scenario == "prefill" || scenario == "backlog" || scenario == "split" || scenario == "timeout" ||
                      scenario == "sparse" || scenario == "empty" || full_queue;
  assert(failed != normal);
  if (scenario.starts_with("counter_")) {
    assert(flight_counter == 0 && written.empty());
  } else if (scenario == "prefill") {
    assert(flight_counter == 43);
  } else {
    assert(flight_counter == 1);
  }
  if (normal) {
    assert(timed_out == (scenario == "timeout") && written == expected && sidecars == 2);
    assert(rejected == (full_queue ? 100U : 0U));
  } else if (scenario == "after_sync") {
    assert(!sidecars && synced == written.size() && synced >= sizeof(code_version) + 8192);
    assert(std::equal(written.begin(), written.end(), expected.begin()));
  } else if (scenario == "stats" || scenario == "config") {
    assert(sidecars == 2);
  } else {
    assert(!sidecars);
  }
  if (full_queue) {
    assert(samples.empty() && global_recorder_status == REC_FILL_QUEUE);
    enqueue(10000, false);
    assert(samples.size() == 1 && samples.front().ts == 10000);
  }
  if (scenario == "backlog") {
    assert(samples.size() == 1 && samples.front().ts == 9999);
  }
  assert(set_recorder_state(REC_WRITE_TO_FLASH) && recorder_busy());
  std::exit(EXIT_SUCCESS);
}
}  // namespace

osMessageQueueId_t rec_queue = &samples;
osMessageQueueId_t rec_cmd_queue = &commands;
volatile recorder_status_e global_recorder_status = REC_OFF;
cats_config_t global_cats_config{};
lfs_t lfs{};
lfs_file_t fc_file{};
uint32_t flight_counter = 0;

void log_raw(const char*, ...) { ++log_calls; }
uint32_t osKernelGetTickFreq() { return 1000; }
uint32_t osKernelGetTickCount() { return UINT32_MAX - 1000 + elapsed; }
void add_error(cats_error_e e) {
  assert(!failed && e == CATS_ERR_LOG_FULL && scenario == "nospace");
  failed = true;
}
int32_t osKernelLock() {
  assert(!locked);
  locked = true;
  return 0;
}
int32_t osKernelUnlock() {
  assert(locked);
  locked = false;
  return 1;
}
osStatus_t osDelay(uint32_t) {
  assert(scenario == "backlog" || full_queue);
  finish();
}
osStatus_t osMessageQueueReset(osMessageQueueId_t queue) {
  assert(recorder_busy() && queue == rec_queue && scenario != "backlog");
  samples.clear();
  return osOK;
}
osStatus_t osMessageQueuePut(osMessageQueueId_t queue, const void* data, uint8_t, uint32_t wait) {
  assert(!wait);
  if (queue == rec_cmd_queue) {
    assert(locked);
    if (reject) {
      return osErrorResource;
    }
    commands.push_back(*static_cast<const rec_cmd_type_e*>(data));
  } else {
    const auto& sample = *static_cast<const rec_elem_t*>(data);
    assert(locked == (sample.rec_type == REC_STOP_MARKER));
    if (samples.size() == REC_QUEUE_SIZE) {
      if (!locked) ++rejected;
      return osErrorResource;
    }
    samples.push_back(sample);
  }
  return osOK;
}

uint32_t osMessageQueueGetCount(osMessageQueueId_t queue) {
  if (queue == rec_queue) {
    return samples.size();
  }
  if (filling && samples.size() <= 384 && commands.empty()) {
    assert(set_recorder_state(REC_WRITE_TO_FLASH));
  }
  return commands.size();
}

osStatus_t osMessageQueueGet(osMessageQueueId_t queue, void* out, uint8_t*, uint32_t wait) {
  assert(++reads < 2 * REC_QUEUE_SIZE);
  if (queue == rec_cmd_queue) {
    if (commands.empty()) {
      finish();
    }
    const auto cmd = commands.front();
    commands.pop_front();
    *static_cast<rec_cmd_type_e*>(out) = cmd;
    filling = cmd == REC_CMD_FILL_Q;
    if (cmd == REC_CMD_WRITE && scenario != "timeout" && scenario != "stop_race" && scenario != "sparse") {
      stop();
    }
    return osOK;
  }
  assert(queue == rec_queue);
  if (scenario == "stop_race" && global_recorder_status == REC_WRITE_TO_FLASH) {
    // The stop preempts the consumer just before it takes the first sample.
    stop();
  }
  if (samples.empty()) {
    if (full_queue && !wait) return osErrorResource;
    if (scenario == "sparse") {
      // The last record is still in the writer's partial page when input stops.
      if (elapsed == 2000) {
        assert(synced == expected.size());
        stop();
      } else {
        assert(wait > 0 && wait <= 100 && elapsed + wait <= 2000 && synced == 0);
        elapsed += wait;
      }
      return osErrorTimeout;
    }
    assert(scenario == "timeout" && !timed_out && wait > 0);
    timed_out = true;
    enqueue(17);
    stop();
    return osErrorTimeout;
  }
  *static_cast<rec_elem_t*>(out) = samples.front();
  samples.pop_front();
  if (scenario == "sparse" && samples.empty()) elapsed = 37;
  if (full_queue && recorder_busy()) {
    enqueue(9999, false);  // Continued input must never leak into the old file.
  }
  return osOK;
}

int lfs_file_open(lfs_t*, lfs_file_t* file, const char* name, int flags) {
  assert(recorder_busy() && !active_file);
  if (file == &fc_file) {
    assert(std::string_view(name) == "flight_counter" && (flags & LFS_O_CREAT));
    if (scenario == "counter_open") {
      failed = true;
      return LFS_ERR_IO;
    }
  } else {
    assert(flags & LFS_O_EXCL);
    if (std::string_view(name).starts_with("flights/")) {
      if (scenario == "file_open") {
        failed = true;
        return LFS_ERR_EXIST;
      }
      flight_file = file;
    } else {
      if ((++sidecars == 1 && scenario == "stats") || (sidecars == 2 && scenario == "config")) {
        failed = true;
        return LFS_ERR_IO;
      }
    }
  }
  active_file = file;
  return 0;
}

int lfs_file_sync(lfs_t*, lfs_file_t* file) {
  assert(!failed && file == active_file);
  // Each successful checkpoint must end on a full 17-byte GNSS record.
  assert((written.size() - sizeof(code_version)) % 17 == 0);
  assert(written.size() - synced <= 8192 + 16 + sizeof(code_version));
  synced = written.size();
  failed = scenario == "sync";
  return failed ? LFS_ERR_IO : 0;
}

lfs_ssize_t lfs_file_write(lfs_t*, lfs_file_t* file, const void* data, lfs_size_t size) {
  assert(file == active_file);
  if (file == &fc_file && scenario == "counter_write") {
    failed = true;
    return size - 1;
  }
  if (file == flight_file) {
    assert(!failed && size > 0 && size < 256 + sizeof(rec_elem_t));
    if ((scenario == "header" && written.empty()) || (scenario == "page" && size >= 256) ||
        (scenario == "after_sync" && synced != 0)) {
      failed = true;
      return LFS_ERR_IO;
    }
    if (scenario == "tail" && !written.empty() && size < 256) {
      failed = true;
      return size - 1;
    }
    if (scenario == "nospace") {
      return LFS_ERR_NOSPC;
    }
    const auto* bytes = static_cast<const uint8_t*>(data);
    written.insert(written.end(), bytes, bytes + size);
  }
  return size;
}

int lfs_file_close(lfs_t*, lfs_file_t* file) {
  assert(file == active_file && recorder_busy());
  active_file = nullptr;
  if (file == &fc_file && scenario == "counter_close") {
    failed = true;
    return LFS_ERR_IO;
  }
  if (file == flight_file) {
    assert(!set_recorder_state(REC_WRITE_TO_FLASH));
    flight_file = nullptr;
    if (scenario == "close") {
      failed = true;
      return LFS_ERR_IO;
    }
  }
  return 0;
}

int main(int argc, char** argv) {
  assert(argc == 2);
  scenario = argv[1];
  if (scenario == "mode") {
    // Changing the setting cannot create a missing recorder or disable a running one.
    rec_cmd_queue = nullptr;
    assert(!set_recorder_state(REC_WRITE_TO_FLASH) && commands.empty() && !recorder_busy());
    rec_cmd_queue = &commands;
    assert(set_recorder_state(REC_WRITE_TO_FLASH));
    global_cats_config.enable_testing_mode = true;
    assert(set_recorder_state(REC_FILL_QUEUE));
    assert(commands.back() == REC_CMD_REFILL && samples.back().rec_type == REC_STOP_MARKER);
    return 0;
  }
  full_queue = scenario == "full" || scenario == "stop_race";
  global_cats_config.rec_mask = UINT32_MAX;
  expected.insert(expected.end(), code_version, code_version + sizeof(code_version));
  if (scenario == "prefill") {
    flight_counter = 42;
    assert(set_recorder_state(REC_FILL_QUEUE));
    for (unsigned i = 1; i <= 500; ++i) {
      enqueue(i, i > 116);
    }
  } else {
    assert(set_recorder_state(REC_WRITE_TO_FLASH));
    const unsigned count = scenario == "empty"                                 ? 0
                           : full_queue                                        ? REC_QUEUE_SIZE
                           : scenario == "backlog" || scenario == "after_sync" ? 900
                                                                               : 17;
    for (unsigned i = 1; i <= count; ++i) {
      enqueue(i);
    }
    if (full_queue) {
      const gnss_position_t extra{};
      for (int i = 0; i < 100; ++i) record(9999, GNSS_INFO, &extra);
      assert(log_calls == 0);
    }
  }
  task::Recorder{}.Run();
}

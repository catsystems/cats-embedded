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
unsigned reads = 0;

void enqueue(uint32_t ts, bool save = true) {
  assert(samples.size() < REC_QUEUE_SIZE);
  rec_elem_t sample{.ts = ts, .rec_type = GNSS_INFO, .u = {.gnss_info = {1.5F, -3.0F, static_cast<uint8_t>(ts)}}};
  samples.push_back(sample);
  if (save) {
    // On disk each GNSS record is the 8-byte header plus 9 bytes of data, without union padding.
    const auto* bytes = reinterpret_cast<const uint8_t*>(&sample);
    expected.insert(expected.end(), bytes, bytes + 17);
  }
}

void stop() {
  if (samples.size() < REC_QUEUE_SIZE) {
    samples.push_back({.ts = 0, .rec_type = REC_STOP_MARKER, .u = {}});
  }
  commands.push_back(REC_CMD_WRITE_STOP);
}
}  // namespace

osMessageQueueId_t rec_queue = &samples;
osMessageQueueId_t rec_cmd_queue = &commands;
cats_config_t global_cats_config{};
flight_stats_t global_flight_stats{};
lfs_t lfs{};
lfs_file_t fc_file{};
uint32_t flight_counter = 0;

void log_raw(const char*, ...) {}
void add_error(cats_error_e) { std::abort(); }
osStatus_t osDelay(uint32_t) { std::abort(); }
osStatus_t osMessageQueueReset(osMessageQueueId_t) { std::abort(); }

uint32_t osMessageQueueGetCount(osMessageQueueId_t queue) {
  if (queue == rec_queue) {
    return samples.size();
  }
  if (filling && samples.size() <= 384 && commands.empty()) {
    commands.push_back(REC_CMD_WRITE);
  }
  return commands.size();
}

osStatus_t osMessageQueueGet(osMessageQueueId_t queue, void* out, uint8_t*, uint32_t wait) {
  assert(++reads < 2 * REC_QUEUE_SIZE);  // A refilling queue must not trap the old file in the drain loop.
  if (queue == rec_cmd_queue) {
    assert(!commands.empty());
    const auto cmd = commands.front();
    commands.pop_front();
    *static_cast<rec_cmd_type_e*>(out) = cmd;
    filling = cmd == REC_CMD_FILL_Q;
    if (cmd == REC_CMD_WRITE && scenario != "timeout") {
      stop();
      if (scenario == "backlog") {
        enqueue(9999, false);  // A new preflight sample follows the end marker.
      }
    }
    return osOK;
  }
  assert(queue == rec_queue);
  if (samples.empty()) {
    assert(scenario == "timeout" && !timed_out && wait > 0);
    timed_out = true;
    enqueue(17);
    stop();
    return osErrorTimeout;
  }
  *static_cast<rec_elem_t*>(out) = samples.front();
  samples.pop_front();
  if (scenario == "full") {
    enqueue(9999, false);  // No marker fit. New samples keep arriving as the old flight drains.
  }
  return osOK;
}

int lfs_file_open(lfs_t*, lfs_file_t*, const char*, int) { return 0; }
int lfs_file_rewind(lfs_t*, lfs_file_t*) { return 0; }
int lfs_file_sync(lfs_t*, lfs_file_t*) { return 0; }
lfs_ssize_t lfs_file_write(lfs_t*, lfs_file_t* file, const void* data, lfs_size_t size) {
  if (file != &fc_file) {
    assert(size > 0 && size <= 256);
    const auto* bytes = static_cast<const uint8_t*>(data);
    written.insert(written.end(), bytes, bytes + size);
  }
  return size;
}

int lfs_file_close(lfs_t*, lfs_file_t* file) {
  if (file == &fc_file) {
    return 0;
  }
  assert(timed_out == (scenario == "timeout"));
  assert(written == expected);
  std::exit(EXIT_SUCCESS);  // The actual task is a non-returning loop. End before sidecar creation.
}

int main(int argc, char** argv) {
  assert(argc == 2);
  scenario = argv[1];
  expected.insert(expected.end(), code_version, code_version + sizeof(code_version));
  if (scenario == "prefill") {
    commands.push_back(REC_CMD_FILL_Q);
    for (unsigned i = 1; i <= 500; ++i) {
      enqueue(i, i > 116);
    }
  } else {
    commands.push_back(REC_CMD_WRITE);
    // 16 GNSS records occupy 272 bytes. The last one straddles a page boundary.
    const unsigned count = scenario == "empty"     ? 0
                           : scenario == "full"    ? REC_QUEUE_SIZE
                           : scenario == "backlog" ? 900
                                                   : 16;
    for (unsigned i = 1; i <= count; ++i) {
      enqueue(i);
    }
  }
  task::Recorder{}.Run();
}

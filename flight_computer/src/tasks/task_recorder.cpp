/// Copyright (C) 2020, 2026 Control and Telemetry Systems GmbH
///
/// SPDX-License-Identifier: GPL-3.0-or-later

#include <atomic>
#include <cstdarg>
#include <cstdio>
#include <cstring>

#include "util/trace_hooks.h"
#ifdef CATS_REPLAY
#include "bench.hpp"
#include "storage.hpp"
#endif
#include "cmsis_os.h"
#include "config/globals.hpp"
#include "flash/lfs_custom.hpp"
#include "flash/recorder.hpp"
#include "tasks/task_recorder.hpp"
#include "util/log.h"

namespace {

constexpr uint16_t kWriteSize = 256;
constexpr uint16_t kSyncInterval = 8192;

constexpr int kCreateNew = static_cast<unsigned>(LFS_O_WRONLY) | LFS_O_CREAT | LFS_O_EXCL;

// Shared between the recorder and nonblocking status checks.
// NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables)
std::atomic_bool recorder_closing{false};

constexpr uint_fast8_t get_rec_elem_size(const rec_elem_t *rec_elem);
void create_stats_and_cfg_log();

bool check_io(int32_t result, int32_t expected = 0) {
  if (result == expected) {
    return true;
  }
  if (result == LFS_ERR_NOSPC) {
    add_error(CATS_ERR_LOG_FULL);
  }
  return false;
}

bool start_recording(lfs_file_t *file) {
#ifdef CATS_REPLAY
  if (flight_counter == UINT32_MAX || !check_io(lfs_file_open(&lfs, &fc_file, kBenchCounterPath, kCreateNew))) {
#else
  constexpr int flags = static_cast<unsigned>(LFS_O_RDWR) | LFS_O_CREAT;
  if (flight_counter == UINT32_MAX || !check_io(lfs_file_open(&lfs, &fc_file, "flight_counter", flags))) {
#endif
    return false;
  }
  const uint32_t next = flight_counter + 1;
  const bool saved = check_io(lfs_file_write(&lfs, &fc_file, &next, sizeof(next)), sizeof(next));
  if (!check_io(lfs_file_close(&lfs, &fc_file)) || !saved) {
    return false;
  }
  flight_counter = next;
  char filename[MAX_FILENAME_SIZE]{};
  snprintf(filename, sizeof(filename), "flights/flight_%05lu", flight_counter);
  return check_io(lfs_file_open(&lfs, file, filename, kCreateNew));
}

void fill_queue() {
  rec_elem_t dummy{};
  while (osMessageQueueGetCount(rec_cmd_queue) == 0) {
    if (osMessageQueueGetCount(rec_queue) > REC_QUEUE_PRE_THRUSTING_LIMIT) {
      osMessageQueueGet(rec_queue, &dummy, nullptr, 0);
    } else {
      osDelay(1);
    }
  }
}

void write_flight() {
  lfs_file_t file{};
  CATS_BEGIN(CATS_OP_OPEN, osMessageQueueGetCount(rec_queue));
  const bool opened = start_recording(&file);
  CATS_END(CATS_OP_OPEN, opened);
  constexpr uint32_t header_size = strlen(code_version) + 1;
  bool healthy =
      opened && check_io(lfs_file_write(&lfs, &file, code_version, header_size), static_cast<int32_t>(header_size));

  // Finish the current record before flushing. LittleFS handles page boundaries.
  uint8_t buffer[kWriteSize + sizeof(rec_elem_t)];
  uint16_t used = 0;
  uint16_t since_sync = 0;
#ifdef CATS_TRACE
  uint32_t write_count = 0;
#endif
  rec_elem_t sample{};
  while (true) {
    const bool stopping = recorder_closing.load();
    if (osMessageQueueGet(rec_queue, &sample, nullptr, stopping ? 0U : 100U) != osOK) {
      if (stopping) {
        break;
      }
      continue;
    }
    if (sample.rec_type == REC_STOP_MARKER) {
      break;
    }
    if (!healthy) {
      // Release queued records without retrying a failed file from the flight loop.
      continue;
    }

    const auto size = get_rec_elem_size(&sample);
    memcpy(buffer + used, &sample, size);
    used += size;
    since_sync += size;
    if (used >= kWriteSize || since_sync >= kSyncInterval) {
      CATS_BEGIN(CATS_OP_WRITE, write_count++);
      healthy = check_io(lfs_file_write(&lfs, &file, buffer, used), used);
      CATS_END(CATS_OP_WRITE, healthy);
      used = 0;
    }
    if (healthy && since_sync >= kSyncInterval) {
      CATS_BEGIN(CATS_OP_SYNC, osMessageQueueGetCount(rec_queue));
      healthy = check_io(lfs_file_sync(&lfs, &file));
      CATS_END(CATS_OP_SYNC, healthy ? osMessageQueueGetCount(rec_queue) : UINT32_MAX);
      since_sync = 0;
    }
  }

  CATS_BEGIN(CATS_OP_CLOSE, osMessageQueueGetCount(rec_queue));
  if (healthy && used > 0) {
    healthy = check_io(lfs_file_write(&lfs, &file, buffer, used), used);
  }
  if (healthy) {
    healthy = check_io(lfs_file_sync(&lfs, &file));
  }
  if (opened && check_io(lfs_file_close(&lfs, &file)) && healthy) {
    CATS_MARK(CATS_TRACE_LIFECYCLE, CATS_LIFE_CLOSE, true);
    create_stats_and_cfg_log();
  } else {
    CATS_MARK(CATS_TRACE_LIFECYCLE, CATS_LIFE_CLOSE, false);
  }
  CATS_END(CATS_OP_CLOSE, osMessageQueueGetCount(rec_queue));
#ifdef CATS_REPLAY
  bench_finish_recording();
#endif
}

}  // namespace

/** Exported Function Definitions **/

bool recorder_busy() { return global_recorder_status == REC_WRITE_TO_FLASH || recorder_closing.load(); }

bool set_recorder_state(int16_t state) {
  if (state < REC_OFF || state > REC_WRITE_TO_FLASH || global_cats_config.enable_testing_mode) {
    return false;
  }

  // Publish the command, delimiter and requested producer state together. The
  // queues have task-only producers. Keep IRQs enabled and never wait for space.
  const int32_t locked = osKernelLock();
  if (locked < 0) {
    return false;
  }
  const auto previous = global_recorder_status;
  auto requested = static_cast<recorder_status_e>(state);
  bool accepted = !recorder_closing.load();
#ifdef CATS_REPLAY
  // A queued action must not start another file after the sensor stream ends.
  if (requested == REC_WRITE_TO_FLASH && !bench_recording_allowed()) {
    accepted = false;
  }
#endif
  if (accepted && previous != requested) {
    const bool stopping = previous == REC_WRITE_TO_FLASH;
    rec_cmd_type_e command = REC_CMD_STOP;
    if (requested == REC_WRITE_TO_FLASH) {
      command = REC_CMD_WRITE;
    } else if (requested == REC_FILL_QUEUE) {
      command = stopping ? REC_CMD_REFILL : REC_CMD_FILL_Q;
    }
    accepted = osMessageQueuePut(rec_cmd_queue, &command, 0U, 0U) == osOK;
    if (accepted) {
      if (stopping) {
        const rec_elem_t end_of_flight{.ts = 0, .rec_type = REC_STOP_MARKER, .u = {}};
        // Without a delimiter, pause prefill until the consumer has drained the old file.
        if (osMessageQueuePut(rec_queue, &end_of_flight, 0U, 0U) != osOK) {
          requested = REC_OFF;
        }
      }
      if (command == REC_CMD_WRITE) {
        init_global_flight_stats();
      }
      recorder_closing = stopping || command == REC_CMD_STOP;
      global_recorder_status = requested;
    }
  }
  if (locked == 0) {
    osKernelUnlock();
  }
  return accepted;
}

namespace task {

// NOLINTNEXTLINE(readability-convert-member-functions-to-static)
[[noreturn]] void Recorder::Run() noexcept {
  while (true) {
    rec_cmd_type_e curr_rec_cmd = REC_CMD_INVALID;
    if (osMessageQueueGet(rec_cmd_queue, &curr_rec_cmd, nullptr, osWaitForever) != osOK) {
      log_error("Something wrong with the command recorder queue");
      continue;
    }
    log_info("recorder command %u received", curr_rec_cmd);
    switch (curr_rec_cmd) {
      case REC_CMD_INVALID:
        log_error("Invalid command value!");
        break;
      case REC_CMD_REFILL:
        global_recorder_status = REC_FILL_QUEUE;
        recorder_closing = false;
        [[fallthrough]];
      case REC_CMD_FILL_Q:
        fill_queue();
        break;
      case REC_CMD_STOP:
        osMessageQueueReset(rec_queue);
        recorder_closing = false;
        break;
      case REC_CMD_WRITE:
        write_flight();
        break;
      default:
        log_error("Unknown command value: %u", curr_rec_cmd);
        break;
    }
  }
}

}  // namespace task

/** Private Function Definitions **/

namespace {

constexpr uint_fast8_t get_rec_elem_size(const rec_elem_t *const rec_elem) {
  uint_fast8_t rec_elem_size = sizeof(rec_elem->rec_type) + sizeof(rec_elem->ts);
  switch (get_record_type_without_id(rec_elem->rec_type)) {
    case IMU:
      rec_elem_size += sizeof(rec_elem->u.imu);
      break;
    case BARO:
      rec_elem_size += sizeof(rec_elem->u.baro);
      break;
    case FLIGHT_INFO:
      rec_elem_size += sizeof(rec_elem->u.flight_info);
      break;
    case ORIENTATION_INFO:
      rec_elem_size += sizeof(rec_elem->u.orientation_info);
      break;
    case FILTERED_DATA_INFO:
      rec_elem_size += sizeof(rec_elem->u.filtered_data_info);
      break;
    case FLIGHT_STATE:
      rec_elem_size += sizeof(rec_elem->u.flight_state);
      break;
    case EVENT_INFO:
      rec_elem_size += sizeof(rec_elem->u.event_info);
      break;
    case ERROR_INFO:
      rec_elem_size += sizeof(rec_elem->u.error_info);
      break;
    case GNSS_INFO:
      rec_elem_size += sizeof(rec_elem->u.gnss_info);
      break;
    case VOLTAGE_INFO:
      rec_elem_size += sizeof(rec_elem->u.voltage_info);
      break;
    default:
      log_raw("Impossible recorder entry type!");
      break;
  }
  return rec_elem_size;
}

void create_cfg_file() {
  lfs_file_t file;
  char filename[MAX_FILENAME_SIZE]{};
  snprintf(filename, sizeof(filename), "configs/flight_%05lu.cfg", flight_counter);
  if (!check_io(lfs_file_open(&lfs, &file, filename, kCreateNew))) {
    return;
  }
  const auto &config = global_flight_stats.config;
  check_io(lfs_file_write(&lfs, &file, &config, sizeof(config)), sizeof(config));
  check_io(lfs_file_close(&lfs, &file));
}

void create_stats_file() {
  lfs_file_t current_stats_file;
  char current_stats_filename[MAX_FILENAME_SIZE]{};
  snprintf(current_stats_filename, MAX_FILENAME_SIZE, "stats/stats_%05lu.txt", flight_counter);

  constexpr int kStringBufSz = 300;
  auto *string_buf = static_cast<char *>(pvPortMalloc(kStringBufSz));
  if (string_buf == nullptr) {
    return;
  }
  if (!check_io(lfs_file_open(&lfs, &current_stats_file, current_stats_filename, kCreateNew))) {
    vPortFree(string_buf);
    return;
  }
  bool healthy = true;
  auto write_line = [&](const char *fmt, ...) __attribute__((format(printf, 2, 3))) {
    if (!healthy) {
      return;
    }
    va_list va;
    va_start(va, fmt);
    const int length = vsnprintf(string_buf, kStringBufSz, fmt, va);
    va_end(va);
    if (length < 0 || length >= kStringBufSz) {
      healthy = false;
      return;
    }
    healthy = check_io(lfs_file_write(&lfs, &current_stats_file, string_buf, length), length);
  };

  write_line("Flight #%lu Stats\r\n", flight_counter);
  write_line("========================\r\n");
  write_line("  Height\r\n");
  write_line("    Time Since Bootup: %lu\r\n", global_flight_stats.max_height.ts);
  write_line("    Max. Height [m]: %.10f\r\n", static_cast<double>(global_flight_stats.max_height.val));
  write_line("========================\r\n");
  write_line("  Velocity\r\n");
  write_line("    Time Since Bootup: %lu\r\n", global_flight_stats.max_velocity.ts);
  write_line("    Max. Velocity [m/s]: %.10f\r\n", static_cast<double>(global_flight_stats.max_velocity.val));
  write_line("========================\r\n");
  write_line("  Acceleration\r\n");
  write_line("    Time Since Bootup: %lu\r\n", global_flight_stats.max_acceleration.ts);
  write_line("    Max. Acceleration [m/s^2]: %.10f\r\n", static_cast<double>(global_flight_stats.max_acceleration.val));
  write_line("========================\r\n");
  write_line("  Calibration Values\r\n");
  write_line("    Height_0 [m ASL]: %.10f\r\n", static_cast<double>(global_flight_stats.height_0));
  write_line("    IMU:\r\n");
  write_line("      Angle: %.10f\r\n", static_cast<double>(global_flight_stats.calibration_data.angle));
  write_line("      Axis: %hu\r\n", global_flight_stats.calibration_data.axis);
  write_line("    Gyro:\r\n");
  write_line("      x [dps]: %.10f\r\n", static_cast<double>(global_flight_stats.calibration_data.gyro_calib.x));
  write_line("      y [dps]: %.10f\r\n", static_cast<double>(global_flight_stats.calibration_data.gyro_calib.y));
  write_line("      z [dps]: %.10f\r\n", static_cast<double>(global_flight_stats.calibration_data.gyro_calib.z));
  write_line("========================\r\n");
  write_line("  Liftoff Time: %02hu:%02hu:%02hu UTC\r\n", global_flight_stats.liftoff_time.hour,
             global_flight_stats.liftoff_time.min, global_flight_stats.liftoff_time.sec);
  write_line("========================\r\n");

  check_io(lfs_file_close(&lfs, &current_stats_file));
  vPortFree(string_buf);
}

void create_stats_and_cfg_log() {
  create_stats_file();
  create_cfg_file();
}

}  // namespace

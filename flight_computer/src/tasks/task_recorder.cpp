/// Copyright (C) 2020, 2026 Control and Telemetry Systems GmbH
///
/// SPDX-License-Identifier: GPL-3.0-or-later

#include <atomic>
#include <cstdarg>
#include <cstdio>

#include "cmsis_os.h"
#include "config/globals.hpp"
#include "flash/lfs_custom.hpp"
#include "flash/recorder.hpp"
#include "tasks/task_recorder.hpp"
#include "util/log.h"

/** Private Constants **/

constexpr uint16_t REC_BUFFER_LEN = 256;

/** Private Function Declarations **/

namespace {

std::atomic_bool recorder_closing{false};

constexpr uint_fast8_t get_rec_elem_size(const rec_elem_t *rec_elem);
inline void write_value(const rec_elem_t *rec_elem, uint8_t *rec_buffer, uint16_t *rec_buffer_idx,
                        uint_fast8_t *rec_elem_size);

void create_stats_and_cfg_log();

bool check_io(int32_t result, int32_t expected = 0) {
  if (result == expected) {
    return true;
  }
  add_error(result == LFS_ERR_NOSPC ? CATS_ERR_LOG_FULL : CATS_ERR_STORAGE);
  return false;
}

bool start_recording(lfs_file_t *file) {
  if (flight_counter == UINT32_MAX) {
    add_error(CATS_ERR_STORAGE);
    return false;
  }
  const uint32_t next = flight_counter + 1;
  if (!check_io(lfs_file_open(&lfs, &fc_file, "flight_counter", LFS_O_WRONLY | LFS_O_CREAT))) {
    return false;
  }
  const bool saved = check_io(lfs_file_write(&lfs, &fc_file, &next, sizeof(next)), sizeof(next));
  if (!check_io(lfs_file_close(&lfs, &fc_file)) || !saved) {
    return false;
  }
  flight_counter = next;
  char filename[MAX_FILENAME_SIZE]{};
  snprintf(filename, sizeof(filename), "flights/flight_%05lu", flight_counter);
  return check_io(lfs_file_open(&lfs, file, filename, LFS_O_WRONLY | LFS_O_CREAT | LFS_O_EXCL));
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

}  // namespace

/** Exported Function Definitions **/

bool recorder_busy() {
  return global_recorder_status == REC_WRITE_TO_FLASH || recorder_closing.load();
}

bool set_recorder_state(int16_t state) {
  if (state < REC_OFF || state > REC_WRITE_TO_FLASH || !storage_ready() || !flight_mode_active) {
    return false;
  }

  // Publish the command, delimiter and requested producer state together. The
  // queues have task-only producers. Keep IRQs enabled and never wait for space.
  const int32_t locked = osKernelLock();
  if (locked < 0) {
    return false;
  }
  const auto previous = global_recorder_status;
  const auto requested = static_cast<recorder_status_e>(state);
  bool accepted = storage_ready() && !recorder_closing.load();
  if (accepted && previous != requested) {
    const bool stopping = previous == REC_WRITE_TO_FLASH;
    rec_cmd_type_e command = REC_CMD_FILL_Q_STOP;
    if (stopping) {
      command = REC_CMD_WRITE_STOP;
    } else if (requested == REC_WRITE_TO_FLASH) {
      command = REC_CMD_WRITE;
    } else if (requested == REC_FILL_QUEUE) {
      command = REC_CMD_FILL_Q;
    }
    accepted = osMessageQueuePut(rec_cmd_queue, &command, 0U, 0U) == osOK;
    if (accepted) {
      if (stopping) {
        const rec_elem_t end_of_flight{.ts = 0, .rec_type = REC_STOP_MARKER, .u = {}};
        // A full queue cannot take the marker. The consumer bounds that drain.
        (void)osMessageQueuePut(rec_queue, &end_of_flight, 0U, 0U);
      }
      if (command == REC_CMD_WRITE) {
        init_global_flight_stats();
      }
      recorder_closing = stopping || command == REC_CMD_FILL_Q_STOP;
      global_recorder_status = requested;
    }
  }
  if (locked == 0) {
    osKernelUnlock();
  }
  return accepted;
}

namespace task {

// NOLINTNEXTLINE(readability-convert-member-functions-to-static,readability-function-cognitive-complexity)
[[noreturn]] void Recorder::Run() noexcept {
  uint8_t rec_buffer[REC_BUFFER_LEN] = {};

  uint16_t rec_buffer_idx = 0;
  uint_fast8_t curr_log_elem_size = 0;

  log_debug("Recorder Task Started...\n");

  lfs_file_t current_flight_file;
  bool opened = false;
  bool healthy = false;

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
      case REC_CMD_FILL_Q:
        fill_queue();
        break;
      case REC_CMD_FILL_Q_STOP:
        osMessageQueueReset(rec_queue);
        recorder_closing = false;
        break;
      case REC_CMD_WRITE: {
        opened = start_recording(&current_flight_file);
        const auto header_size = static_cast<lfs_size_t>(strlen(code_version) + 1);
        healthy = opened &&
                  check_io(lfs_file_write(&lfs, &current_flight_file, code_version, header_size), header_size);
        rec_elem_t curr_log_elem{};
        uint32_t sync_counter = 0;
        if (healthy) {
          log_info("Started writing to flash");
        }
        bool draining = false;
        uint32_t remaining = 0;
        while (true) {
          // A full queue can prevent insertion of the delimiter. In that case bound the
          // drain so incoming preflight data cannot keep the old file open indefinitely.
          if (!draining && osMessageQueueGetCount(rec_cmd_queue) > 0) {
            remaining = osMessageQueueGetCount(rec_queue);
            draining = true;
          }
          if (draining && remaining == 0) {
            break;
          }

          const auto status = osMessageQueueGet(rec_queue, &curr_log_elem, nullptr, draining ? 0U : 100U);
          if (status == osOK) {
            if (curr_log_elem.rec_type == REC_STOP_MARKER) {
              break;
            }
            if (draining) {
              --remaining;
            }
            if (!healthy) {
              // Keep draining to the marker, without touching an invalid or failed file.
              continue;
            }
            write_value(&curr_log_elem, rec_buffer, &rec_buffer_idx, &curr_log_elem_size);
            if (rec_buffer_idx < REC_BUFFER_LEN) {
              continue;
            }

            healthy = check_io(lfs_file_write(&lfs, &current_flight_file, rec_buffer, REC_BUFFER_LEN), REC_BUFFER_LEN);
            if (healthy && (++sync_counter % 32) == 0) {
              healthy = check_io(lfs_file_sync(&lfs, &current_flight_file));
            }
            // Carry the rest of a split record into the next page.
            rec_buffer_idx -= REC_BUFFER_LEN;
            if (rec_buffer_idx > 0) {
              // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast)
              memcpy(rec_buffer, reinterpret_cast<uint8_t *>(&curr_log_elem) + curr_log_elem_size - rec_buffer_idx,
                     rec_buffer_idx);
            }
          } else if (draining) {
            break;
          }
        }

        if (healthy && rec_buffer_idx > 0) {
          healthy = check_io(lfs_file_write(&lfs, &current_flight_file, rec_buffer, rec_buffer_idx), rec_buffer_idx);
        }
        if (healthy) {
          healthy = check_io(lfs_file_sync(&lfs, &current_flight_file));
        }
      } break;
      case REC_CMD_WRITE_STOP: {
        if (opened && check_io(lfs_file_close(&lfs, &current_flight_file)) && healthy) {
          create_stats_and_cfg_log();
        }
        opened = false;
        rec_buffer_idx = 0;
        const bool refill = global_recorder_status == REC_FILL_QUEUE;
        if (!refill) {
          osMessageQueueReset(rec_queue);
        }
        recorder_closing = false;
        if (refill) {
          // Frames after the delimiter belong to the next preflight history.
          fill_queue();
        }
      } break;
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

inline void write_value(const rec_elem_t *const rec_elem, uint8_t *const rec_buffer, uint16_t *rec_buffer_idx,
                        uint_fast8_t *const rec_elem_size) {
  *rec_elem_size = get_rec_elem_size(rec_elem);
  if (*rec_buffer_idx + *rec_elem_size > REC_BUFFER_LEN) {
    memcpy(&(rec_buffer[*rec_buffer_idx]), rec_elem, (REC_BUFFER_LEN - *rec_buffer_idx));
  } else {
    memcpy(&(rec_buffer[*rec_buffer_idx]), rec_elem, *rec_elem_size);
  }
  *rec_buffer_idx += *rec_elem_size;
}

void create_cfg_file() {
  lfs_file_t file;
  char filename[MAX_FILENAME_SIZE]{};
  snprintf(filename, sizeof(filename), "configs/flight_%05lu.cfg", flight_counter);
  if (!check_io(lfs_file_open(&lfs, &file, filename, LFS_O_WRONLY | LFS_O_CREAT | LFS_O_EXCL))) {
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
    add_error(CATS_ERR_STORAGE);
    return;
  }
  constexpr int flags = LFS_O_WRONLY | LFS_O_CREAT | LFS_O_EXCL;
  if (!check_io(lfs_file_open(&lfs, &current_stats_file, current_stats_filename, flags))) {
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
      add_error(CATS_ERR_STORAGE);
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

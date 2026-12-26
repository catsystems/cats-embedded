/// Copyright (C) 2020, 2026 Control and Telemetry Systems GmbH
///
/// SPDX-License-Identifier: GPL-3.0-or-later

#include "flash/lfs_custom.hpp"

#include <cassert>
#include <optional>

#include "FreeRTOS.h"
#include "cli/cli.hpp"
#include "drivers/w25q.hpp"
#include "semphr.h"
#include "util/task_util.hpp"

namespace {
// NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables)
StaticSemaphore_t mutex_buffer;
SemaphoreHandle_t filesystem_mutex = nullptr;
// NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)

// During boot only main accesses the filesystem. Once scheduled, each public
// LittleFS call holds a priority-inheriting mutex, including USB reads.
int lock_filesystem(const lfs_config *config [[maybe_unused]]) {
  if (__get_IPSR() != 0) {
    return LFS_ERR_IO;
  }
  if (!rtos_started) {
    return 0;
  }
  taskENTER_CRITICAL();
  if (filesystem_mutex == nullptr) {
    filesystem_mutex = xSemaphoreCreateMutexStatic(&mutex_buffer);
  }
  taskEXIT_CRITICAL();
  return filesystem_mutex != nullptr && xSemaphoreTake(filesystem_mutex, portMAX_DELAY) == pdTRUE ? 0 : LFS_ERR_IO;
}

int unlock_filesystem(const lfs_config *config [[maybe_unused]]) {
  return !rtos_started || xSemaphoreGive(filesystem_mutex) == pdTRUE ? 0 : LFS_ERR_IO;
}
}  // namespace

static int w25q_lfs_read(const struct lfs_config *c, lfs_block_t block, lfs_off_t off, void *buffer, lfs_size_t size);
static int w25q_lfs_prog(const struct lfs_config *c, lfs_block_t block, lfs_off_t off, const void *buffer,
                         lfs_size_t size);
static int w25q_lfs_erase(const struct lfs_config *c, lfs_block_t block);
static int w25q_lfs_sync(const struct lfs_config *c);

constexpr uint16_t LFS_CACHE_SIZE = 512;
constexpr uint16_t LFS_LOOKAHEAD_SIZE = 512;

// NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables)
/* LFS Static Buffers */
static uint8_t read_buffer[LFS_CACHE_SIZE] = {};
static uint8_t prog_buffer[LFS_CACHE_SIZE] = {};
static uint8_t lookahead_buffer[LFS_LOOKAHEAD_SIZE] = {};

/* Shared by the recorder, CLI, and USB tasks. */
lfs_t lfs;

std::optional<lfs_config> lfs_cfg;
void init_lfs_cfg(const w25q_t *w25q_ptr) {
  /* Flash must be initialized before initializing LFS */
  assert(w25q_ptr->initialized);
  /* Blocks in LFS correspond to Sectors on W25Q chips. */
  lfs_cfg.emplace(lfs_config({// block device operations
                              .read = w25q_lfs_read,
                              .prog = w25q_lfs_prog,
                              .erase = w25q_lfs_erase,
                              .sync = w25q_lfs_sync,
                              .lock = lock_filesystem,
                              .unlock = unlock_filesystem,
                              // block device configuration
                              .read_size = w25q_ptr->page_size,
                              .prog_size = w25q_ptr->page_size,
                              .block_size = w25q_ptr->sector_size,
                              .block_count = w25q_ptr->sector_count,
                              .block_cycles = 500,
                              .cache_size = LFS_CACHE_SIZE,
                              .lookahead_size = LFS_LOOKAHEAD_SIZE,
                              .read_buffer = read_buffer,
                              .prog_buffer = prog_buffer,
                              .lookahead_buffer = lookahead_buffer}));
}

extern "C" const lfs_config *get_lfs_cfg() {
  if (!lfs_cfg.has_value()) {
    init_lfs_cfg(&w25q);
  }
  assert(lfs_cfg.has_value());
  return &(lfs_cfg.value());
};

char cwd[LFS_NAME_MAX] = {};

uint32_t flight_counter = 0;

// static uint8_t fc_file_cfg_buffer[LFS_CACHE_SIZE] = {};
// struct lfs_file_config fc_file_cfg = {.buffer = fc_file_cfg_buffer, .attr_count = 1};
lfs_file_t fc_file /* = {.cfg = &fc_file_cfg} */;
// NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)

int8_t lfs_obj_type(const char *path) {
  struct lfs_info info {};
  const int32_t stat_err = lfs_stat(&lfs, path, &info);
  if (stat_err < 0) {
    // cli_print_linef("lfs_stat failed with error: %ld", stat_err);
    return -1;
  }
  /* casting here is fine because info.type should be 0x1 (LFS_TYPE_REG) or 0x2 (LFS_TYPE_FILE) */
  return static_cast<int8_t>(info.type);
}

int lfs_ls(const char *path) {
  lfs_dir_t dir;
  int err = lfs_dir_open(&lfs, &dir, path);
  if (err != 0) {
    return err;
  }

  struct lfs_info info {};
  while (true) {
    const int res = lfs_dir_read(&lfs, &dir, &info);
    if (res < 0) {
      lfs_dir_close(&lfs, &dir);
      return res;
    }

    if (res == 0) {
      break;
    }

    switch (info.type) {
      case LFS_TYPE_REG:
        cli_print("file ");
        break;
      case LFS_TYPE_DIR:
        cli_print(" dir ");
        break;
      default:
        cli_print("   ? ");
        break;
    }

    static const char *prefixes[] = {"", "K", "M", "G"};
    if (info.type == LFS_TYPE_REG) {
      for (int i = sizeof(prefixes) / sizeof(prefixes[0]) - 1; i >= 0; i--) {
        if (info.size >= (1U << 10U * i) - 1) {
          cli_printf("%*lu%sB ", 4 - static_cast<int>(i != 0), info.size >> 10U * i, prefixes[i]);
          break;
        }
      }
    } else {
      cli_print("      ");
    }

    cli_printf("%s\n", info.name);
  }

  err = lfs_dir_close(&lfs, &dir);
  if (err != 0) {
    return err;
  }

  return 0;
}

extern "C" int32_t lfs_cnt(const char *path, enum lfs_type type) {
  if (type != LFS_TYPE_REG && type != LFS_TYPE_DIR) {
    return -1;
  }

  int32_t cnt = 0;

  lfs_dir_t dir;
  int err = lfs_dir_open(&lfs, &dir, path);
  if (err != 0) {
    return err;
  }

  struct lfs_info info {};
  /* Iterate over all the files in the current directory */
  while (true) {
    const int32_t res = lfs_dir_read(&lfs, &dir, &info);
    if (res < 0) {
      lfs_dir_close(&lfs, &dir);
      return res;
    }

    if (res == 0) {
      break;
    }

    /* Increment the counter if the type matches */
    if (info.type == type) {
      ++cnt;
    }
  }

  err = lfs_dir_close(&lfs, &dir);
  if (err != 0) {
    return err;
  }

  return cnt;
}

static int w25q_lfs_read(const struct lfs_config *c [[maybe_unused]], lfs_block_t block, lfs_off_t off, void *buffer,
                         lfs_size_t size) {
  if (w25q_read_sector(static_cast<uint8_t *>(buffer), block, off, size) == W25Q_OK) {
    return 0;
  }
  return LFS_ERR_IO;
}
static int w25q_lfs_prog(const struct lfs_config *c [[maybe_unused]], lfs_block_t block, lfs_off_t off,
                         const void *buffer, lfs_size_t size) {
  static uint32_t sync_counter = 0;
  static uint32_t sync_counter_err = 0;
  // NOLINTNEXTLINE(google-readability-casting)
  if (w25q_write_sector((uint8_t *)buffer, block, off, size) == W25Q_OK) {
    if (sync_counter % 32 == 0) {
      /* Flash the LED at certain intervals */
      HAL_GPIO_TogglePin(LED1_GPIO_Port, LED1_Pin);
    }
    ++sync_counter;
    return 0;
  }
  if (sync_counter_err % 32 == 0) {
    /* Flash the LED at certain intervals */
    HAL_GPIO_TogglePin(LED2_GPIO_Port, LED2_Pin);
  }
  ++sync_counter_err;
  return LFS_ERR_IO;
}
static int w25q_lfs_erase(const struct lfs_config *c [[maybe_unused]], lfs_block_t block) {
  if (w25q_sector_erase(block) == W25Q_OK) {
    return 0;
  }
  return LFS_ERR_IO;
}
static int w25q_lfs_sync(const struct lfs_config *c [[maybe_unused]]) { return 0; }

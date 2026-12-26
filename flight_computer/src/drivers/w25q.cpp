/// Copyright (C) 2020, 2026 Control and Telemetry Systems GmbH
///
/// SPDX-License-Identifier: GPL-3.0-or-later

#include "drivers/w25q.hpp"
#include <algorithm>

#include "util/task_util.hpp"

// NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables)
w25q_t w25q{};

// NOLINTBEGIN(cppcoreguidelines-macro-usage)
/* Settings */
#define W25Q_CMD_JEDEC_ID               0x9F
#define W25Q_CMD_WRITE_ENABLE           0x06
#define W25Q_CMD_ENTER_4_BYTE_ADDR_MODE 0xB7

/* Status registers */
#define W25Q_CMD_READ_STATUS_REG1 0x05
#define W25Q_CMD_READ_STATUS_REG2 0x35
#define W25Q_CMD_READ_STATUS_REG3 0x15

/* Erasure commands */
#define W25Q_CMD_SECTOR_ERASE_4_BYTE_ADDR    0x21
#define W25Q_CMD_SECTOR_ERASE_3_BYTE_ADDR    0x20
#define W25Q_CMD_BLOCK_ERASE_32K             0x52
#define W25Q_CMD_BLOCK_ERASE_64K_4_BYTE_ADDR 0xDC
#define W25Q_CMD_BLOCK_ERASE_64K_3_BYTE_ADDR 0xD8
#define W25Q_CMD_CHIP_ERASE                  0xC7

#define W25Q_CMD_FAST_READ_3_BYTE_ADDR    0x0B
#define W25Q_CMD_FAST_READ_4_BYTE_ADDR    0x0C
#define W25Q_CMD_PAGE_PROGRAM_3_BYTE_ADDR 0x02
#define W25Q_CMD_PAGE_PROGRAM_4_BYTE_ADDR 0x12

/* Status register 1 flash busy bit */
#define W25Q_STATUS_REG1_BUSY 0x01U
/* Status register 1 write enabled bit */
#define W25Q_STATUS_REG1_WEL 0x02U
// NOLINTEND(cppcoreguidelines-macro-usage)

namespace {

// Engineering deadlines in HAL milliseconds. The long chip erase is only used by explicit maintenance.
constexpr uint32_t kSpiMs = 100;
constexpr uint32_t kProgramMs = 100;
constexpr uint32_t kSectorMs = 2000;
constexpr uint32_t kBlockMs = 10000;
constexpr uint32_t kChipMs = 300000;

// LittleFS serializes filesystem accesses. Fail fast if a raw diagnostic overlaps a flash operation.
struct Operation {
  Operation() = default;
  Operation(const Operation &) = delete;
  Operation &operator=(const Operation &) = delete;
  Operation(Operation &&) = delete;
  Operation &operator=(Operation &&) = delete;

  const bool acquired{w25q.lock.exchange(1) == 0};
  ~Operation() {
    if (acquired) {
      w25q.lock = 0;
    }
  }
};

struct ChipSelect {
  ChipSelect(const ChipSelect &) = delete;
  ChipSelect &operator=(const ChipSelect &) = delete;
  ChipSelect(ChipSelect &&) = delete;
  ChipSelect &operator=(ChipSelect &&) = delete;
  ChipSelect() { HAL_GPIO_WritePin(FLASH_CS_GPIO_Port, FLASH_CS_Pin, GPIO_PIN_RESET); }
  ~ChipSelect() { HAL_GPIO_WritePin(FLASH_CS_GPIO_Port, FLASH_CS_Pin, GPIO_PIN_SET); }
};

bool transmit(uint8_t data) { return HAL_SPI_Transmit(&FLASH_SPI_HANDLE, &data, 1, kSpiMs) == HAL_OK; }

bool send_command(uint8_t cmd) {
  const ChipSelect select;
  return transmit(cmd);
}

bool send_address(uint32_t address) {
  uint8_t bytes[] = {static_cast<uint8_t>(address >> 24U), static_cast<uint8_t>(address >> 16U),
                     static_cast<uint8_t>(address >> 8U), static_cast<uint8_t>(address)};
  return w25q.needs_4_byte_addressing ? HAL_SPI_Transmit(&FLASH_SPI_HANDLE, bytes, 4, kSpiMs) == HAL_OK
                                      : HAL_SPI_Transmit(&FLASH_SPI_HANDLE, &bytes[1], 3, kSpiMs) == HAL_OK;
}

w25q_status_e read_register(uint8_t command, uint8_t *data, uint16_t size) {
  const ChipSelect select;
  if (!transmit(command)) {
    return W25Q_ERR_TRANSMIT_CMD;
  }
  return HAL_SPI_Receive(&FLASH_SPI_HANDLE, data, size, kSpiMs) == HAL_OK ? W25Q_OK : W25Q_ERR_RECEIVE;
}

w25q_status_e read_id(uint32_t *id) {
  uint8_t bytes[3]{};
  const auto result = read_register(W25Q_CMD_JEDEC_ID, bytes, sizeof(bytes));
  if (result == W25Q_OK) {
    *id = (uint32_t{bytes[0]} << 16U) | (uint32_t{bytes[1]} << 8U) | bytes[2];
  }
  return result;
}

w25q_status_e wait_ready(uint32_t timeout_ms) {
  const auto start = HAL_GetTick();
  uint8_t status{};
  for (;;) {
    const auto result = read_register(W25Q_CMD_READ_STATUS_REG1, &status, 1);
    if (result != W25Q_OK) {
      return result;
    }
    if ((status & W25Q_STATUS_REG1_BUSY) == 0) {
      w25q.may_be_busy = false;
      return W25Q_OK;
    }
    w25q.may_be_busy = true;
    if (HAL_GetTick() - start >= timeout_ms) {
      return W25Q_ERR_TIMEOUT;
    }
    // HAL delay at boot, scheduler delay once the kernel is running.
    sysDelay(1);
  }
}

w25q_status_e enable_write() {
  const auto ready = wait_ready(kSectorMs);
  if (ready != W25Q_OK) {
    return ready;
  }
  if (!send_command(W25Q_CMD_WRITE_ENABLE)) {
    return W25Q_ERR_TRANSMIT_CMD;
  }
  uint8_t status{};
  const auto result = read_register(W25Q_CMD_READ_STATUS_REG1, &status, 1);
  if (result != W25Q_OK) {
    return result;
  }
  if ((status & (W25Q_STATUS_REG1_WEL | W25Q_STATUS_REG1_BUSY)) != W25Q_STATUS_REG1_WEL) {
    return W25Q_ERR_WRITE_ENABLE;
  }
  w25q.may_be_busy = true;
  return W25Q_OK;
}

w25q_status_e erase(uint8_t command, uint32_t idx, uint32_t size, uint32_t timeout_ms) {
  const Operation operation;
  if (!operation.acquired) {
    return W25Q_ERR_BUSY;
  }
  if (!w25q.initialized || (size != 0 && idx >= w25q.capacity_in_kilobytes * 1024U / size)) {
    return W25Q_ERR_INVALID_PARAM;
  }
  const auto result = enable_write();
  if (result != W25Q_OK) {
    return result;
  }
  {
    const ChipSelect select;
    if (!transmit(command) || (size != 0 && !send_address(idx * size))) {
      return W25Q_ERR_TRANSMIT_CMD;
    }
  }
  return wait_ready(timeout_ms);
}

w25q_status_e write_page(uint8_t *buf, uint32_t addr, uint16_t count) {
  const auto result = enable_write();
  if (result != W25Q_OK) {
    return result;
  }
  {
    const ChipSelect select;
    if (!transmit(w25q.needs_4_byte_addressing ? W25Q_CMD_PAGE_PROGRAM_4_BYTE_ADDR
                                               : W25Q_CMD_PAGE_PROGRAM_3_BYTE_ADDR) ||
        !send_address(addr)) {
      return W25Q_ERR_TRANSMIT_CMD;
    }
    if (HAL_SPI_Transmit(&FLASH_SPI_HANDLE, buf, count, kSpiMs) != HAL_OK) {
      return W25Q_ERR_TRANSMIT;
    }
  }
  return wait_ready(kProgramMs);
}

w25q_status_e read_page(uint8_t *buf, uint32_t addr, uint16_t count) {
  if (w25q.may_be_busy) {
    const auto result = wait_ready(kSectorMs);
    if (result != W25Q_OK) {
      return result;
    }
  }
  const ChipSelect select;
  if (!transmit(w25q.needs_4_byte_addressing ? W25Q_CMD_FAST_READ_4_BYTE_ADDR : W25Q_CMD_FAST_READ_3_BYTE_ADDR) ||
      !send_address(addr) || !transmit(0)) {
    return W25Q_ERR_TRANSMIT_CMD;
  }
  return HAL_SPI_Receive(&FLASH_SPI_HANDLE, buf, count, kSpiMs) == HAL_OK ? W25Q_OK : W25Q_ERR_RECEIVE;
}

using PageOp = w25q_status_e (*)(uint8_t *, uint32_t, uint16_t);

// Require an exact, nonempty range. Never truncate a request and return success.
w25q_status_e transfer(PageOp op, uint8_t *buf, uint32_t index, uint32_t unit, uint32_t offset, uint32_t count) {
  const Operation operation;
  if (!operation.acquired) {
    return W25Q_ERR_BUSY;
  }
  if (!w25q.initialized || buf == nullptr || unit == 0 || index >= w25q.capacity_in_kilobytes * 1024U / unit ||
      offset >= unit || count == 0 || count > unit - offset) {
    return W25Q_ERR_INVALID_PARAM;
  }
  uint32_t address = index * unit + offset;
  while (count > 0) {
    const auto chunk = static_cast<uint16_t>(std::min(count, w25q.page_size - address % w25q.page_size));
    const auto result = op(buf, address, chunk);
    if (result != W25Q_OK) {
      return result;
    }
    address += chunk;
    buf += chunk;
    count -= chunk;
  }
  return W25Q_OK;
}

}  // namespace

w25q_status_e w25q_init() {
  const Operation operation;
  if (!operation.acquired) {
    return W25Q_ERR_BUSY;
  }
  w25q.initialized = false;
  HAL_GPIO_WritePin(FLASH_CS_GPIO_Port, FLASH_CS_Pin, GPIO_PIN_SET);
  sysDelay(100);
  const auto ready = wait_ready(kSectorMs);
  if (ready != W25Q_OK) {
    return ready;
  }
  uint32_t id{};
  const auto result = read_id(&id);
  if (result != W25Q_OK) {
    return result;
  }

  // Preserve the supported 0x40xx family, including the non-contiguous 512 Mbit code.
  const uint32_t part = id & 0xffffU;
  if (part == 0x4020) {
    w25q.id = W25Q512;
  } else if (part >= 0x4011 && part <= 0x4019) {
    w25q.id = static_cast<w25q_id_e>(part - 0x4010);
  } else {
    return W25Q_ERR_INIT;
  }
  w25q.block_count = 1U << w25q.id;
  w25q.sector_count = w25q.block_count * 16;
  w25q.page_count = (w25q.sector_count * w25q.sector_size) / w25q.page_size;
  w25q.block_size = w25q.sector_size * 16;
  w25q.capacity_in_kilobytes = (w25q.sector_count * w25q.sector_size) / 1024;
  w25q.needs_4_byte_addressing = w25q.id >= W25Q256;
  if (w25q.needs_4_byte_addressing && !send_command(W25Q_CMD_ENTER_4_BYTE_ADDR_MODE)) {
    return W25Q_ERR_TRANSMIT_CMD;
  }
  w25q.initialized = true;
  return W25Q_OK;
}

w25q_status_e w25q_read_id(uint32_t *device_id) {
  if (device_id == nullptr) {
    return W25Q_ERR_INVALID_PARAM;
  }
  const Operation operation;
  return operation.acquired ? read_id(device_id) : W25Q_ERR_BUSY;
}

w25q_status_e w25q_read_status_reg(uint8_t reg, uint8_t *value) {
  constexpr uint8_t kCommands[]{W25Q_CMD_READ_STATUS_REG1, W25Q_CMD_READ_STATUS_REG2, W25Q_CMD_READ_STATUS_REG3};
  if (reg < 1 || reg > 3 || value == nullptr) {
    return W25Q_ERR_INVALID_PARAM;
  }
  const Operation operation;
  return operation.acquired ? read_register(kCommands[reg - 1], value, 1) : W25Q_ERR_BUSY;
}

w25q_status_e w25q_sector_erase(uint32_t idx) {
  return erase(w25q.needs_4_byte_addressing ? W25Q_CMD_SECTOR_ERASE_4_BYTE_ADDR : W25Q_CMD_SECTOR_ERASE_3_BYTE_ADDR,
               idx, w25q.sector_size, kSectorMs);
}

w25q_status_e w25q_block_erase_32k(uint32_t idx) { return erase(W25Q_CMD_BLOCK_ERASE_32K, idx, 32UL * 1024, kBlockMs); }

w25q_status_e w25q_block_erase_64k(uint32_t idx) {
  return erase(
      w25q.needs_4_byte_addressing ? W25Q_CMD_BLOCK_ERASE_64K_4_BYTE_ADDR : W25Q_CMD_BLOCK_ERASE_64K_3_BYTE_ADDR, idx,
      w25q.block_size, kBlockMs);
}

w25q_status_e w25q_chip_erase() { return erase(W25Q_CMD_CHIP_ERASE, 0, 0, kChipMs); }

bool w25q_is_sector_empty(uint32_t sector_idx) {
  uint8_t buf[32]{};
  for (uint32_t offset = 0; offset < w25q.sector_size; offset += sizeof(buf)) {
    if (w25q_read_sector(buf, sector_idx, offset, sizeof(buf)) != W25Q_OK) {
      return false;
    }
    for (const uint8_t byte : buf) {
      if (byte != 0xff) {
        return false;
      }
    }
  }
  return true;
}

w25q_status_e w25qxx_write_page(uint8_t *buf, uint32_t page, uint32_t offset, uint32_t count) {
  return transfer(write_page, buf, page, w25q.page_size, offset, count);
}

w25q_status_e w25q_write_page(uint8_t *buf, uint32_t address, uint16_t count) {
  return w25qxx_write_page(buf, address / w25q.page_size, address % w25q.page_size, count);
}

w25q_status_e w25qxx_read_page(uint8_t *buf, uint32_t page, uint32_t offset, uint32_t count) {
  return transfer(read_page, buf, page, w25q.page_size, offset, count);
}

w25q_status_e w25q_write_sector(uint8_t *buf, uint32_t sector, uint32_t offset, uint32_t count) {
  return transfer(write_page, buf, sector, w25q.sector_size, offset, count);
}

w25q_status_e w25q_read_sector(uint8_t *buf, uint32_t sector, uint32_t offset, uint32_t count) {
  return transfer(read_page, buf, sector, w25q.sector_size, offset, count);
}

w25q_status_e w25q_write_buffer(uint8_t *buf, uint32_t address, uint32_t count) {
  return transfer(write_page, buf, 0, w25q.capacity_in_kilobytes * 1024U, address, count);
}

w25q_status_e w25q_read_buffer(uint8_t *buf, uint32_t address, uint32_t count) {
  return transfer(read_page, buf, 0, w25q.capacity_in_kilobytes * 1024U, address, count);
}

uint32_t w25q_sector_to_page(uint32_t sector_idx) { return (sector_idx * w25q.sector_size) / w25q.page_size; }

uint32_t w25q_block_to_page(uint32_t block_idx) { return (block_idx * w25q.block_size) / w25q.page_size; }

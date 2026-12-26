/// Copyright (C) 2026 Control and Telemetry Systems GmbH
///
/// SPDX-License-Identifier: GPL-3.0-or-later

#include <algorithm>
#include <cassert>
#include <cstdio>
#include <cstring>
#include <vector>

#include "drivers/w25q.hpp"
#include "flash/lfs_custom.hpp"
#include "init/system.hpp"
#include "semphr.h"
#include "util/task_util.hpp"

namespace {
std::vector<uint8_t> memory(16 * 1024 * 1024, 0xff);
uint32_t tick = 0;
bool selected = false;
uint8_t cmd = 0;
uint32_t addr = 0;
bool enabled = false;
unsigned busy = 0;
unsigned writes = 0;
unsigned erases = 0;
unsigned spi_calls = 0;
unsigned fail_call = 0;
bool stuck_busy = false;
bool ignore_wren = false;
bool fail_reads = false;

void released() {
  assert(!selected);
  assert(w25q.lock == 0);
}
}  // namespace

uint32_t HAL_GetTick() { return tick; }
void sysDelay(uint32_t ms) { tick += ms; }
void HAL_GPIO_WritePin(int port, int pin, int state) {
  assert(port == FLASH_CS_GPIO_Port && pin == FLASH_CS_Pin);
  if (state == GPIO_PIN_RESET) {
    assert(!selected);
    selected = true;
    cmd = 0;
  } else {
    selected = false;
  }
}

int HAL_SPI_Transmit(int*, uint8_t* data, uint16_t n, uint32_t) {
  assert(selected);
  if (++spi_calls == fail_call) {
    return HAL_ERROR;
  }
  if (cmd == 0) {
    assert(n == 1);
    cmd = *data;
    if (cmd == 0x06 && !ignore_wren) {
      enabled = true;
    }
  } else if (n == 3) {
    addr = (uint32_t{data[0]} << 16) | (uint32_t{data[1]} << 8) | data[2];
    if (cmd == 0x20) {
      assert(enabled && addr + 4096 <= memory.size());
      std::fill_n(&memory[addr], 4096, 0xff);
      enabled = false;
      ++erases;
      busy = 3;
    }
  } else if (cmd == 0x02) {
    assert(enabled && addr + n <= memory.size() && n + addr % 256 <= 256);
    for (unsigned i = 0; i < n; ++i) {
      memory[addr + i] &= data[i];
    }
    ++writes;
    enabled = false;
    busy = 2;
  } else {
    assert(cmd == 0x0b && n == 1);  // Dummy byte in a fast read.
  }
  return HAL_OK;
}

int HAL_SPI_Receive(int*, uint8_t* data, uint16_t n, uint32_t) {
  assert(selected);
  if (++spi_calls == fail_call) {
    return HAL_ERROR;
  }
  if (cmd == 0x05) {
    assert(n == 1);
    *data = (enabled ? 2 : 0) | ((stuck_busy || busy) ? 1 : 0);
    if (busy) {
      --busy;
    }
  } else if (cmd == 0x9f) {
    assert(n == 3);
    data[0] = 0xef;
    data[1] = 0x40;
    data[2] = 0x18;
  } else {
    assert(cmd == 0x0b && addr + n <= memory.size());
    if (fail_reads) {
      return HAL_ERROR;
    }
    memcpy(data, &memory[addr], n);
  }
  return HAL_OK;
}

#include "usb/msc/emfat_file.cpp"
extern "C" int32_t tud_msc_read10_cb(uint8_t lun,uint32_t lba,uint32_t off,void* buf,uint32_t size);
int main() {
  // Initialization must exit cleanly on a disconnected flash or unavailable status.
  fail_call = 1;
  assert(!init_storage() && !storage_ready());
  released();
  stuck_busy = true;
  tick = UINT32_MAX - 600;
  assert(!init_storage() && !storage_ready() && tick < 2500);
  released();
  stuck_busy = false;
  assert(!init_storage() && !storage_ready());  // Blank chip never formats itself.
  assert(w25q.id == W25Q128 && w25q.sector_count == 4096 && !writes && !erases);
  const auto* cfg = get_lfs_cfg();

  uint8_t buf[512]{};
  memset(buf, 0xa5, sizeof(buf));
  // Inject failures at every SPI operation in the program path, including late busy polls.
  spi_calls = fail_call = 0;
  assert(cfg->prog(cfg, 7, 0, buf, 256) == 0);
  const unsigned program_calls = spi_calls;
  for (unsigned at = 1; at <= program_calls; ++at) {
    busy = 0;
    enabled = false;
    spi_calls = 0;
    fail_call = at;
    assert(cfg->prog(cfg, 7, 0, buf, 256) == LFS_ERR_IO);
    released();
  }
  spi_calls = 0;
  busy = 0;
  fail_call = program_calls + 8;  // Second page payload.
  const auto before_write = writes;
  assert(cfg->prog(cfg, 7, 0, buf, sizeof(buf)) == LFS_ERR_IO);
  assert(writes == before_write + 1);
  released();
  enabled = false;
  ignore_wren = true;
  assert(cfg->erase(cfg, 7) == LFS_ERR_IO && erases == 0);
  ignore_wren = false;
  assert(cfg->erase(cfg, 7) == 0 && erases == 1);
  assert(w25q_write_sector(buf, 7, 4000, sizeof(buf)) == W25Q_ERR_INVALID_PARAM);
  assert(w25q_read_sector(buf, 4096, 0, 256) == W25Q_ERR_INVALID_PARAM);
  assert(w25q_write_buffer(buf, 7 * 4096 + 3900, 512) == W25Q_OK);
  uint8_t readback[512]{};
  assert(w25q_read_buffer(readback, 7 * 4096 + 3900, 512) == W25Q_OK);
  assert(memcmp(readback, buf, 512) == 0);
  spi_calls = 0;
  fail_call = 8;
  assert(cfg->read(cfg, 7, 0, buf, sizeof(buf)) == LFS_ERR_IO);
  released();

  // Provision an existing filesystem in simulated RAM only.
  assert(lfs_format(&lfs, cfg) == 0);
  assert(lfs_mount(&lfs, cfg) == 0);
  lfs_file_t counter;
  uint32_t value = 42;
  assert(lfs_file_open(&lfs, &counter, "flight_counter", LFS_O_WRONLY | LFS_O_CREAT) == 0);
  assert(lfs_file_write(&lfs, &counter, &value, 1) == 1);
  assert(lfs_file_close(&lfs, &counter) == 0);
  assert(lfs_unmount(&lfs) == 0);
  const auto original = memory;
  fail_reads = true;
  assert(!init_storage() && !storage_ready() && memory == original);
  fail_reads = false;
  assert(!init_storage() && !storage_ready() && memory == original);  // Short counter.
  assert(lfs_mount(&lfs, cfg) == 0);
  assert(lfs_file_open(&lfs, &counter, "flight_counter", LFS_O_WRONLY) == 0);
  assert(lfs_file_write(&lfs, &counter, &value, 4) == 4);
  assert(lfs_file_close(&lfs, &counter) == 0);
  assert(lfs_unmount(&lfs) == 0);
  assert(init_storage() && storage_ready() && flight_counter == 42);
  assert(!mutex_takes);
  rtos_started = true;
  lfs_info info{};
  assert(lfs_stat(&lfs, "flights", &info) == 0 && info.type == LFS_TYPE_DIR);
  ipsr = 1;
  assert(lfs_stat(&lfs, "flights", &info) == LFS_ERR_IO);
  ipsr = 0;
  assert(lfs_stat(&lfs, "configs", &info) == 0 && mutex_takes == 2);
  char name[48];
  unsigned char body[700]{};
  memset(body,0x5a,sizeof body);
  for (unsigned i=300;i<=350;i++) {
    for(auto fmt:{"flights/flight_%05u","stats/stats_%05u.txt"}) {
      snprintf(name,sizeof name,fmt,i);
      assert(lfs_file_open(&lfs,&counter,name,LFS_O_WRONLY|LFS_O_CREAT)==0);
      assert(lfs_file_write(&lfs,&counter,body,sizeof body)==sizeof body);
      assert(lfs_file_close(&lfs,&counter)==0);
    }
  }
  assert(emfat_init_files() && emfat.priv.num_entries==102);
  assert(entries[2].lfs_flight_idx==300 && entries[101].lfs_flight_idx==349);
  unsigned char sector[512];
  auto base=emfat.priv.root_lba+(entries[2].priv.first_clust-2)*8;
  assert(tud_msc_read10_cb(0,base+1,0,sector,512)==512);
  for(unsigned i=0;i<512;i++) assert(sector[i]==(i<188?0x5a:0));
  assert(lfs.mlist==nullptr);
  fail_reads=true;
  assert(tud_msc_read10_cb(0,base,0,sector,512)==-1);
  for(auto b:sector) assert(b==0);
  assert(lfs.mlist==nullptr);
  fail_reads=false;
  emfat_invalidate_files();
  assert(tud_msc_read10_cb(0,base,0,sector,512)==-1);
  assert(emfat_init_files());
  assert(tud_msc_read10_cb(0,base,0,sector,512)==512);
  assert(storage_usb_begin());
  assert(!begin_maintenance());
  storage_usb_end();
  assert(begin_maintenance());
  assert(!storage_ready() && !storage_usb_begin());
  end_maintenance();
  assert(init_storage() && storage_ready());
  assert(lfs_unmount(&lfs)==0);
  puts("USB catalog capacity, >255 file number, read error, no handle, EOF padding, invalidation and retry passed.");
  released();
  printf("Flash checks passed, including %u program transfer faults and boot preservation.\n", program_calls);
}

// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <assert.h>
#include <stdint.h>

extern "C" {
inline uint32_t SystemCoreClock = 96000000;
}
struct MockDebug {
  uint32_t DEMCR;
};
inline MockDebug debug_registers{};
struct MockDwt {
  uint32_t CTRL, CYCCNT;
};
inline MockDwt dwt_registers{};

#define CoreDebug                  (&debug_registers)
#define DWT                        (&dwt_registers)
#define CoreDebug_DEMCR_TRCENA_Msk (1u << 24)
#define DWT_CTRL_CYCCNTENA_Msk     1u

inline uint32_t primask;
inline uint32_t __get_PRIMASK(void) { return primask; }
inline void __disable_irq(void) { primask = 1; }
inline void __set_PRIMASK(uint32_t mask) {
  assert(primask == 1);
  primask = mask;
}
void __DMB(void);

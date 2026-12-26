/// Copyright (C) 2020, 2026 Control and Telemetry Systems GmbH
///
/// SPDX-License-Identifier: GPL-3.0-or-later

#include "tasks/task_peripherals.hpp"
#include <atomic>

#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "config/globals.hpp"
#include "flash/recorder.hpp"
#include "task.h"
#include "util/actions.hpp"
#include "util/error_handler.hpp"
#include "util/log.h"
#include "util/types.hpp"

const uint32_t EVENT_QUEUE_SIZE = 16;

namespace {
// Admission state is shared by the timer, telemetry and flight tasks.
// NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables)
uint32_t session_counter{};
std::atomic<uint32_t> armed_session{0};
uint32_t delivered{};
// NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)

bool current(const peripheral_event_t& request) {
  return request.session == 0 ? flight_mode_active : test_mode_active && request.session == armed_session;
}

// All producers run in task context. Serialize the nonblocking put and its
// acknowledgement so the timer service and FSM cannot admit a duplicate.
osStatus_t enqueue(peripheral_event_t request, bool unique, bool timer) {
  if (request.event >= NUM_EVENTS) {
    return osErrorParameter;
  }
  const int32_t lock = osKernelLock();
  if (lock < 0) {
    return osError;
  }
  osStatus_t result = osOK;
  const bool custom = request.event == EV_CUSTOM_1 || request.event == EV_CUSTOM_2;
  const uint32_t bit = 1U << request.event;
  if (!current(request) || (timer && flight_mode_active && (delivered & (1U << EV_READY)) == 0)) {
    result = osErrorResource;
  } else if (!unique || (delivered & bit) == 0) {
    // Leave one place for each non-repeatable phase even during a custom-event loop.
    if (flight_mode_active && custom && osMessageQueueGetSpace(event_queue) <= EV_TOUCHDOWN + 1U) {
      result = osErrorResource;
    } else {
      result = osMessageQueuePut(event_queue, &request, 0U, 0U);
      if (result == osOK && unique && !custom) {
        delivered = request.event == EV_TOUCHDOWN ? UINT32_MAX : delivered | bit;
      }
    }
  }
  if (lock == 0) {
    osKernelUnlock();
  }
  if (result != osOK) {
    add_error(CATS_ERR_EVENT);
  }
  return result;
}

void start_timers(const peripheral_event_t& request) {
  for (auto& timer : ev_timers) {
    if (timer.timer_id == nullptr || request.event != timer.timer_init_event) {
      continue;
    }
    // Do not reuse a pending callback's identity across test sessions.
    const int32_t lock = osKernelLock();
    if (lock < 0) {
      add_error(CATS_ERR_EVENT);
      continue;
    }
    const bool available = timer.test_session == 0 || timer.test_session == request.session;
    bool started = false;
    if (current(request) && available) {
      const uint32_t old = timer.test_session;
      timer.test_session = request.session;
      started = osTimerStart(timer.timer_id, timer.timer_duration_ticks) == osOK;
      if (!started) {
        timer.test_session = old;
      }
    }
    if (lock == 0) {
      osKernelUnlock();
    }
    if (!started) {
      add_error(CATS_ERR_EVENT);
    }
  }
}
}  // namespace

uint32_t active_test_session() { return armed_session.load(); }

void set_test_session_armed(bool armed) {
  if (!test_mode_active) {
    return;
  }
  taskENTER_CRITICAL();
  if (!armed) {
    armed_session = 0;
    HAL_GPIO_WritePin(PYRO_EN_GPIO_Port, PYRO_EN_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(PYRO1_GPIO_Port, PYRO1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(PYRO2_GPIO_Port, PYRO2_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(IO1_GPIO_Port, IO1_Pin, GPIO_PIN_RESET);
  } else if (armed_session == 0) {
    if (++session_counter == 0) {
      ++session_counter;
    }
    armed_session = session_counter;
    HAL_GPIO_WritePin(PYRO_EN_GPIO_Port, PYRO_EN_Pin, GPIO_PIN_SET);
  }
  taskEXIT_CRITICAL();
}

osStatus_t trigger_event(cats_event_e ev, bool event_unique) {
  if (event_unique != flight_mode_active) {
    return osErrorResource;
  }
  return enqueue({ev, event_unique ? 0U : active_test_session()}, event_unique, false);
}

osStatus_t trigger_timer_event(cats_event_e event, uint32_t session) {
  return enqueue({event, session}, session == 0, true);
}

namespace task {

// NOLINTNEXTLINE(readability-convert-member-functions-to-static) Task entry point.
[[noreturn]] void Peripherals::Run() noexcept {
  peripheral_event_t request{};
  while (true) {
    if (osMessageQueueGet(event_queue, &request, nullptr, osWaitForever) != osOK || request.event >= NUM_EVENTS ||
        event_action_map == nullptr || !current(request)) {
      continue;
    }

    const auto event = request.event;
    start_timers(request);
    // Only the flight READY transition may supply power in normal operation.
    if (flight_mode_active && event == EV_READY) {
      HAL_GPIO_WritePin(PYRO_EN_GPIO_Port, PYRO_EN_Pin, GPIO_PIN_SET);
    }

    const auto& entry = event_action_map[event];
    if (entry.num_actions == 0) {
      event_info_t info = {.event = event, .action = {ACT_NO_OP}};
      record(osKernelGetTickCount(), EVENT_INFO, &info);
    }
    for (uint32_t i = 0; i < entry.num_actions && current(request); ++i) {
      const auto timestamp = osKernelGetTickCount();
      const auto& action = entry.action_list[i];
      if (action.action >= NUM_ACTION_FUNCTIONS || action_table[action.action] == nullptr) {
        add_error(CATS_ERR_EVENT);
        break;
      }
      const auto run = action_table[action.action];
      // Revalidate immediately before touching a test output. Never hold
      // the critical section across a delay or a recorder command.
      if (request.session != 0 && action.action != ACT_OS_DELAY && action.action != ACT_SET_RECORDER_STATE) {
        taskENTER_CRITICAL();
        const bool executed = current(request) && run(action.action_arg);
        taskEXIT_CRITICAL();
        if (!executed) {
          break;
        }
      } else if (request.session == 0 || action.action == ACT_OS_DELAY) {
        if (!run(action.action_arg) && action.action == ACT_SET_RECORDER_STATE) {
          add_error(CATS_ERR_STORAGE);
        }
      }
      event_info_t info = {.event = event, .action = action};
      record(timestamp, EVENT_INFO, &info);
    }
  }
}
}  // namespace task

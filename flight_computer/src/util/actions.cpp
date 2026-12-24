/// Copyright (C) 2020, 2026 Control and Telemetry Systems GmbH
///
/// SPDX-License-Identifier: GPL-3.0-or-later

#include "util/actions.hpp"

#include "config/cats_config.hpp"
#include "config/globals.hpp"
#include "drivers/servo.hpp"
#include "target.hpp"

// NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables)
extern driver::Servo* global_servo1;
extern driver::Servo* global_servo2;
// NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)

bool no_action_function(__attribute__((unused)) int16_t bummer);

bool os_delay(int16_t ticks);

bool high_current_channel_one(int16_t state);
bool high_current_channel_two(int16_t state);

bool low_level_channel_one(int16_t state);

bool servo_channel_one(int16_t position);
bool servo_channel_two(int16_t position);

const peripheral_act_fp action_table[NUM_ACTION_FUNCTIONS] = {
    no_action_function,    os_delay,          high_current_channel_one, high_current_channel_two,
    low_level_channel_one, servo_channel_one, servo_channel_two,        set_recorder_state};

bool no_action_function(__attribute__((unused)) int16_t bummer) {
  // Sucks to be here...
  // it seems like someone didn't configure the actions right
  return false;
}

/* Be careful when setting these delays, right now the peripheral
 * task will sleep until this delay is finished, meaning that it
 * won't read from the queue until the delay is done. If you set too
 * long of a delay you might execute the next event too late, even
 * if the event came at the right time.
 *
 * Right now this is considered a feature and not a bug since we
 * assume the users know what they are doing when setting up these
 * delays. */
bool os_delay(int16_t ticks) {
  if (ticks > 0) {
    osDelay(static_cast<uint32_t>(ticks));
    return true;
  }
  return false;
}

// High current outputs for pyros, valves etc.
bool high_current_channel_one(int16_t state) {
  if constexpr (NUM_PYRO > 0) {
    if (state == 0 || state == 1) {
      HAL_GPIO_WritePin(PYRO1_GPIO_Port, PYRO1_Pin, static_cast<GPIO_PinState>(state));
      return true;
    }
  }
  return false;
}

bool high_current_channel_two(int16_t state) {
  if constexpr (NUM_PYRO > 1) {
    if (state == 0 || state == 1) {
      HAL_GPIO_WritePin(PYRO2_GPIO_Port, PYRO2_Pin, static_cast<GPIO_PinState>(state));
      return true;
    }
  }
  return false;
}

// Low level (3.3V) outputs

bool low_level_channel_one(int16_t state) {
  if constexpr (NUM_LOW_LEVEL_IO > 0) {
    if (state == 0 || state == 1) {
      HAL_GPIO_WritePin(IO1_GPIO_Port, IO1_Pin, static_cast<GPIO_PinState>(state));
      return true;
    }
  }
  return false;
}

// Servo Outputs

bool servo_channel_one(int16_t position) {
  if (global_servo1 == nullptr) {
    return false;
  }
  if (position >= 0 && position <= 1000) {
    global_servo1->SetPosition(position);
    return true;
  }
  return false;
}

bool servo_channel_two(int16_t position) {
  if (global_servo2 == nullptr) {
    return false;
  }
  if (position >= 0 && position <= 1000) {
    global_servo2->SetPosition(position);
    return true;
  }
  return false;
}

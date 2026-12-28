// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later
// One process per flight resets the firmware's task singletons and function statics.
#include <ucontext.h>

#include <algorithm>
#include <array>
#include <bit>
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <vector>

#include "../profile.hpp"
#include "../replay.hpp"
#include "../trace.h"
#include "config/globals.hpp"
#include "flash/lfs_custom.hpp"
#include "init/config.hpp"
#include "tasks/task_flight_fsm.hpp"
#include "tasks/task_peripherals.hpp"
#include "util/task_util.hpp"

namespace {
[[noreturn]] void fail(const char* reason) {
  std::fprintf(stderr, "vega-native: %s\n", reason);
  std::exit(2);
}

FILE* open_csv(const char* path, const char* header) {
  if (!path) return nullptr;
  FILE* file = std::fopen(path, "w");
  if (!file) fail("cannot open CSV output");
  std::fprintf(file, "%s\n", header);
  return file;
}

static_assert(std::endian::native == std::endian::little && sizeof(vi16_t) == 6);
static_assert(sysGetTickFreq() == 1000 && CONTROL_SAMPLING_FREQ == 100);
replay::Sample frame{};
uint32_t now{}, phase{}, errors{}, pins{};
float peak_height{}, peak_velocity{};
bool capture_servos{};
FILE* marks{};

using Timeline = std::vector<std::pair<uint32_t, uint32_t>>;
Timeline phases, queued, events, outputs, settings;
std::array<Timeline, 2> servos;
void print_timeline(const char* name, const Timeline& entries) {
  std::printf(",\"%s\":[", name);
  bool first = true;
  for (const auto& [time, value] : entries) {
    std::printf("%s[%u,%u]", first ? "" : ",", time, value);
    first = false;
  }
  std::printf("]");
}

// All five tasks have equal priority. At equal wake times use creation order.
// This is a deterministic functional schedule, not a model of MCU execution time.
struct TaskContext {
  ucontext_t context{};
  std::array<char, 64 * 1024> stack{};
  uint8_t id{};
  osThreadFunc_t entry{};
  void* arg{};
  uint32_t wake{};
};
ucontext_t scheduler{};
std::array<TaskContext, 5> tasks{};
size_t task_count{};
TaskContext* active{};
TaskContext* queue_waiter{};
std::deque<cats_event_e> queue;

// Vega uses at most four one-shot timers. At equal wake times the lower
// priority timer service follows the normal tasks, then uses start order.
struct Timer {
  osTimerFunc_t callback{};
  void* arg{};
  uint32_t due{UINT32_MAX};
  uint32_t order{};
};
std::array<Timer, NUM_TIMERS> timers{};
uint32_t timer_order{};

void enter_task() {
  active->entry(active->arg);
  fail("a flight task returned");
}

void run_until(uint32_t deadline) {
  while (true) {
    active = nullptr;
    for (auto& task : tasks) {
      if (task.entry && task.wake <= deadline && (!active || task.wake < active->wake)) active = &task;
    }
    Timer* next = nullptr;
    for (auto& timer : timers) {
      if (timer.due > deadline || (active && active->wake <= timer.due)) continue;
      if (!next || timer.due < next->due || (timer.due == next->due && timer.order < next->order)) next = &timer;
    }
    if (next) {
      now = next->due;
      next->due = UINT32_MAX;
      next->callback(next->arg);
      continue;
    }
    if (!active) return;
    now = active->wake;
    if (marks) CATS_MARK(CATS_TRACE_TASK_SWITCH_IN, active->id, 0);
    if (swapcontext(&scheduler, &active->context) < 0) fail("cannot resume task");
    if (marks) CATS_MARK(CATS_TRACE_TASK_SWITCH_OUT, active->id, 0);
  }
}
}  // namespace

// Use the same semantic markers as the instrumented board. This executable
// does not link FreeRTOS, the MCU trace ring, or the board's transport.
void cats_trace_mark(uint8_t kind, uint8_t subject, uint32_t value) {
  if (marks) std::fprintf(marks, "%u,%u,%u,%u\n", now, unsigned(kind), unsigned(subject), value);
  if (kind == CATS_TRACE_PHASE) phases.emplace_back(now, value);
  if (kind == CATS_TRACE_PROFILE) settings.emplace_back(subject, value);
  if (kind == CATS_TRACE_ERROR_STATE) errors = value;
  if (kind == CATS_TRACE_EVENT_QUEUE && value == osOK) queued.emplace_back(now, subject);
  if (kind == CATS_TRACE_SPAN_BEGIN && subject == CATS_OP_EVENT) events.emplace_back(now, value);
  if (kind == CATS_TRACE_OUTPUT && subject >= CATS_OUTPUT_PYRO_ENABLE && subject <= CATS_OUTPUT_IO1) {
    const uint32_t bit = 1U << (subject - CATS_OUTPUT_PYRO_ENABLE);
    pins = value ? pins | bit : pins & ~bit;
    outputs.emplace_back(now, pins);
  }
  // SWD replay starts after the initial positions are requested at boot.
  if (kind == CATS_TRACE_OUTPUT && (subject == CATS_OUTPUT_SERVO1 || subject == CATS_OUTPUT_SERVO2) && capture_servos)
    servos[subject - CATS_OUTPUT_SERVO1].emplace_back(now, value);
}

osThreadId_t osThreadNew(osThreadFunc_t entry, void* arg, const osThreadAttr_t* attr) {
  if (task_count == tasks.size() || attr->priority != osPriorityNormal) fail("unexpected task or priority");
  auto& task = tasks[task_count++];
  task.id = task_count;
  if (marks) CATS_MARK(CATS_TRACE_TASK_CREATE, task.id, attr->priority);
  task.entry = entry;
  task.arg = arg;
  if (getcontext(&task.context) < 0) fail("cannot create task context");
  task.context.uc_stack.ss_sp = task.stack.data();
  task.context.uc_stack.ss_size = task.stack.size();
  task.context.uc_link = &scheduler;
  makecontext(&task.context, enter_task, 0);
  return &task;
}

uint32_t osKernelGetTickCount() { return now; }
osStatus_t osDelayUntil(uint32_t tick) {
  if (tick <= now) fail("non-advancing task delay");
  active->wake = tick;
  if (swapcontext(&active->context, &scheduler) < 0) fail("cannot suspend task");
  return osOK;
}
osStatus_t osDelay(uint32_t ticks) { return osDelayUntil(now + ticks); }

osEventFlagsId_t osEventFlagsNew(const osEventFlagsAttr_t*) { return &phase; }
uint32_t osEventFlagsSet(osEventFlagsId_t, uint32_t bits) {
  phase |= bits;
  return phase;
}
uint32_t osEventFlagsClear(osEventFlagsId_t, uint32_t bits) {
  const auto old = phase;
  phase &= ~bits;
  return old;
}
uint32_t osEventFlagsWait(osEventFlagsId_t, uint32_t bits, uint32_t options, uint32_t timeout) {
  assert(options == osFlagsNoClear && timeout == 0);
  return phase & bits;
}

uint32_t osMessageQueueGetSpace(osMessageQueueId_t id) {
  assert(id == &queue);
  return EVENT_QUEUE_SIZE - queue.size();
}
osStatus_t osMessageQueuePut(osMessageQueueId_t id, const void* value, uint8_t priority, uint32_t timeout) {
  assert(priority == 0 && timeout == 10);
  if (!osMessageQueueGetSpace(id)) return osErrorTimeout;
  queue.push_back(*static_cast<const cats_event_e*>(value));
  if (queue_waiter) {
    queue_waiter->wake = now;
    queue_waiter = nullptr;
  }
  return osOK;
}
osStatus_t osMessageQueueGet(osMessageQueueId_t id, void* result, uint8_t*, uint32_t timeout) {
  assert(id == &queue && timeout == osWaitForever);
  if (queue.empty()) {
    queue_waiter = active;
    osDelayUntil(UINT32_MAX);
  }
  *static_cast<cats_event_e*>(result) = queue.front();
  queue.pop_front();
  return osOK;
}

// Boot through the real configuration and action map loader using
// the selected in-memory profile as the only available file.
void Error_Handler() { fail("cannot initialize flight configuration"); }
lfs_t lfs{};
static cats_config_t saved{};
int lfs_file_open(lfs_t*, lfs_file_t*, const char* path, int mode) {
  constexpr int flags = static_cast<unsigned>(LFS_O_RDONLY) | LFS_O_CREAT;
  if (mode != flags || std::strcmp(path, "config")) fail("unexpected config open");
  return 0;
}
int lfs_file_rewind(lfs_t*, lfs_file_t*) { fail("unexpected config rewind"); }
lfs_ssize_t lfs_file_write(lfs_t*, lfs_file_t*, const void*, lfs_size_t) { fail("unexpected config write"); }
lfs_ssize_t lfs_file_read(lfs_t*, lfs_file_t*, void* data, lfs_size_t size) {
  assert(size == sizeof(saved));
  std::memcpy(data, &saved, size);
  return size;
}
int lfs_file_close(lfs_t*, lfs_file_t*) { return 0; }
osTimerId_t osTimerNew(osTimerFunc_t callback, osTimerType_t type, void* arg, const osTimerAttr_t*) {
  if (!callback || type != osTimerOnce) return nullptr;
  for (auto& timer : timers) {
    if (!timer.callback) {
      timer = {.callback = callback, .arg = arg};
      return &timer;
    }
  }
  return nullptr;
}
osStatus_t osTimerStart(osTimerId_t id, uint32_t ticks) {
  auto* timer = static_cast<Timer*>(id);
  if (!timer || !timer->callback || !ticks || ticks >= UINT32_MAX - now) return osErrorParameter;
  timer->due = now + ticks;
  timer->order = ++timer_order;
  return osOK;
}

// Raw sensor units and ranges from src/target/VEGA/target.cpp.
sens_info_t acc_info[NUM_IMU] = {{SensorType::kAcc, GRAVITY / 1024, 32 * GRAVITY, -32 * GRAVITY, 1}};
sens_info_t gyro_info[NUM_IMU] = {{SensorType::kGyro, 0.07F, 2000, -2000, 1}};
sens_info_t baro_info[NUM_BARO] = {{SensorType::kBaro, 1, 200000, 10, 1}};

// Invalid input holds the last reading, matching the replay image.
void sensor::Lsm6dso32::ReadGyroRaw(int16_t* xyz) {
  // Sensor reads are at 5, 15, ... ms, before each 10 ms control tick.
  CATS_MARK(CATS_TRACE_SAMPLE, frame.valid, now / 10);
  if (frame.valid & 1) std::memcpy(xyz, &frame.gx, sizeof(vi16_t));
}
void sensor::Lsm6dso32::ReadAccelRaw(int16_t* xyz) {
  if (frame.valid & 1) std::memcpy(xyz, &frame.ax, sizeof(vi16_t));
}
void sensor::Ms5607::GetMeasurement(int32_t& pressure, int32_t& temperature) {
  if (frame.valid & 2) {
    pressure = frame.pressure;
    temperature = frame.temperature;
  }
}

// Capture simulated pin writes and real producer calls before storage filtering.
void HAL_GPIO_WritePin(int, int pin, GPIO_PinState state) {
  assert(pin == PYRO_EN_Pin || pin == PYRO1_Pin || pin == PYRO2_Pin || pin == IO1_Pin);
  const uint8_t subject = pin == PYRO_EN_Pin ? CATS_OUTPUT_PYRO_ENABLE
                          : pin == PYRO1_Pin ? CATS_OUTPUT_PYRO1
                          : pin == PYRO2_Pin ? CATS_OUTPUT_PYRO2
                                             : CATS_OUTPUT_IO1;
  CATS_MARK(CATS_TRACE_OUTPUT, subject, state);
}
// Exercise the actual Servo and Pwm conversions up to the mocked HAL.
uint32_t SystemCoreClock = 96000000;
extern driver::Servo* global_servo1;
extern driver::Servo* global_servo2;
void HAL_TIM_PWM_ConfigChannel(TIM_HandleTypeDef* timer, TIM_OC_InitTypeDef* config, uint32_t channel) {
  assert(channel == TIM_CHANNEL_1 || channel == TIM_CHANNEL_2);
  (channel == TIM_CHANNEL_1 ? timer->ccr1 : timer->ccr2) = config->Pulse;
}
void HAL_TIM_PWM_Start(TIM_HandleTypeDef* timer, uint32_t channel) {
  assert(channel == TIM_CHANNEL_1 || channel == TIM_CHANNEL_2);
  CATS_MARK(CATS_TRACE_OUTPUT, channel == TIM_CHANNEL_1 ? CATS_OUTPUT_SERVO1 : CATS_OUTPUT_SERVO2,
            channel == TIM_CHANNEL_1 ? timer->ccr1 : timer->ccr2);
}
bool set_recorder_state(int16_t state) {
  global_recorder_status = static_cast<recorder_status_e>(state);
  return true;
}
flight_stats_t global_flight_stats{};
void record(timestamp_t, rec_entry_type_e type, const void* value) {
  if (type == FLIGHT_INFO) {
    const auto& state = *static_cast<const flight_info_t*>(value);
    if (!std::isfinite(state.height) || !std::isfinite(state.velocity) || !std::isfinite(state.acceleration)) {
      fail("non-finite state estimate");
    }
    if (phase >= THRUSTING) {
      peak_height = std::max(peak_height, state.height);
      peak_velocity = std::max(peak_velocity, state.velocity);
    }
  }
}

int main(int argc, char** argv) {
  const char* trace_path = nullptr;
  const char* marks_path = nullptr;
  constexpr auto usage = "usage: vega-native [--trace SAMPLES.csv] [--marks MARKS.csv] < raw-frames";
  for (int i = 1; i < argc; i += 2) {
    if (i + 1 == argc) fail(usage);
    if (!std::strcmp(argv[i], "--trace") && !trace_path) {
      trace_path = argv[i + 1];
    } else if (!std::strcmp(argv[i], "--marks") && !marks_path) {
      marks_path = argv[i + 1];
    } else {
      fail(usage);
    }
  }
  if (trace_path && marks_path && !std::strcmp(trace_path, marks_path)) fail(usage);
  marks = open_csv(marks_path, "t_ms,kind,subject,value");
  FILE* trace = open_csv(trace_path,
                         "t_ms,phase,validity,error_mask,outputs,queue_depth,recorder,"
                         "height_m,velocity_mps,accel_mps2");

  cc_defaults(true, true);
  bench_profile::apply(global_cats_config);
  saved = global_cats_config;
  load_and_set_config();
  if constexpr (bench_profile::id != 0) bench_profile::mark(global_cats_config);
  TIM_HandleTypeDef timer{};
  driver::Pwm pwm1(timer, TIM_CHANNEL_1), pwm2(timer, TIM_CHANNEL_2);
  driver::Servo servo1(pwm1, 50), servo2(pwm2, 50);
  global_servo1 = &servo1;
  global_servo2 = &servo2;
  servo1.SetPosition(global_cats_config.initial_servo_position[0]);
  servo2.SetPosition(global_cats_config.initial_servo_position[1]);
  servo1.Start();
  servo2.Start();
  capture_servos = true;
  imu_initialized[0] = true;
  event_queue = &queue;
  sensor::Lsm6dso32 imu;
  sensor::Ms5607 barometer;
  task::Peripherals::Start();
  const auto& sensors = task::SensorRead::Start(&imu, &barometer);
  const auto& pre = task::Preprocessing::Start(sensors);
  auto& estimator = task::StateEstimation::Start(pre);
  task::FlightFsm::Start(pre, estimator);
  run_until(0);

  uint32_t count = 0, errors_seen = 0;
  while (const auto bytes = std::fread(&frame, 1, sizeof(frame), stdin)) {
    if (bytes != sizeof(frame) || frame.valid > 3) fail("invalid raw frame");
    if (++count > replay::kMaxSamples) fail("input exceeds replay limit");
    run_until(count * 10);
    errors_seen |= errors;
    if (trace) {
      const auto state = estimator.GetEstimationOutput();
      std::fprintf(trace, "%u,%u,%u,%u,%u,%zu,%u,%.9g,%.9g,%.9g\n", now, phase, frame.valid, errors, pins, queue.size(),
                   unsigned(global_recorder_status), state.height, state.velocity, state.acceleration);
    }
  }
  if (std::ferror(stdin) || !count) fail("expected a nonempty stream of raw frames");
  for (FILE* file : {trace, marks}) {
    if (file && (std::ferror(file) || std::fclose(file))) fail("CSV write failed");
  }
  std::printf("{\"frames\":%u,\"error_mask\":%u,\"errors_seen\":%u,\"max_height_m\":%.9g,\"max_velocity_mps\":%.9g",
              count, errors, errors_seen, peak_height, peak_velocity);
  print_timeline("phases", phases);
  print_timeline("queued", queued);
  print_timeline("events", events);
  print_timeline("outputs", outputs);
  if (!settings.empty()) {
    print_timeline("settings", settings);
    print_timeline("servo1", servos[0]);
    print_timeline("servo2", servos[1]);
  }
  std::puts("}");
}

# Vega native replay

From `flight_computer` on little-endian Linux with Bash, C++20, glibc
(`ucontext`) and GNU ld, build once and start a fresh process for each flight.
This resets task singletons, gyro calibration, pressure history and event delivery.

```sh
lab/native/build.sh /tmp/vega-native
/tmp/vega-native --trace samples.csv --marks marks.csv < flight.raw
```

Both CSV files are optional. Omit them for bulk runs. A zero exit means the
runner processed the entire stream. Check the JSON result separately for flight
behavior, including missing or delayed events.

## Input

Standard input consists of 1 to 360,000 consecutive [replay samples](../replay.hpp).
Each 24-byte little-endian frame uses Python `struct` format `<6hiiI`. In order,
the fields are three acceleration counts (1024 per g), three gyro counts
(0.07 degrees/s per count), compensated pressure in Pa, temperature in 0.01 °C
and a validity mask (1 IMU, 2 barometer, 3 both). A missing sensor keeps
its previous reading or zero before the first valid sample. Acquisition runs
at 5 ms, 15 ms and so on. The first control update with replay data and
the first sample CSV row occur at 10 ms, then every 10 ms.

Include stationary preflight readings with realistic noise and a settled tail
for touchdown and pending actions. Execution stops at EOF. The current FSM
can reach READY and request common enable while readings are frozen.
Check the error flags even if the expected flight phases occurred.

## Coverage

The runner compiles the firmware's sensor acquisition, preprocessing, calibration,
median filters, vertical and orientation estimators, flight FSM, peripheral worker,
actions, servo and PWM drivers, error handling and configuration loader. The loader
reads the selected [flight profile](../isolation.md) from memory. A standalone build
uses Vega defaults. The harness supplies sensor reads and scalar CMSIS matrix
operations. GPIO and PWM writes become markers. Recorder requests update a
simulated state. Recorder speed and mask affect real storage only on the board.

Virtual tasks yield on delays and empty queue reads. A full queue reports a
timeout immediately. Equal wake times follow creation
order. Task IDs 1 through 5 are Peripherals, SensorRead, Preprocessing,
StateEstimation and FlightFsm. The four optional one-shot timers run in virtual time after tasks due at the same tick.
Both replay targets use a typed CMSIS timer callback, handle full eight-action rows
and provide a no-op entry for empty event logs. These lab guards limit what a
replay can confirm about production timer dispatch and profile initialization. Use board runs for
preemption, CPU cost, storage, UART and device timing. The native runner omits
those devices, USB and health monitoring.

## Results

JSON on stdout contains timestamped `[ms, value]` pairs in `phases` (IDs 1–7),
`queued` (accepted event IDs), `events` (worker starts, IDs 0–8) and `outputs`
(simulated state after each write, bits 0–3 for enable, channel 1, channel 2 and IO1).
Compare corresponding entries in `queued` and `events` to measure worker backlog.
Timer events 7 and 8 can repeat. Custom profiles also include `settings` markers
and `servo1` and `servo2` timelines of PWM requests in timer ticks. The
timelines start after boot to match the board capture window. The native
marker CSV also includes both initial positions.
`frames` counts input samples. `error_mask` reports final flags and `errors_seen`
combines end-of-frame flags across the flight. `max_height_m` and
`max_velocity_mps` are peak estimates starting in THRUSTING, initialized to zero.

* `--trace` records each frame's virtual time, phase, input validity, error and
  output masks, peripheral queue depth, recorder state and estimated height,
  velocity and acceleration in SI units.
* `--marks` records `t_ms,kind,subject,value` in execution order. This includes
  startup before the first sample and preserves multiple events at the same tick.
  Kinds 1/3/4 describe virtual task creation, entry and suspension. Kinds 50/51
  bracket the Kalman step (subject 24) or event worker (32). Kinds 52/53 give
  phase and error flags. Kind 54 carries the float32 bits of height, velocity or
  acceleration (subjects 1–3). Kind 90 gives a virtual output number and state
  or servo request, 92 gives validity and zero-based frame index, and 93 gives
  event ID and queue result. Custom profiles emit kind 97 with the selected
  settings and profile ID. All times are virtual milliseconds.

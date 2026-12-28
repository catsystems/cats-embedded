# Vega replay bench

Use a dedicated, unloaded Vega. Disconnect deployment devices, actuators, servos and auxiliary loads **before powering the board**, including USB power. Keep them disconnected throughout installation, replay, reset and restoration. Save and verify the installed internal flash image before changing it. Use a known board and keep all other ST-LINK clients closed.

Both `replay` and `replay-estimator` include these guards. **Trace-only firmware retains ordinary outputs.** Use the same local ELF that produced the programmed image. Keep USB for power and use SWD for observation. The driver checks GPIOB configuration, lock and output latch values before streaming and at completion. It cannot prove electrical isolation.

## What runs

Replay requires an existing LittleFS volume with `flights`, `stats` and `configs` directories and a readable saved configuration. It stops if the volume cannot be mounted or the recorder directories are missing. It checks the stored configuration size, version and recorder speed. It never automatically formats or provisions storage. Replay loads the selected flight profile into RAM before building the event map and timers. The native runner uses the same profile. The installed settings remain unchanged.

The default profile uses a 35 m/s² liftoff threshold, 200 m MAIN threshold, all recorder types at 100 Hz, default event actions and no custom timers. An installed or historical configuration can differ. For a custom profile, Observatory generates `lab/selected_profile.hpp` in the private build directory. The profile can select thresholds, recorder settings, battery type, buzzer volume, initial servo positions, event actions and four one-shot timers. Timers must form an acyclic chain. Each recorder action is optional and must occupy the first slot of its usual event (READY for buffering, LIFTOFF for writing, TOUCHDOWN for stopping). Replay rejects late requests to begin writing once the sensor stream ends.

Both phrases are cleared, adaptive power and radio enable are off, and radio test commands are disabled. UART traffic continues, including Vega's disable request to the other processor. A flight computer reset can leave the telemetry processor running with previous settings. Start with both processors cold when possible. Treat the radio as potentially active and follow the bench's RF precautions. The health task skips USB, CDC and the CLI. The physical battery and continuity checks remain active.

## Temporary recorder files

Startup reads `flight_counter` without writing it. A missing counter starts at zero in RAM. An unreadable, malformed or exhausted counter blocks replay. The recorder writes through its real queues, LittleFS and W25Q driver. The replay linker restricts write opens to four exclusively created files.

| Scratch path | Content | Cleanup bit |
| --- | --- | --- |
| `vega-replay.count` | Temporary counter | 0 |
| `flights/vega-replay.tmp` | Flight data | 1 |
| `stats/vega-replay.tmp` | Statistics | 2 |
| `configs/vega-replay.tmp` | Effective bench configuration | 3 |

The original counter, settings and existing files are never opened for writing by this path. The RAM counter may advance. Storage is real, so erase wear, allocation and metadata can change. Replay checks for name collisions and budgets 128 bytes per frame plus a 256 KiB reserve. It refuses a case over that estimate or one hour. Files are inspected after close. Only files successfully created by this boot are removed. Look for a cleanup mask of 15 per recorded flight. A case that never started recording has no files or mask.

On a short input or transport failure the sensor task requests a labelled recorder stop if necessary. Do not cut power or reset mid-write. After an interrupted capture allow the prefill to drain and verify recorder inactivity. Inspect any remaining scratch files before starting over. A later boot refuses collisions and does not delete earlier files. Recover the files on the test volume using normal maintenance procedures. Never format a user volume to prepare a run.

After the test restore the saved image, read it back and compare all bytes. Verify normal startup, saved settings and the flight counter before reconnecting any loads.

## Output boundary

The replay linker wraps `HAL_GPIO_WritePin` and `HAL_TIM_PWM_Start`. Vega's GPIOB pins 2, 7, 8 and 9 stay low through the normal HAL write paths. Before starting PWM, replay drives PB4–PB6 low as GPIO and locks the pin configuration until reset. TIM3 servo starts are suppressed. The buzzer task and TIM4 run with the pin disconnected. Trace kind 90 reports *requested* values.

| Subject | Request | Value |
| --- | --- | --- |
| 1 | Common enable | 0 or 1 |
| 2, 3 | Channels 1, 2 | 0 or 1 |
| 4 | Auxiliary output | 0 or 1 |
| 5, 6 | Servo starts | TIM3 compare register in timer ticks |

The GPIO lock protects configuration only. Direct register writes, alternate HAL paths, reset transients and hardware faults can bypass software controls. Recheck the pin map and driver paths after firmware changes.

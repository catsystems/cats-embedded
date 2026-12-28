# Vega flight lab

Use the native runner to find a case. Keep its raw sensor bytes. Use the isolated board build to find out how the same case behaves with real FreeRTOS scheduling, drivers, interrupts and flash traffic. One boot runs one case.

## Companion software

The host runner and the simulation tests work from this repository alone. The GUI, CFL decoder and ST-LINK replay driver live in `cats-tools`. Use a compatible Flight lab build with a matching replay ELF. A desktop package with a different pinned source or firmware digest needs separate qualification before using its automatic flash or hardware regression tools.

## Use CATS Observatory

In a Linux build with the lab bundled, open **Flight lab**. Select the bundled firmware, a trusted working tree, a compatible Git revision or a saved source snapshot. Choose firmware defaults or use the configuration editor to import, edit, save or randomize one profile per sweep. The resulting configuration is local to the run. It never changes the board’s stored settings.

Generate a sweep or use **Import CFL or JSON** to decode a recorded flight. Choose **Realistic**, **Stress test** or **Classic**. Expand **How this flight was simulated** for the seed’s parameters, reference flight and motor. **View validation report** compares the two generators on held-out sensor data. Select a finding, a worker delay or a point on the plot. **View profile** shows the native estimate. Click a phase to open its timeline. **Open archive folder** accepts the same case, sweep and board directories used below.

Read [bench isolation and recovery](isolation.md) before connecting hardware. Select **Vega → Build Vega replay** for an offline build with isolation and tracing. Disconnect all output loads before powering Vega. **Review flash** inspects the board. Confirm isolation and review the firmware operation before **Flash & replay**. When Observatory installs the selected isolated replay image, it saves the original internal flash, restores it after the queue, and verifies the entire bank. It does not copy external flight logs. A board already running the matching isolated firmware stays on that image. After an interruption, keep loads disconnected and use **Restore Vega** with the same board and probe.

**Simulation → Trace simulation** saves a new result and native trace for the selected input. Choose **Open trace** to inspect it. **Compare builds** uses the same input and profile for both candidates. Local results exercise the native task subset on a virtual clock. Measure UART, storage and real scheduling on Vega. Each hardware run needs its own confirmation. Choose **Saved runs** to compare two completed runs of the same input and configuration without a board.

**Size & hash** checks the production image against the [published Vega fingerprints](releases.md). It can also inspect a raw BIN without installing it. A same-size rebuild with different bytes fails the release check. The independent production check compares both BIN and ELF against the unmodified reference built with the same toolchain. Production-only revisions without compatible task and replay hooks can be checked but cannot be replayed.

The baseline can enter READY and request common enable even when sensor readings are missing or frozen. The [native preflight tests](tests/native/test.py) record these requests and check the error flags. A READY event alone does not establish sensor health.

## Experimental estimator

For a paired test, select **Bundled** and **Experimental estimator** in Observatory. Both builds use the same apogee check from the base firmware. It requires 31 consecutive finite negative velocity estimates during COASTING. The experimental build uses a three-layer pressure conversion through 32 km and starts the READY estimate at zero velocity. The filter gains stay the same. Evaluate the late tail as well as early events. Recorded state changes are firmware observations, so agreement alone cannot establish physical apogee.

For a host build use `lab/native/build.sh --experimental-estimator /tmp/vega-experiment`. The opt-in flag is also available through the isolated `replay-estimator` PlatformIO environment. It is excluded from production and live tracing. See [the tests](tests/estimator/run.sh) for pressure boundaries, READY initialization and paired Seed 12 runs. The [apogee tests](../tests/apogee/run.sh) cover the shared descent check.

## Realistic and stress inputs

Observatory defaults to **Realistic** with automatic motor selection. **High · 20–30 km** is a separate extrapolation band. The menu filters motors by band. **Classic** preserves the original generator, including seed 2 and seed 57. A seed only has meaning with its model, options, calibration and curve data. Reopen an archived input to get identical bytes across versions.

* The [offline motor data](SOURCES.md) covers ten certification-derived curves. The [simulator](simulator.py) integrates the linear segments into 10 ms bins, accounts for propellant mass loss in proportion to delivered impulse and models vertical motion with tilt, changing density, a simple transonic drag rise and finite canopy inflation. The atmosphere uses the first three layers of the [1976 standard atmosphere](https://www.pdas.com/bigtables.html), scaled to pad pressure. It does not reproduce a measured weather profile.
* Each seed samples a correlated set of measured features. In automatic mode the simulator compares up to four candidate analogs on boost duration, boost force and pressure apex against that training profile. The individual motors and vehicle masses from the logs are unknown. Body-axis rotation, vibration, sway, port pressure, vent lag, instrument noise, quantization and impact are approximate sensor effects. This is a vertical model. It does not solve lateral flight or six-axis rigid-body dynamics.
* **Stress test** starts with the same seed and injects one fault. Pick a missing sample interval, pressure freeze or spike, blocked port, accelerometer saturation, rotation, IMU delay at liftoff, late drogue or absent drogue. The last has no severity. Missing samples preserve the 100 Hz clock and use validity bits. Moderate and severe gaps reproduce the lengths of two observed raw-channel gaps, 9 and 29 frames. Timing in a generated case is aligned to the nearest 10 ms. Tests compare the entire preceding byte stream with the corresponding Realistic control.
* **Mid** (7–20 km) and **High** (20–30 km) each use extrapolated mass and drag ranges and reject peaks outside the selected range. Both use the same O-class motor catalog. Use `--altitude mid` to exercise the first atmospheric layer transition. A high flight can take tens of minutes in real time. The corpus lacks measurements of barometer response, dynamics, noise and recovery at these altitudes. Findings indicate differences from the model.

### Calibration and validation

[Calibration](calibration.json) is a compact, checksum-linked snapshot from the public flight corpus in `cats-tools/cats-estimator-lab/test-data/public-flights`. Ten paired 100 Hz prefixes are usable, including Graz through its last matched pair. No data is inserted to fill the gaps in Busardo or Búho. Only five of the ten have a recorded touchdown flag. An absent event is not a landing measurement. The simulator adds a stationary lead-in for firmware initialization. The comparison excludes that lead-in and uses approximately the same 750 ms prelaunch window as the recordings.

[Validation](validation.json) holds out one flight at a time and draws 32 inputs from the other nine profiles. Each feature uses the median of the synthetic inputs for that fold. The report compares this value with the held-out observation and shows the median absolute error across supported folds, including the Classic baseline. Normalized boost shape uses 12 time bins. Results describe typical sensor patterns, not independent trajectory accuracy, missing motor metadata or real-world failure rates. There is no high-altitude validation cohort.

From `flight_computer` with the adjacent `cats-tools` checkout, run `python3 -B lab/calibration.py --check` to recompute both files without writing. To deliberately refresh the snapshot use `python3 -B lab/calibration.py`. The release app embeds the profiles, source data for the curves and validation summary. The original CFLs are unnecessary for running sweeps. Packaging checks the validation inputs against the recorded hashes.

## Command-line tools

Run these commands from `flight_computer`. The host runner requires little-endian Linux, Bash, glibc, GNU ld, a C++20 compiler and Python 3.10 or later. Use the repository's PlatformIO installation for board builds. For .cfl import and bench runs, put `cats-tools` next to `cats-embedded` or set `CATS_TOOLS` to its absolute path. Install its Rust and Tauri build prerequisites.

## Find a flight

```sh
python3 lab/vega.py sweep --seed 0 --count 2000 --out /tmp/vega-sweep
cat /tmp/vega-sweep/summary.json
python3 lab/vega.py select /tmp/vega-sweep --seed 2 --out /tmp/vega-2
python3 lab/vega.py run /tmp/vega-2 --out /tmp/vega-2-native
```

A sweep preserves every completed flight in `inputs/<seed>.bin.gz`. Each line in `cases.jsonl` contains the seed, case metadata and native result. Look at `flagged_seeds` and `worst_seed` in the summary. Selecting an archived flight decompresses the original bytes and checks SHA-256. It works even after the generator changes. Copy the selected folder to move the case to another machine.

Each case has `input.bin`, `case.json`, `runner.json` and `native.json`. The [native runner](native/README.md) consumes 24-byte raw sensor frames at a virtual 100 Hz. `run` repeats those bytes with the current firmware sources. A single run also creates `samples.csv` and `marks.csv`. The latter uses the same [event numbers](trace.md) as Observatory. Always use a new output directory.

Commands exit with 0 on success, 1 when a run has findings or differences, and 2 on rejected input, incomplete capture or execution failure. A sweep with findings still saves all completed cases. Selection alone reports success when the export is verified.

## Generate one case or import recorded data

```sh
python3 lab/vega.py generate --seed 57 --out /tmp/vega-57
python3 lab/vega.py generate --mode realistic --altitude high --seed 12 --out /tmp/vega-high
python3 lab/vega.py sweep --mode stress --fault gap --severity severe --count 32 --out /tmp/vega-gaps
python3 lab/vega.py import path/to/flight.cfl --out /tmp/vega-log
```

The command-line default is **Classic** for compatibility. This generator integrates vertical motion in 10 ms steps. It varies thrust, burn duration, terminal speeds, ambient pressure, sensor noise and mounting axis. Gravity, signed quadratic drag, air density and finite canopy opening time determine the motion. The IMU measures specific force. Quantization and sensor saturation happen before replay. Recovery follows the model independently of firmware actions, which lets a missed event remain visible. This bounded 1-D model does not simulate rotation, terrain, wind, impact dynamics or a particular motor. Sweep counts describe the selected model and seeds, not a field failure probability.

The importer calls Estimator Lab's `reconstruct --decode-only` example. It also accepts its decoded JSON. Only the IMU and barometer raw counts drive replay. Original state changes are observations for comparison. Many logs start shortly before launch. To let the firmware qualify READY, the importer prepends a labelled 12 s stationary pad estimated from the first 25 frames with one-count variation. This assumes that those frames were stationary. No synthetic landing is appended.

The input must be on a 10 ms grid. A separate barometer grid delayed by 5 ms is paired by cycle and recorded in metadata. Duplicate or out-of-order timestamps are rejected. Unpaired or missing readings are rejected unless `--allow-gaps` is explicit. A gap retains its duration and each missing sensor is marked invalid. Check the metadata for decoder warnings, trailing bytes and reconstructed history. The original configuration may differ from the firmware defaults, particularly MAIN altitude.

For Estimator Lab simulator JSON with deliberate timestamp jitter, opt in to `--align-jitter`. It snaps IMU and barometer times to their respective 0 and 5 ms offsets within ±2 ms, keeps the raw counts and reports the maximum correction. This option is unavailable for `.cfl` files.

```sh
python3 lab/vega.py import timing_gaps/input.json --align-jitter --allow-gaps --out /tmp/vega-jitter
```

## Build and verify

| PlatformIO environment | Use | Outputs |
| --- | --- | --- |
| `release` (default) | Regular firmware | Ordinary flight outputs |
| `trace` | Observe a running system through SWD | Ordinary flight outputs |
| `replay` | Stream raw frames to an isolated board | Suppressed at the HAL and GPIO boundary |
| `replay-estimator` | Run the experimental estimator on the same isolated bench | Suppressed at the HAL and GPIO boundary |

```sh
lab/check.sh
lab/check.sh --build
lab/check.sh a91e0a8d3a39eeaa9a409ce40d45fade687ecc3c
pio run -e trace -e replay
```

With no arguments, the checks run entirely on the host. `--build` adds the optional firmware targets and compares both release artifacts, `firmware.bin` and `firmware.elf`, against a clean default build without the lab directory. A Git revision also checks both files against that production reference. The example uses the pre-lab baseline for this change. See [the CI checks](trace.md#checks).

For passive capture use `trace` and the matching `.pio/build/trace/firmware.elf` in CATS Observatory. The `replay` and `replay-estimator` environments include bench isolation.

## Replay on a board

**Read [bench isolation and recovery](isolation.md) first.** Disconnect every load, back up the installed firmware and prepare an isolated board with free storage. Use your normal programming procedure to install and verify `.pio/build/replay/firmware.bin`. USB supplies power. The replay build waits for ST-LINK and does not start the USB data tasks. Close all other probe clients.

```sh
python3 lab/vega.py bench /tmp/vega-2 --inert-bench --out /tmp/vega-board
# Alternatively, after a fresh reset of the replay board
python3 lab/vega.py bench /tmp/vega-sweep --seed 57 --inert-bench --out /tmp/vega-board-57
```

The driver uses the matching local replay ELF by default. Pass `--elf /absolute/path/to/firmware.elf` for another build. The script has no erase, reset or programming commands. It invokes only the explicit active replay driver in the cats-tools Observatory test build. Before any write it checks a unique ST-LINK, the running F411, firmware sections and data initializer, GPIO isolation and a fresh mailbox. Program and reset the board separately between builds. Only a reset is needed between cases on the same build.

The host prefills 256 slots (2.56 s), reads each batch back and publishes the count last. The sensor task performs its normal SPI reads and delays before substituting the next sample. The MCU computes a running CRC-32. End of input stops estimation after the last sample, leaving the worker, UART and recorder time to drain. Underrun is terminal. There is no fallback to live sensors. Allow at least the flight duration plus five seconds, setup and file writing.

Inspect `comparison.json` first. A match means phase, accepted event, worker and requested output sequences agree, along with the observed error bitmask. Comparison separates real bench battery and continuity flags and ignores transient sensor flags that clear within the first two conversion cycles. All transitions remain in the trace. A matched failure remains a finding. Timing deltas are reported separately. `summary.json` includes transport integrity, recorder closure, scratch cleanup, UART and sync measurements. `status.json` contains loss counters. `provenance.json` includes the board and probe identity. Treat it as private when sharing results.

Open `replay.catstrace` in CATS Observatory. Start with **Recorder sync** and **UART transmit**. Compare the transmit start phase of TIM1, HAL outcome and any RX repair with the task switches during the same interval. Use the event queue and worker spans to distinguish when a phase was accepted from when its action started. Replay frame indices align the timeline to `input.bin`. Discard incomplete captures for timing comparisons. A complete trace still includes SWD and instrumentation overhead and cannot certify flight safety.

## Recheck a capture offline

```sh
python3 lab/vega.py verify /tmp/vega-board --out /tmp/vega-board-check
```

Keep the complete bench directory. This command reads the saved trace through Observatory's session decoder, checks the recorded input, build ID, ordered frame indices, sensor validity and board CRC, then writes fresh `summary.json` and `comparison.json` in the new directory. It uses neither USB nor a probe. A recovered or lossy recording is incomplete even if the checksum matches.

Use the timing fields as screening checks. After the first telemetry payload, `maxRxSilenceUs` includes silence through the end of capture. A gap over 4.2 seconds without any valid inbound UART frame raises a finding. This allows two expected temperature intervals plus two receiver polls. A valid time or temperature message counts even without a position fix. Check `rxLocationFrames` separately.

The first outbound telemetry payload is expected within six seconds of starting replay. A gap over 200 ms in the 10 Hz stream raises a finding, including the time from the last payload to the end of capture. Inspect the raw timeline before attributing any delay to a flash operation.

Compare `payloadsOverlappingSync` and `payloadsOutsideSync`. These count successful payload spans that overlap any part of a periodic sync and those that do not, excluding setup packets. Each reports median and maximum elapsed microseconds and the number over 2 ms. This is a diagnostic for the old timeout issue. The HAL samples a millisecond clock inside its polling loop, so a span over 2 ms alone cannot establish a timeout. `txEndedDuringSync` counts all sends that ended inside a sync, including failures.

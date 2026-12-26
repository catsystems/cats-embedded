# Vega trace producer

`trace` and `replay` emit the same CATS Observatory ABI. Build with `pio run -d flight_computer -e trace` from the repository root. For ordinary capture, select Vega and its matching `.pio/build/trace/firmware.elf` in a compatible CATS Observatory build. Use one SWD owner at a time. The [replay bench](isolation.md) has separate output protections. **Trace alone leaves ordinary outputs active.**

Use the named event and subject IDs in [trace.h](trace.h) when calling `CATS_MARK(kind, subject, value)`. For example, `CATS_MARK(CATS_TRACE_FAULT, CATS_FAULT_MEMMANAGE, 0)` records a memory management fault. The two 8-bit IDs and 32-bit value below are the stable Observatory wire format. Keep arguments cheap and free of required side effects. The disabled macro evaluates none of them. Run `lab/tests/trace/run.sh` from `flight_computer` for a host check of both modes.

## What is measured

| Kind | Subject | Value |
| --- | --- | --- |
| 1, 2, 3, 4, 5, 7 | FreeRTOS task ID | Creation priority, delete, switched in, switched out, ready, or delay wake tick |
| 23, 24, 25 | FreeRTOS queue type | Queue address on blocked send, blocked receive or failed send |
| 40, 41 | IRQ number | USART1 entry and exit |
| 50, 51 | Operation ID | Begin and end, with operation-specific values below |
| 52, 53 | 0 | Flight phase or error bitmask |
| 54 | 1, 2, 3 | Float bits for height, velocity and acceleration at a nominal 100 Hz |
| 56 | Exception number | Best-effort fault marker followed by a frozen ring |
| 61, 62 | 0 | Successful TX or parsed RX, packed as `opcode << 16 \| length << 8 \| crc` |
| 75 | 1, 2, 3 | Cumulative BUSY, TIMEOUT or ERROR count on failed TX |
| 90 | Output ID | Requested state or servo setting during replay |
| 91 | Waiting, Running, Complete, Underrun or Malformed (0–4) | Consumed count |
| 92 | Validity mask (IMU 1, barometer 2) | Zero-based input index |
| 93 | Event ID | Queue put result |
| 94, 95 | 0 | Dropped recorder type with sensor ID, or FIFO occupancy at an RX gap |
| 96 | 0 control stopped, 1 synthetic stop, 2 data file closed, 3 stream checksum, 4 scratch cleanup | Consumed count, stop accepted, healthy close, input CRC-32 or removed-file bitmask |
| 97 | 1, 2, 3, 4 | Effective liftoff threshold, MAIN altitude, recorder mask, speed index |
| 97 | 5 | Custom profile ID, omitted for the default profile. Compare the saved full profiles for exact identity. |
| 98 | 0 counter, 1 data, 2 stats, 3 config | Temporary file size in bytes or UINT32_MAX on failure |

| Operation | Begin value | End value |
| --- | --- | --- |
| 24 Kalman step | Tick | Tick |
| 29 Periodic file sync | Queue depth | Queue depth or `UINT32_MAX` on failure |
| 30 UART transmit | TIM1 count | HAL result |
| 31 Receive repair | Receiving flag | Receiving flag |
| 32 Event execution | Event ID | Event ID |
| 33 Recorder start | Queue depth | File opened |
| 34 Buffered write | Previous buffered write count | File healthy |
| 35 Recorder close | Queue depth | Queue depth |

Pair begin and end on the same task. For a timeout, inspect TIM1 at transmit start, the HAL result at its end and the receiving flag after repair. Overlay task switches, IRQs and sync spans. A long file sync can include time spent blocked or preempted. A parsed frame timestamp includes any wait in the FIFO.

## Transport and limits

The ABI 1 control block occupies 1,084 bytes, plus 512 × 12 bytes for the ring. FreeRTOS also allocates its trace fields. Task descriptors are published in creation order and never reused during a boot. Task events beyond 32 descriptors increment the saturating suppression counter. Observatory reads descriptors at attachment and refreshes the list when the scheduler creates additional tasks. Vega capture requests a supported SWD speed up to 8 MHz. Check the loss counters, particularly during READY when the recorder rolls its queue.

Each task or maskable IRQ writer saves PRIMASK, masks interrupts, reserves a ticket, clears the old commit word, writes DWT cycles and value, then publishes `subject:8 | kind:8 | ticket:16` and restores PRIMASK. There are no waits, allocation or transport calls. An NMI or hard fault interrupting a writer can leave an incomplete ticket.

The reader must check the build ID, validate each commit, reread the producer ticket after copying and reject lapped reads. The target has no reader cursor. The host counts unread overwrites and separately reports dropped host history. Exclude incomplete spans, gaps, resets, debugger halts and backwards time from timing claims. Begin replay measurements at Running. A Waiting heartbeat every five seconds keeps successive timestamps within half a cycle-counter wrap (about 22.37 seconds at 96 MHz). Compare matched runs with and without SWD reads to measure observer effects.


## Replay mailbox

The symbol `g_vega_replay` is a 40-byte little-endian header and 256 × 24-byte slots. The following offsets are in bytes. The driver owns only the input slots and the two publication fields.

| Offset | Meaning |
| --- | --- |
| 0, 4 | Magic `VGR1` and trace build ID |
| 8, 12 | Slot size 24 and capacity 256 |
| 16 | Total frames, written once after prefill to start the scheduler |
| 20 | Number of frames published, including unconsumed slots |
| 24, 28 | Number consumed and replay state |
| 32, 36 | Available frame budget and running reflected CRC-32 of raw sample bytes |

Use slot `index % 256` and never overwrite an unconsumed frame. The consumer publishes its cursor after copying the whole slot. CRC-32 is final when the state is Complete. The driver checks for reset, nonmonotonic cursors, timeouts and a mismatched build. Record kind 92 must match every input index and validity bit in order. A trace with missing records is still incomplete even when the board CRC matches.

## Checks

Production sources include [the trace hooks](../src/util/trace_hooks.h). Only trace builds include the lab header. The default PlatformIO environment remains `release`.

From `flight_computer`, run `lab/check.sh` for Linux host tests. The linkage test compiles the FreeRTOS hooks as C17 and links them to the C++20 trace implementation. Use `lab/check.sh --build` to also build the lab targets and compare the release BIN and ELF with a clean default build that has no `lab/` directory. Pass a Git revision instead of `--build` to compare both files against that revision as well.

CI always runs the lab-free check for Vega. Include `- [x] Production firmware unchanged` in a PR description before pushing to also require byte identity with its base commit.

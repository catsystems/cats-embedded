# Vega trace producer

Build with `pio run -d flight_computer -e trace` from the repository root. For ordinary capture, select Vega and its matching `.pio/build/trace/firmware.elf` in a compatible CATS Observatory build. Use one SWD owner at a time. **Trace alone leaves ordinary outputs active.**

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
| 93 | Event ID | Queue put result |
| 94, 95 | 0 | Dropped recorder type with sensor ID, or FIFO occupancy at an RX gap |
| 96 | 2 | Data file closed successfully (1) or failed (0) |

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

The reader must check the build ID, validate each commit, reread the producer ticket after copying and reject lapped reads. The target has no reader cursor. The host counts unread overwrites and separately reports dropped host history. Exclude incomplete spans, gaps, resets, debugger halts and backwards time from timing claims. Compare matched runs with and without SWD reads to measure observer effects.

## Checks

Production sources include [the trace hooks](../src/util/trace_hooks.h). Only trace builds include the lab header. The default PlatformIO environment remains `release`.

From `flight_computer`, run `lab/check.sh` for Linux host tests. The linkage test compiles the FreeRTOS hooks as C17 and links them to the C++20 trace implementation. Use `lab/check.sh --build` to also build the lab targets and compare the release BIN and ELF with a clean default build that has no `lab/` directory. Pass a Git revision instead of `--build` to compare both files against that revision as well.

CI always runs the lab-free check for Vega. Include `- [x] Production firmware unchanged` in a PR description before pushing to also require byte identity with its base commit.

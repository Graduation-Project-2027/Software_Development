# Round 2 audit: stm32 (STM32_CANbus_Embedded)

Scope: `STM32_CANbus_Embedded/` without the docs: the FreeRTOS builds `Blackpill_CAN_Software` and `Bluepill_IMU_Node`, the plain Arduino builds `Blackpill_Arduino` and `Bluepill_Arduino`, the Zephyr build `Blackpill_Zephyr`, and `Libraries/` (amr_imu, amr_lights, amr_zephyr).
Checked against `Hoverboard_Firmware/docs/hoverboard_can.dbc` and the Zephyr 4.5 sources in `framework-zephyr` (`drivers/can/can_mcp2515.c`).
The first three rows are the fixes of the earlier auditor, which was stopped before it wrote a report. I confirmed each one is complete in the current code. The Zephyr and Arduino builds had never been audited.

Line numbers refer to the files after the fixes.

## Findings

| Severity | File:line | What | Status |
|---|---|---|---|
| High | Blackpill_CAN_Software/src/safety.cpp:66 | A release did not drop an `ESTOP=1` broadcast that was still waiting (CAN down or queue full). Sent after the release, it would latch the hoverboard while this node reported released. `release()` now clears `broadcast_`. A host test covers it. The fix sits in the shared file, so all three body builds have it. | FIXED R2-stm32-01 |
| High | Blackpill_CAN_Software/lib/MCP2515/src/MCP2515.cpp:138-146, 170 | The MCP2515 sends buffers with equal priority highest-number first, so two queued frames could leave in the wrong order, for example `ESTOP=1` then `ESTOP=0` swapped. `send()` now gives each new frame a lower TXP than every frame still pending, and waits when the lowest level is taken. Used by the FreeRTOS and Arduino Blackpill builds. | FIXED R2-stm32-02 |
| Medium | Blackpill_CAN_Software/src/console.cpp (lift jog, lift MM) | `lift jog 40000` wrapped to -25536 through `atoi` and a cast, so the lift went down instead of being refused. `lift nan` passed the range check and hit an undefined float-to-int cast. `hbtest` ran while the e-stop was latched and fought the node's own `ESTOP=1` re-sends. Now `strtol`, a -1000..1000 range, a NaN-safe check, and `hbtest` refuses while latched. The Zephyr console was copied from the fixed version and has the guards. | FIXED R2-stm32-03 |
| High | Blackpill_Zephyr/src/can_link.cpp:84-96 | Same transmit-order bug as R2-stm32-02, in the Zephyr build. Zephyr's `can_mcp2515.c` loads a free buffer and sends RTS with TXP left at 0 for every frame, so with two frames pending the chip sends the higher buffer first. An `ESTOP=1` followed by an `ESTOP=0` (the console `release` queues one) could swap, and a stale `ESTOP=1` would then latch the hoverboard after the release. `send()` now allows one frame in flight and returns false until the driver reports the last one done (`txDone`); callers already retry on false. The counter is cleared in `begin()` and `can_stop` reports pending frames as failed, so it cannot stay stuck. Cost: at most one frame per 1 ms can-thread pass, against about 400 frames per second needed. | FIXED R2-stm32-04 |
| Medium | Blackpill_Arduino/src/console.cpp:196-204, 255 | The Arduino console was copied before the R2-stm32-03 guards and had the same three faults (jog wrap, NaN lift target, `hbtest` while latched). Same fix. | FIXED R2-stm32-05 |
| Low | Blackpill_Zephyr/src/rtos.cpp:150-157 | If the IWDG device is not ready, or `wdt_setup` fails, `wdtChannel_` is -1 and the firmware runs with no hardware watchdog and no message. The supervisor still opens the relay when a thread misses its deadline, but a hung supervisor goes unnoticed. The devicetree enables `&iwdg`, so it should not happen. Not changed, because the board is not on the bench and I cannot test a log line. | LEFT (cannot fail on this board; add a console event if it ever does) |
| Low | Blackpill_Zephyr/src/can_link.cpp:12 | The receive queue holds 32 frames and Zephyr drops silently when it is full, so `stats.rxOverflow` never counts. The can thread drains 16 per millisecond against a few hundred frames per second, so a drop needs a flood. | LEFT (counter only) |
| Info | Blackpill_Zephyr/src/rtos.cpp | `lastCheckIn_` is an int64 written by one thread and read by the supervisor without a lock. A torn read needs the high word to change between the two halves, which happens once per 49 days of uptime and would only cause a fail-safe reset. | LEFT |
| OK | Zephyr rtos.cpp, main.cpp | Fail-safe on every error: `k_sys_fatal_error_handler` covers CPU fault, stack check, panic and assert (relay open, lift PWM zero, reason in BKP1R, reset). A missed check-in opens the relay at once and stops feeding the IWDG. The relay is opened first in `main()`, and the safety thread closes it only after the threads and the watchdog run. Deadlines match the FreeRTOS build. Thread priorities keep safety above can, lift, imu, indicate and console. Shared state is copied under `irq_lock`, with no mutexes. | OK |
| OK | Zephyr can_link.cpp, usb_serial.cpp, amr_zephyr | API use checked against Zephyr 4.5: `can_calc_timing` / `can_set_timing` / `can_set_mode` / `can_start` order, `can_add_rx_filter_msgq` with mask 0 for standard and extended frames, `can_send` with a callback and `K_NO_WAIT`, `can_stop` freeing the transmit slots. The CDC ACM ring buffers have one producer and one consumer each. `micros()` extends the cycle counter inside an irq lock. | OK |
| OK | Arduino main.cpp | The loop reloads the IWDG once per pass, services the safety logic and the relay before anything slow, and sends `ESTOP` before `SAFETY_STATUS` before the lift and IMU frames. The self-test runs while no broadcast is sent. | OK |
| OK | protocol.h vs DBC | IDs 0x010, 0x011, 0x020, 0x021, 0x022, 0x180/0x200/0x280/0x380 + node ID, HB_STATUS estop bit (byte 5, 0x08), LIFT_STATUS flag bits (byte 1) and cause codes match the DBC. | OK |
| Info | Blackpill_CAN_Software/README.md, Blackpill_Arduino, Bluepill_*, Libraries | Not read line by line. The Bluepill and library files were covered by the earlier auditor and by round 2 hardware (frame layout). | LEFT (out of time) |

## Checks run

- `pio run` in `Blackpill_Zephyr`: SUCCESS (flash 28.6 %, RAM 38.3 %).
- `pio run` in `Blackpill_Arduino`: SUCCESS (flash 17.9 %).
- Host test `test_host/safety_host_test.cpp` with `src/safety.cpp` (ziglang c++ 17, -Wall -Wextra): all checks passed, including the stale-ESTOP release test.
- Not rebuilt: `Blackpill_CAN_Software` and `Bluepill_*`, because I did not change them this round.
- Not run: nothing was flashed. The Zephyr one-frame-in-flight change needs a bench check with `stats` and `canscan` to confirm the frame rate is unaffected.
- R2-stm32-03 is a whole-file patch because the file uses CRLF. Reverse-applying it with `--ignore-whitespace` checks cleanly, so it is in the tree.

## Patches

`docs/audit_2026-12-16/patches/`: R2-stm32-01-release-drops-stale-estop, R2-stm32-02-mcp2515-tx-order, R2-stm32-03-console-input-guards, R2-stm32-04-zephyr-tx-order, R2-stm32-05-arduino-console-guards. Patches 04 and 05 are for untracked files, so they are diffs against copies of the earlier text, and their path headers point to the scratchpad.

## Follow-up after R2-stm32-04

With one frame in flight, `canLink::send()` returns false whenever the previous frame is still
leaving, which is normal. `app::sendFrame()` in `Blackpill_Zephyr/src/main.cpp` counted every such
refusal in `stats.txFail`, so `stats` would have shown a large failure count on a healthy bus. It no
longer counts them; real transmit errors still come from the driver callback (`takeTxErrors()`).
Rebuilt: Zephyr Blackpill builds, 149.9 KB flash. Throughput is now one frame per can-thread cycle
(1 ms), about 1000 frames/s, against roughly 350 frames/s this node sends; the 16-frame transmit
queue absorbs bursts. Check `stats` on the bench for queue drops.

## Second pass

Scope: the open items in `Blackpill_Zephyr`, checked against the Zephyr 4.5 sources and the built image, then `Bluepill_IMU_Node`, `Bluepill_Arduino` and `Libraries/` (amr_imu, amr_lights, amr_zephyr).
Nothing ran on a board. The Zephyr findings come from reading the driver sources, a host test with a model of the chip, and the disassembly.

### Corrections to the first pass

- R2-stm32-04 fixed a bug that could not happen. Zephyr's driver uses only one transmit buffer (`MCP2515_TX_CNT` is 1 in `can_mcp2515.h`), so frames could not swap. The one-frame limit in `send()` does no harm and stays; the comment is corrected.
- "Zephyr can_link.cpp OK" was wrong. See the first four rows below.
- The torn read of `lastCheckIn_` was left. It is now fixed.

### Findings

| Severity | File:line | What | Status |
|---|---|---|---|
| High | Blackpill_Zephyr/src/can_link.cpp:48, 140 | A missing MCP2515 was reported as working. The driver's start-up never checks for a chip, so `device_is_ready()` is true without one. MISO has a pull-down, so an absent chip reads 0, which is also the code for "normal mode". The console would say "CAN ready", the first frame would never complete, and every later frame, ESTOP included, was refused for good. An unplug while running had the same effect. `begin()` now resets the chip over SPI and requires an answer. | FIXED R2-stm32-06 |
| High | Blackpill_Zephyr/src/can_link.cpp:162, main.cpp:290 | Unplug or brown-out while running was not detected, and a restart could not recover: a failed `can_stop()` left the driver "started" while our code thought it was stopped. The chip's registers are now checked every 100 ms, and the chip is reset before `can_stop()`, so recovery works. | FIXED R2-stm32-06 |
| High | Blackpill_Zephyr/zephyr/prj.conf | A mode change that fails took about 200 ms: 100 sleeps of 10 us, each rounded up to two 1 ms ticks. The can thread's deadline is 100 ms, so a bus held dominant would have restarted the board on every retry. The tick is now 10 kHz (tickless), which limits the wait to about 20 ms. | FIXED R2-stm32-06 |
| High | Blackpill_Zephyr/zephyr/prj.conf | I2C transfers timed out after 500 ms, which is the imu thread's whole deadline. With SDA stuck low the board would restart every few seconds, opening the relay each time. Now 10 ms; the longest transfer takes about 0.5 ms. | FIXED R2-stm32-06 |
| Medium | Blackpill_Zephyr/src/can_link.cpp:168, main.cpp:311 | A transmit whose callback never comes (INT wire missing, lost command) blocked transmission for good. A frame older than 500 ms now restarts the chip, unless the node is error-passive or bus-off and hears nobody. In that state the chip retries by itself and the frame leaves later. Bus-off recovery is done by the chip, so no driver support is needed. | FIXED R2-stm32-06 |
| Medium | Blackpill_Zephyr/src/can_link.cpp:72 | Zephyr's timing calculation picks SJW 1 at 1 Mbit/s with a 16 MHz crystal, which tolerates about 0.6 % clock error. The hoverboard runs from its RC oscillator. The build now uses the FreeRTOS build's timing table (SJW 2, sample point 62.5 %). | FIXED R2-stm32-06 |
| Medium | Blackpill_Zephyr/src/rtos.cpp:145, main.cpp:112 | If the IWDG does not start, the relay now stays open, `SAFETY_STATUS` reports power off, and the console, `status` and `tasks` say so. The STM32 driver accepts `WDT_OPT_PAUSE_HALTED_BY_DBG`, so this should not happen on this board. | FIXED R2-stm32-06 |
| Medium | Blackpill_Zephyr/src/bootloader.cpp:42 | The `dfu` jump ran the ST bootloader on Zephyr's process stack and with Zephyr's vector table. If the bootloader does not set the table itself, its first USB interrupt lands in Zephyr's fault handler. It now starts with the reset state (VTOR 0, main stack). | FIXED R2-stm32-06 (needs a bench check) |
| Low | Blackpill_Zephyr/src/rtos.cpp | `lastCheckIn_` was 64 bits, written and read without a lock. Now 32 bits. | FIXED R2-stm32-06 |
| Low | Blackpill_Zephyr/src/rtos.cpp | CPU faults were reported as "Zephyr fatal error N", or with CFSR 0, because Zephyr passes its own ARM codes and clears CFSR first. The reset reason now gives the code and the address of the instruction. | FIXED R2-stm32-06 |
| Low | Blackpill_Zephyr/src/console.cpp | `send` often answered "not sent", because the can thread had just started another frame. It now uses the queue. | FIXED R2-stm32-06 |
| Low | Blackpill_Zephyr/src/can_link.cpp | Lost receive frames were never counted, and the driver only clears the chip's overrun flag with `CONFIG_CAN_STATS`. Both are fixed; `stats` shows the count. | FIXED R2-stm32-06 |
| Medium | Libraries/amr_imu/src/imu_hw.cpp:378 | A dip on the sensor's supply resets its ranges, but it keeps answering. Rates and accelerations would then read double, with status "ok", and go to the EKF. The ranges are now checked once a second and the sensor is set up again if they changed. All builds share this file. | FIXED R2-stm32-08 |
| Medium | Blackpill_CAN_Software/src/main.cpp, Blackpill_Zephyr/src/main.cpp | An `ESTOP=1` already in the can task's queue survived a CAN outage. After a console `release` during the outage it would go out and latch the hoverboard, while this node reported released. The queue is now emptied while CAN is down. | FIXED R2-stm32-09 (FreeRTOS), R2-stm32-06 (Zephyr) |
| Low | Blackpill_CAN_Software/src/rtos.cpp, Bluepill_IMU_Node/src/tasks.cpp | `tasks` could show a check-in age of about 4294967295 ms, because tasks check in while the table prints. | FIXED R2-stm32-10 |
| Low | Blackpill_CAN_Software/src/rtos.cpp, Blackpill_Zephyr/src/rtos.cpp | The reset reason was printed at start-up, when the USB terminal is not open yet, and was lost. `tasks` now shows it too. | FIXED R2-stm32-10, R2-stm32-06 |
| Low | framework-zephyr `can_mcp2515.c` | A received frame with a length code of 9 to 15 makes the driver write up to 7 bytes past its buffer. No node on this bus sends such frames. | LEFT (Zephyr's code; report it upstream) |
| Low | Blackpill_Zephyr | Zephyr's MCP2515 thread runs above all our threads. A node that floods the bus could starve them. The IWDG then resets the board, which opens the relay. | LEFT (fails safe) |
| Info | .github/workflows/ci.yml | CI does not run the new host test. Add the command from the Blackpill_Zephyr README to the firmware job. | LEFT (not my file) |

### Checked and found sound

- Thread priorities: main at 0 finishes before our threads start. The MCP2515 thread and the USB work queue are cooperative and short.
- The MCP2515 thread needs well under 700 bytes of its 1024-byte stack, estimated from frame sizes in the disassembly. Not measured on a board.
- The USB ring buffers have one producer and one consumer, and the driver calls our callback again after a reconnect.
- The fatal error handler replaces Zephyr's weak one, and runs with interrupts locked. The RTC is disabled in the devicetree, so nothing resets the backup registers.
- `SYS_INIT` EARLY runs before the clock setup, as the comment says.
- I2C bus recovery is compiled in, has its GPIOs, and re-initialises the controller.
- `STM32F4xx` is defined and the real NeoPixel code is in the image. `SystemCoreClock` is 96 MHz before the timers and SPI5 are set up.
- Bluepill: bit timing, filters, bus-off and stuck-mailbox handling, supervisor and reset notes, console hand-over. The Arduino version has the same logic in one loop.
- amr_lights: scenes, rendering, WS2812 timing and buffer sizes. amr_zephyr: `micros()` wraps correctly.

### Checks run

- `pio run`, all SUCCESS: Blackpill_Zephyr (clean build, 152.0 KB flash), Blackpill_CAN_Software, Blackpill_Arduino, Bluepill_IMU_Node (`bluepill` and `bluepill_128k`), Bluepill_Arduino. The Zephyr build prints warnings from Zephyr's own ring buffer header and the linker, none from this project's code.
- Host tests, all passed: safety, lift, indicator, imu, lights, node, and the new `Blackpill_Zephyr/test_host/can_link_host_test.cpp`.
- `git apply --check -R` passes for patches 06 to 11.

### Not checked

- No hardware: the whole Zephyr build, the DFU jump, stack use and timing need the bench list in its README.
- The `blackpill_dfu` and `bluepill_clone` environments were not rebuilt. They use the same sources.
- `tools/blackpill_gui.py`, the lights preview tools and `RTOS_GUIDE` were not reviewed.

### Guide edits

`BUILDS_GUIDE.md` changed in "The devicetree" (INT pin example), "Drivers we no longer write" (MCP2515 row) and "Things that behave differently on Zephyr" (first bullets). `BUILDS_GUIDE.tex` and the PDF are not regenerated.

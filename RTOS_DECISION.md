# FreeRTOS or Zephyr for the STM32 boards

Written 2026-12-16, after both boards were moved to FreeRTOS (see
`STM32_CANbus_Embedded/RTOS_GUIDE.md`). The question: should the Bluepill IMU node and the Blackpill
BODY controller run Zephyr instead?

## Update, 2026-12-22: the port was done anyway

After reading this note, the team asked for the Zephyr port so all three versions can be compared.
The result:

- The body controller runs on Zephyr 4.5 in `STM32_CANbus_Embedded/Blackpill_Zephyr`. It builds
  (149.8 KB flash, 50.1 KB RAM, against 104.2 KB and 39.0 KB on FreeRTOS) and uses Zephyr's own
  CAN (MCP2515), I2C, USB and watchdog drivers. It has not run on a board yet.
- The IMU node was not ported. A bare Zephyr image with its drivers takes 38 KB of the 64 KB flash
  before any of our code, which would leave 2 to 4 KB free. Point 3 below turned out to apply to the
  whole firmware, not only to OTA updates.
- The plain Arduino versions (before the RTOS ports) are back as `Blackpill_Arduino` and
  `Bluepill_Arduino`. All builds compile the same logic files, so there is one copy of the e-stop
  code.

The advice for the robot is unchanged: run the FreeRTOS build until the others have been on the
bench. The comparison is in `STM32_CANbus_Embedded/README.md`, "Three builds of each board", and in
`STM32_CANbus_Embedded/BUILDS_GUIDE.pdf`.

The rest of this note is the original decision, kept as it was written.

## Verdict

Stay on FreeRTOS for now. Zephyr is a good RTOS and has real advantages, but for this robot, on
this timeline, it would cost a rewrite of every piece of hardware code for no gain the robot can
feel. The one feature that could justify it, firmware updates over CAN through MCUboot, does not
fit on the 64 KB Bluepill and is not being worked on yet. If OTA becomes a goal, try Zephyr on the
Blackpill first (it has the flash), once the current firmware has run on the real hardware.

Because of this verdict, no Zephyr port was started at the time (see the update above).

## What was compared

| | FreeRTOS (now) | Zephyr |
|---|---|---|
| Scheduler | preemptive, fixed priorities, 1 kHz tick | the same model: preemptive, fixed priorities, configurable tick |
| Timing on these boards | deterministic; our safety task is 2 ms | as deterministic; no difference the robot would notice |
| Code we keep | everything: Arduino core, Wire, our CAN and NeoPixel drivers, the tested logic | only the pure logic (Safety, Lift, Indicator, IMU maths, lights scenes); all hardware glue is rewritten |
| bxCAN (Bluepill) | our own register driver, tested logic, filter for 2 to 6 IDs | built-in STM32 bxCAN driver |
| MCP2515 (Blackpill) | our own driver, already working on the real module | built-in `microchip,mcp2515` driver |
| MPU9250 | our `amr_imu` library: bias tracking, filter, calibration, frames | built-in `invensense,mpu9250` sensor driver (raw readings); our filter and calibration still have to be ported on top |
| Watchdog | IWDG through the Arduino library, fed by our supervisor task | built-in watchdog API; the supervisor pattern still has to be written |
| Board support | `bluepill_f103c8`, `blackpill_f411ce` in PlatformIO | `stm32_min_dev` (Blue Pill variant) and `blackpill_f411ce` boards exist |
| Flash on the Bluepill | 56.4 KB of 64 KB without the lights | unknown until built; Zephyr can be small, but CAN, I2C, UART, sensor subsystem and a shell add up. Likely similar, not clearly smaller |
| Firmware updates (OTA) | none yet; the Blackpill can reboot into USB DFU | MCUboot is built in, but it needs a bootloader partition plus two image slots. On 64 KB that leaves about 15 to 20 KB per image: our firmware does not fit. Fine on the Blackpill's 512 KB |
| Tooling | PlatformIO, already set up, CI builds both boards | `west`, the Zephyr SDK (several GB), devicetree and Kconfig; or PlatformIO's Zephyr framework, which lags behind upstream |
| Learning curve | the RTOS guide is written for it | new concepts on top of RTOS basics: devicetree overlays, Kconfig, the device model |
| Risk now | low: built, reviewed, host-tested | high: a full rewrite of drivers and glue, none of it testable without the boards |

## Why not now

1. **The robot gains nothing it can feel.** Both kernels give the same priorities, preemption and
   timing. The e-stop path would be no faster and no safer.
2. **Most of the work is hardware glue, and that is exactly what a port throws away.** The parts that
   took bench time (the MCP2515 driver at 1 Mbit/s with a 16 MHz crystal, the bxCAN bit timing that
   matches the hoverboard, the IMU bias tracking, the NeoPixel DMA output) would be redone against
   new APIs, and every one of them would need the bench again.
3. **OTA, the main reason to choose Zephyr, doesn't fit the Bluepill.** MCUboot needs its own space
   plus two copies of the application. On 64 KB the copies would be smaller than our current
   firmware. (Many F103C8 chips have 128 KB in practice, but that is not guaranteed, see the Bluepill
   README "Flash size".)
4. **Tooling and time.** A Zephyr setup means a multi-gigabyte SDK, a new build system, and new
   configuration languages, on a graduation timeline where the hardware has not yet run the current
   firmware.

## When Zephyr would make sense

- You want firmware updates over CAN without opening the robot. Then: Zephyr plus MCUboot on the
  Blackpill (512 KB), keeping the Bluepill on FreeRTOS or moving the IMU to a bigger chip.
- The project grows into more sensors and boards, where Zephyr's ready drivers and devicetree start
  saving more time than the port costs.
- A future team wants an "industry standard" stack to present. Zephyr is a strong story there; the
  task design in this repository (one owner per peripheral, queues between tasks, a supervisor
  feeding the watchdog) carries over to Zephyr one to one, so the RTOS guide stays useful.

## If you still want to switch

A sensible order:

1. Bring the FreeRTOS firmware up on the real boards first, so there is a known-good reference.
2. Port the Blackpill to Zephyr on its own branch (`zephyr-port`). Keep `Safety`, `Lift`, `Indicator`
   and the lights library as they are (they have no hardware calls and their host tests carry
   over). Replace `MCP2515`, `lift_hw`, the console and the task setup with Zephyr drivers and
   threads.
3. Compare on the bench: e-stop timing, CAN error counters, IMU rate, flash and RAM.
4. Only then decide about the Bluepill.

Expect about two to three weeks of part-time work for step 2, most of it on the bench.

## Sources

- [Zephyr board: STM32 Minimum Development Board (Blue Pill)](https://docs.zephyrproject.org/latest/boards/others/stm32_min_dev/doc/index.html)
- [Zephyr binding: invensense,mpu9250](https://docs.zephyrproject.org/latest/build/dts/api/bindings/sensor/invensense,mpu9250.html)
- [Building and using MCUboot with Zephyr](https://docs.mcuboot.com/readme-zephyr)
- [MCUboot minimal configuration (Nordic)](https://nrfconnectdocs.nordicsemi.com/ncs/latest/nrf/samples/dfu/smp_svr_mini_boot/README.html)

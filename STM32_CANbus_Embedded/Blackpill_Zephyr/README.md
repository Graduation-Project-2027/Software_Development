# Blackpill body controller, Zephyr build

The BODY node firmware (WeAct Blackpill STM32F411CEU6 + MCP2515) on Zephyr 4.5. It does the same job
as the FreeRTOS build in [`../Blackpill_CAN_Software`](../Blackpill_CAN_Software/README.md): e-stop
authority (relay, button, Pi watchdog, `SAFETY_STATUS`), lift, stack light, buzzer, IMU frames and
the NeoPixel bars. The CAN protocol and the console commands are the same, so the Pi, the Blackpill
Tool and the bench tests (`hbtest`, `hbdrive`, `canscan`) work with either build.

It has not run on a real board yet. Until it has, flash the FreeRTOS build on the robot and treat
this one as a bench build.

## What is shared and what is new

The logic is compiled from the FreeRTOS folder, so there is one copy of it: `safety.cpp`,
`lift.cpp`, `indicator.cpp`, the protocol header, and the shared libraries `amr_imu` and
`amr_lights`. A fix in any of them reaches all three builds.

This folder holds only what Zephyr does differently:

| File | What it does |
|---|---|
| `src/main.cpp` | the same threads as the FreeRTOS `main.cpp`, on `k_thread` and `k_msgq` |
| `src/rtos.cpp` | thread table, supervisor, watchdog (Zephyr `wdt_*` API on the IWDG), fail-safe on any fatal error |
| `src/can_link.cpp` | the MCP2515 through Zephyr's CAN API and its own `microchip,mcp2515` driver, plus the reset and the "is the chip there" check that driver lacks |
| `src/usb_serial.cpp` | the USB virtual serial port (CDC ACM, device_next USB stack) |
| `src/console.cpp` | the FreeRTOS console with its serial and queue calls swapped for Zephyr ones |
| `src/lift_hw.cpp` | the same timer registers as before, DIR and limit pins from the devicetree |
| `src/bootloader.cpp` | `dfu` command: the jump to the ST bootloader now runs from a `SYS_INIT` hook |
| `zephyr/app.overlay` | every pin, with its active level (devicetree) |
| `zephyr/prj.conf` | which kernel features and drivers are built in (Kconfig) |

## Things that behave differently

- **The MCP2515 INT pin must be wired (PB0).** Zephyr's driver waits for the interrupt; the old
  driver polled over SPI and ignored INT. Without the wire nothing is received, and only about two
  frames a second go out: the firmware sees that a frame was never reported sent, says so on the
  console and restarts the chip.
- If the MCU watchdog does not start, the relay stays open, `SAFETY_STATUS` reports the power as off,
  and `status` and `tasks` say why. The other builds have no such check.
- A missing or unplugged MCP2515 is reported and retried every second, as before. Zephyr's driver
  never checks for the chip, so `src/can_link.cpp` reads its registers over SPI every 100 ms.
- The `can` command shows the error state (`error-active`, `error-passive`, `bus-off`) and the error
  counters instead of the raw MCP2515 registers. Bus-off recovery is automatic, as before.
- `tasks` shows stack sizes and free space in bytes, not words. After a CPU fault it shows the address
  of the faulting instruction (`arm-none-eabi-addr2line -e firmware.elf 0x...` gives the source line).
- The I2C bus recovery after a reset mid-read is done by Zephyr's I2C driver. It no longer says which
  line was stuck low.
- The pins and their active levels moved from `include/config.h` into `zephyr/app.overlay`. Every
  other setting in `include/config.h` is the same as the FreeRTOS build: keep the two files in step.

## Build and flash

Same as the other builds: open this folder in VS Code with PlatformIO, or

```
pio run                      # build
pio run -t upload            # flash over SWD (ST-Link)
pio run -e blackpill_dfu -t upload   # flash over USB DFU (hold BOOT0, tap NRST, release BOOT0)
pio device monitor           # console, any baud rate
```

The first build downloads Zephyr (about 200 MB plus its modules); that took 30 minutes here. After
that it builds in about a minute.

The build output is in `~/.platformio/build/amr_blackpill_zephyr`, not in `.pio`. Zephyr's scripts
break on the spaces in this repository's path, so `platformio.ini` moves the build folder, and
`zephyr/CMakeLists.txt` names the overlay and `prj.conf` relative to itself. Keep both, or the build
fails with "unrecognized arguments".

Flash 152.3 KB of 512 KB, RAM 50.3 KB of 128 KB (FreeRTOS build: 104.7 KB and 39.5 KB). The extra is
mostly the USB stack and the driver model. The guide `../BUILDS_GUIDE.pdf` explains the devicetree,
Kconfig and the FreeRTOS to Zephyr mapping.

## Host test

`test_host/can_link_host_test.cpp` runs `src/can_link.cpp` on a PC against a small model of the chip
and Zephyr's driver: chip missing, unplugged or reset, INT wire missing, bus held dominant, bit timing.

```
g++ -std=c++17 -Itest_host/fake -Isrc test_host/can_link_host_test.cpp src/can_link.cpp -o can_link_test && ./can_link_test
```

## Bench checklist before the robot

1. Flash it and open the console: `version`, `tasks`, `status`.
2. `can` should show `error-active`. `selftest` should loop a frame back.
3. With the hoverboard on the bus: `hbtest`, then `canscan`.
4. Press the e-stop button: the relay must open within one safety cycle and `status` must show the
   cause. Release it with `release`.
5. Pull the MCP2515 module's SPI plug while it runs: the console must report it within a second, the
   board must not restart, and CAN must come back when it is plugged in again. Do the same with the
   IMU, and once with the IMU's SDA shorted to GND.
6. Type `dfu`: the board must show up as "STM32 BOOTLOADER".
7. Unplug the USB terminal and plug it back: the console must come back.
8. Leave it running for an hour with the Pi sending commands; `stats` should show no queue drops and
   `tasks` no missed check-ins.

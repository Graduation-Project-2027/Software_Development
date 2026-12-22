# Three builds of the STM32 firmware

Written 2026-12-22. This guide explains why the body controller exists three times (plain Arduino,
FreeRTOS, Zephyr), what each version does differently, and how to build and flash each one. It
assumes you have read the RTOS guide (`RTOS_GUIDE.pdf`) or know what a task and a queue are. You don't
need to know anything about Zephyr yet.

## The short version

All three versions do the same job. They switch the hoverboard relay, read the e-stop button, watch
the Pi, run the lift, the stack light, the buzzer, the IMU and the NeoPixel bars. They send the same
CAN frames and answer the same console commands. The Pi can't tell which one is running, and neither
can the Blackpill Tool.

What changes is how the chip shares its time between those jobs:

| Version | Folder | How the jobs share the CPU |
|---|---|---|
| Plain Arduino | `Blackpill_Arduino` | one `loop()` calls every job in turn, as fast as it can |
| FreeRTOS | `Blackpill_CAN_Software` | seven tasks with priorities; the kernel switches between them |
| Zephyr | `Blackpill_Zephyr` | the same seven jobs as Zephyr threads, on Zephyr's own drivers |

The IMU node (Bluepill) has a plain Arduino and a FreeRTOS version. It has no Zephyr version, because
Zephyr doesn't fit in its 64 KB of flash with room to spare (see the section on the Bluepill).

Put the FreeRTOS build on the robot. The other two have not run on the real hardware since they were
rebuilt around the shared code.

## One e-stop press, three ways

Following one event through each version shows the difference better than a table.

**Plain Arduino.** `loop()` reads the button, runs the safety logic, writes the relay, then moves on
to the CAN controller, the lift, the IMU, the lights and the console, and starts again. A press is
handled the next time `loop()` comes round to the button. That is usually well under a millisecond,
but if one job is slow (a long console reply, a sensor that stops answering), the button waits for it.

**FreeRTOS.** The safety task wakes every 2 ms with the highest priority after the supervisor. If the
console task is halfway through a long reply when the 2 ms are up, the kernel stops it, runs the
safety task, and lets the console continue afterwards. A slow job can no longer delay the e-stop. The
safety task posts the ESTOP frame to a queue, and the CAN task sends it.

**Zephyr.** Exactly the same structure: a safety thread every 2 ms at a high priority, a message
queue to the CAN thread. The difference is underneath. The CAN thread hands the frame to Zephyr's
CAN driver, which talks to the MCP2515 for us. In the other two builds that driver is our own code.

## What the three versions share

There is one copy of the logic. These files live in the FreeRTOS folders and every build compiles
them:

| Code | File |
|---|---|
| e-stop logic | `Blackpill_CAN_Software/src/safety.cpp` |
| lift controller | `Blackpill_CAN_Software/src/lift.cpp` |
| stack light and buzzer | `Blackpill_CAN_Software/src/indicator.cpp` |
| CAN protocol | `Blackpill_CAN_Software/include/protocol.h` |
| MCP2515 driver (Arduino and FreeRTOS only) | `Blackpill_CAN_Software/lib/MCP2515` |
| IMU node logic | `Bluepill_IMU_Node/src/node_logic.cpp` |
| IMU driver and filter | `Libraries/amr_imu` |
| NeoPixel scenes and output | `Libraries/amr_lights` |

A fix in any of them reaches all builds, and the host tests in CI check this shared code. Each build
folder keeps only what differs: its `main.cpp`, its console, and the code that touches the hardware.

Keep the settings in step by hand. Each build has its own `include/config.h`, and the timeouts, lift
tuning and IMU settings in them must stay the same.

## How Zephyr is put together

Zephyr does the same scheduling job as FreeRTOS, but it is a much bigger system. FreeRTOS gives you
a scheduler and queues, and you write or borrow every driver yourself. Zephyr also comes with drivers
for most chips and sensors and a build system that configures them. That is where the new words come
from.

### The devicetree: which pins do what

In the FreeRTOS build the pins are `#define`s in `include/config.h`. In Zephyr they are in a
devicetree file, `zephyr/app.overlay`. It is a text description of the board: which peripherals are
switched on, which pins they use, and what is connected to them. For example, this is the MCP2515:

```
&spi1 {
	cs-gpios = <&gpioa 4 GPIO_ACTIVE_LOW>;
	mcp2515: can@0 {
		compatible = "microchip,mcp2515";
		spi-max-frequency = <8000000>;
		int-gpios = <&gpiob 0 (GPIO_ACTIVE_LOW | GPIO_PULL_UP)>;
		osc-freq = <16000000>;
	};
};
```

That tells Zephyr there is an MCP2515 on SPI1, with its chip select on PA4, its interrupt on PB0 and
a 16 MHz crystal. Zephyr then starts its MCP2515 driver for it before `main()` runs. The application
never opens the SPI bus itself.

The relay, the button and the lights are listed under `zephyr,user` with their active level. The
code then works with logical values: `gpio_pin_set_dt(&RELAY, 1)` means "close the relay", whether
the driver needs a high or a low pin. If the relay board changes to active low, only the overlay
changes.

The board file Zephyr ships for the Blackpill switches on a serial port on PA9 and PA10, a PWM timer
on PB6 and PB7, and I2C1 on PB8 and PB9. This robot uses those pins for other things (jack LED,
NeoPixel data, lift encoder, lift direction), so the overlay switches all of them off. If you add a
peripheral, check that its pins are free in `zephyr/app.overlay` as well as on the wiring diagram.

### Kconfig: which parts of Zephyr are built in

`zephyr/prj.conf` lists the features to compile in: `CONFIG_CAN=y`, `CONFIG_CAN_MCP2515=y`,
`CONFIG_WATCHDOG=y`, the USB stack, the C library with float printing, and so on. Anything not listed
is left out, which is how Zephyr stays small on small chips. If a driver call does nothing, or the
build cannot find a function, the option for it is usually missing here.

### Threads and queues

The code maps one to one onto what you know from FreeRTOS:

| FreeRTOS | Zephyr | Notes |
|---|---|---|
| `xTaskCreateStatic` | `k_thread_create` | stacks are `K_THREAD_STACK_DEFINE`, sizes in bytes |
| priority 7 = most urgent | priority 1 = most urgent | Zephyr counts the other way |
| `vTaskDelayUntil` | `k_sleep(K_TIMEOUT_ABS_MS(t))` | wrapped in `rtos::sleepUntilNext` in both builds |
| `xQueueSend` / `xQueueReceive` | `k_msgq_put` / `k_msgq_get` | same fixed-size copy semantics |
| `xTaskNotify` | a semaphore plus a value | `rtos::notify` / `rtos::waitNotify` |
| `taskENTER_CRITICAL` | `irq_lock` | inside `IrqLock`, as before |
| IWDG library | `wdt_install_timeout`, `wdt_feed` | the supervisor feeds it as before |
| hard fault handler | `k_sys_fatal_error_handler` | relay open, lift off, reason saved, reset |

The task table, the supervisor and the deadlines are the same as in the FreeRTOS build. `tasks` on
the console prints the same table.

### Drivers we no longer write

| Job | FreeRTOS build | Zephyr build |
|---|---|---|
| MCP2515 | our driver, polled over SPI | Zephyr's `microchip,mcp2515` driver, interrupt driven; our code only resets the chip and checks it is there |
| MPU9250 bus | Arduino `Wire` | Zephyr I2C (`i2c_burst_read`), bus recovery by the driver |
| USB serial port | the Arduino core's CDC | Zephyr's CDC ACM class (USB `device_next` stack) |
| watchdog | Arduino `IWatchdog` | Zephyr watchdog API on the IWDG |
| lift timers, NeoPixel DMA | our register code | the same register code; Zephyr has no driver that does exactly this |

## Things that behave differently on Zephyr

- **Wire the MCP2515 INT pin to PB0.** Zephyr's driver waits for the interrupt. The other builds poll
  and leave INT unused, so it may not be connected on your board. Without it the board receives
  nothing, sends only about two frames a second, and the console asks about the INT wire.
- If the MCU watchdog doesn't start, the Zephyr build keeps the relay open and says so in `status`.
  The other builds don't check this.
- Zephyr's driver never checks that the MCP2515 is really there. Our code in `src/can_link.cpp` does it
  every 100 ms, so a missing or unplugged module is reported and retried every second, as in the
  other builds.
- The `can` command shows the error state (error-active, error-passive, bus-off) and the two error
  counters, not the MCP2515's raw registers.
- `tasks` reports stack sizes in bytes, not words.
- After a reset in the middle of an IMU read, the I2C driver frees the bus but doesn't say which line
  was stuck.

## Building and flashing

Every version builds the same way. Open its folder in VS Code with the PlatformIO extension and use
the build and upload buttons, or use a terminal in the folder:

```
pio run                               # build
pio run -t upload                     # flash over SWD with an ST-Link
pio run -e blackpill_dfu -t upload    # Blackpill over USB DFU: hold BOOT0, tap NRST, release BOOT0
pio device monitor                    # console
```

The Bluepill builds use `-e bluepill`, and `-e bluepill_clone` for boards with a clone chip.

The first Zephyr build downloads Zephyr 4.5 and its modules. That took 30 minutes on this laptop
(most of it cloning the modules with git). Every build after that takes under a minute.

Zephyr's build scripts break on spaces in paths, and this repository sits in a folder with spaces.
Two settings work around that, so you don't have to move the repository:

- `zephyr/CMakeLists.txt` names `app.overlay` and `prj.conf` relative to its own folder.
- `platformio.ini` puts the build output in `~/.platformio/build/amr_blackpill_zephyr` instead of
  `.pio` inside the project.

If you see "unrecognized arguments: Shit Here We Go Again..." in a Zephyr build, one of the two was
undone.

## Why the Bluepill has no Zephyr version

Before porting the IMU node, a test image was built for the Bluepill with Zephyr and only the drivers
the node needs: CAN, I2C, UART, the watchdog and printf with floats. It had no application code and
already used 38.1 KB of the 64 KB flash. The node's own code is about 18 KB, and the maths library
adds a few more. That would leave 2 to 4 KB of flash and about 3 KB of RAM. It might build, but the
next feature would not fit, so the node stays on FreeRTOS and Arduino.

Most F103C8 chips have 128 KB of flash in practice (see the Bluepill README, "Flash size"), and a
128 KB build would fit easily. That is not guaranteed for every Bluepill, though, so it wasn't done.

## Bench checks before trusting a build

Run these on a new build, in this order, before it goes on the robot:

1. Flash it and open the console. `version`, `tasks` and `status` must answer.
2. `can` must show the controller ready; `selftest` must loop a frame back.
3. With the hoverboard on the bus: `hbtest`, then `canscan`.
4. Press the e-stop button. The relay must open at once, and `status` must show the cause. Release it
   with `release`.
5. Close the terminal and open it again. The console must come back.
6. Leave it running for an hour with the Pi sending commands. `stats` must show no queue drops and
   `tasks` no missed check-ins.

## Which one to use

On the robot, the FreeRTOS build. It is the one the RTOS guide explains, and a slow job cannot delay
the e-stop.

To read or explain the firmware, the plain Arduino build. Everything happens in one loop, in order,
and there is nothing to know about tasks.

For a presentation, or if firmware updates over CAN become a goal, the Zephyr build. Zephyr has a
bootloader (MCUboot) that can take a new image over the bus, and the Blackpill has the flash for it.
That would be the next step for this version, after the bench checks above.

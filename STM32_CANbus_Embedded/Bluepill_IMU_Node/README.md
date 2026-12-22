# Bluepill IMU node

Firmware for the robot's IMU node: a Bluepill (STM32F103C8) with a TJA1050 transceiver on its
built-in CAN controller, reading an MPU9250. It runs the orientation filter at 200 Hz and sends the
same frames as the Blackpill does today (0x2A0 to 0x2A3), so the Pi doesn't know or care which
board sends them. The IMU code itself is shared with the Blackpill:
[`../Libraries/amr_imu`](../Libraries/amr_imu/README.md).

Nothing on this node is safety related. If it stops, the Pi's EKF carries on with wheel odometry
and the lidar.

The firmware runs on FreeRTOS, one task per job (see [Tasks](#tasks)).

It can also drive the robot's NeoPixel light bars
([`../Libraries/amr_lights`](../Libraries/amr_lights/README.md)), data on PA7, but only in the
`bluepill_128k` build: FreeRTOS and the lights together don't fit in 64 KB (see
[Flash size](#flash-size)). The Blackpill can drive the lights instead. With the lights on, the node
also receives SAFETY_STATUS, BODY_CMD, LIFT_STATUS and the hoverboard status frame (six IDs in the
hardware filter). The lights only show what the other nodes report: the e-stop works without them.

- [Wiring](#wiring)
- [Building and flashing](#building-and-flashing)
- [Flash size](#flash-size)
- [Tasks](#tasks)
- [Console](#console)
- [LED](#led)
- [What the firmware does](#what-the-firmware-does)
- [Moving the IMU off the Blackpill](#moving-the-imu-off-the-blackpill)
- [Testing](#testing)
- [Project layout](#project-layout)
- [Status](#status)

## Wiring

The node sits on the HB PCB ([wiring.md, section 8](https://github.com/Graduation-Project-2027/Electrical_Development/blob/main/docs/wiring.md#8-hoverboard-mainboard-hb-pcb-and-imu-node)).

| Bluepill pin | Signal | Connects to |
|---|---|---|
| 5V | power in | HB PCB 5 V |
| G | ground | HB PCB ground |
| PB8 | CAN RX (remapped) | TJA1050 RXD. PB8 is 5 V tolerant, so no divider |
| PB9 | CAN TX (remapped) | TJA1050 TXD |
| PB6 | I2C1 SCL | MPU9250 SCL |
| PB7 | I2C1 SDA | MPU9250 SDA |
| PB0 | data ready | MPU9250 INT. Optional: without it the node reads on a timer |
| 3.3 | 3.3 V out | MPU9250 VCC |
| PA9 | USART1 TX | USB-serial adapter RX (console) |
| PA10 | USART1 RX | USB-serial adapter TX |
| SWDIO, SWCLK, GND, 3.3 | SWD | ST-Link, for flashing |
| PA7 | SPI1 MOSI (DMA) | NeoPixel data, through a 5 V level shifter. Only if the light bars are on this node |

The MPU9250's AD0 goes to GND (address 0x68). The TJA1050 runs from 5 V; leave its terminator off
unless this node ends up at one end of the bus.

There is no USB console on this board. On the F103, USB and CAN share one block of packet memory and
can't run at the same time, so the console is on USART1 through any 3.3 V USB-serial adapter
(CH340, CP2102, FTDI). Connect only TX, RX and GND, not the adapter's 5 V, while the node is powered
from the robot.

## Building and flashing

Flash with an ST-Link on the SWD header. In VS Code, open this folder with the PlatformIO extension
and press Upload, or from a terminal in this folder:

```bash
pio run -t upload                      # build and flash over SWD
pio run -e bluepill_clone -t upload    # the same for a CS32F103 / CKS32F103 clone chip
pio run -e bluepill_128k -t upload     # with the NeoPixel lights, for chips with 128 KB of flash
pio device monitor                     # console, 115200 baud
```

| Environment | Lights | Flash used | RAM used (static) |
|---|---|---|---|
| `bluepill` | off | 56.5 KB of 64 KB | 13.2 KB of 20 KB |
| `bluepill_clone` | off | the same | the same |
| `bluepill_128k` | on | 69.5 KB of 128 KB | 15.5 KB of 20 KB |

The RAM figure includes the task stacks, which are allocated statically. There is no FreeRTOS heap.

The versions are pinned in `platformio.ini`, so every machine and CI build the same thing:
`platform = ststm32@12.1.1` (Arduino core 1.9.0, GCC 9) and STM32duino FreeRTOS 10.3.3 (FreeRTOS
kernel 10.3.1). The build once broke when an unpinned platform moved to a newer toolchain.

On Windows the `pio` command is `%USERPROFILE%\.platformio\penv\Scripts\pio.exe` if it isn't on the
PATH. On Linux, the ST-Link needs the PlatformIO udev rules once (see the
[top-level README](../../README.md#laptop-setup-once)).

Many Bluepills carry a clone chip. OpenOCD refuses those with "UNEXPECTED idcode"; the
`bluepill_clone` environment accepts their ID. They usually run CAN fine. If yours misbehaves on
the bus and a genuine STM32 doesn't, the chip is the first suspect.

## Flash size

The STM32F103C8 is sold as a 64 KB part, and the plain `bluepill` build fits in that. Most C8 chips
actually have 128 KB, the same die as the F103CB, but ST only tests the first 64 KB. The lights
library adds about 13 KB, which pushes the build past 64 KB, so the lights live in their own
environment, `bluepill_128k`. It tells the linker the chip has 128 KB and tells OpenOCD the same
(`set FLASH_SIZE 0x20000`).

You can't ask the chip. Its flash size register says 64 KB on every C8, whether the upper half is
there or not, so `st-info --probe` and OpenOCD both report 64 KB. What works is writing the upper
half and reading it back:

1. Run `pio run -e bluepill_128k -t upload`. OpenOCD writes the whole image, then reads it back
   (`verify`).
2. "Verified OK" at the end means the upper half is there and holds the data. An error during the
   write or a failed verify means the chip really has 64 KB: flash the `bluepill` build instead and
   let the Blackpill drive the lights.

A chip that passes has still not been tested by ST above 64 KB. That is fine for a light show, which
is why only the lights depend on it. On a clone chip, add the clone's `upload_flags` line to the
`bluepill_128k` environment too.

## Tasks

FreeRTOS runs five tasks. Each one owns its hardware, and the others reach it through a queue, so no
two tasks ever touch the same peripheral.

| Task | Priority | Period | Stack | Owns |
|---|---|---|---|---|
| supervisor | 5 (highest) | 100 ms | 1 KB | the MCU watchdog |
| can | 4 | 1 ms | 1.5 KB | bxCAN: receive, dispatch, IMU frames out, bus state events |
| imu | 3 | 1 ms | 2 KB | the MPU9250 on I2C1 and its INT pin, the filter |
| indicate | 2 | 20 ms | 1.5 KB | the LED, and with the lights on every `lights::` call |
| console | 1 (lowest) | 5 ms | 2 KB | USART1 commands |

How data moves between them:

- can to imu: IMU_CMD frames (0x2A8), queue of 2.
- imu to can: IMU frames to send, queue of 8. The can task takes a frame off the queue only once a
  transmit mailbox has accepted it, up to three per pass, as before.
- can to indicate, with the lights on: every frame received or sent, queue of 16.
- The hoverboard's wheel speeds go from can to imu through a short critical section, so the IMU never
  reads half an update.
- Console output: a mutex keeps lines whole. The console task waits for room in the UART buffer.
  Every other task waits at most 2 ms for the mutex and drops its line if the buffer is full, so a
  busy console never slows CAN or the IMU down.
- The `imu` and `lights` commands run in the task that owns that state. The console hands the
  command over, waits, and prints the reply.

The stack sizes leave room to spare. `tasks` shows how much of each stack has never been used, so they
can be trimmed once the node has run on the robot for a while.

The supervisor reloads the 1 s watchdog only while every task checks in within its deadline (can
100 ms, indicate 200 ms, imu 500 ms, console 1 s). When one doesn't, it prints which task, stops
reloading, and the watchdog resets the node. The start-up banner then names the task, for example
"Last reset: MCU watchdog: task 'imu' stopped checking in". A stack overflow or a failed FreeRTOS
assert also resets the node and says so after the restart. These notes sit in a backup register,
which survives a reset but not a power cycle.

The IMU library calls `delay()` while it sets up the sensor. The firmware replaces the Arduino core's
`yield()` so that, once the scheduler runs, those waits sleep instead of spinning, and the tasks below
the IMU keep running.

## Console

115200 baud, 8N1. A banner with the reset cause prints at start-up, and events (sensor found or
lost, bias measured, CAN state changes) print with a time stamp.

| Command | What it does |
|---|---|
| `help` | the command list |
| `status` | CAN state, error counters and frame counts, bit timing, the hoverboard's wheel speeds, IMU summary |
| `imu` | IMU found or not (and why not), roll / pitch / yaw, rates, acceleration, magnetometer, gyro bias, bias updates |
| `imu cal` | measure the gyro bias again. Keep still about a second; yaw restarts at 0 |
| `imu magcal [s]` | magnetometer calibration: turn the sensor every way for s seconds (default 30), then paste the printed lines into `config.h` |
| `lights ...` | the NeoPixel lights (`bluepill_128k` only); see the [library README](../Libraries/amr_lights/README.md) |
| `log off\|rx\|all` | trace received frames (rx) or all frames. Lines are dropped rather than slow CAN or the IMU down |
| `tasks` | each task's state, priority, unused stack, time since its last check-in, worst gap, deadline and misses; the watchdog state; frames and lines lost between tasks |
| `version` | firmware version and build date |
| `reboot` | restart the node |

The `imu` command is the same code as on the Blackpill, so the output reads the same.

## LED

The green LED on PC13 shows the node's state, most important first:

| LED | Meaning |
|---|---|
| fast flicker (10 Hz) | the MPU9250 doesn't answer. Type `imu` for the reason |
| on steady | CAN didn't start, or nobody acknowledges our frames (error passive or bus off). Type `status` |
| blinking at 2 Hz | measuring the gyro bias: keep the robot still |
| short flash once a second | running |

## What the firmware does

**IMU.** Exactly what the Blackpill does, from the same source: MPU9250 at 200 Hz with 20 Hz
low-pass filters, Mahony filter, gyro bias measured at start-up and then kept up to date while the
wheels stand still, magnetometer at 20 Hz. The frames and their rates are in the
[library README](../Libraries/amr_imu/README.md#frames). With the INT wire on PB0, every sample is
read as soon as the sensor has it, so none is read twice or skipped. If PB0 sees no pulse for
100 ms the node says so on the console and reads on a 200 Hz timer instead.

**What it listens to.** Without the lights, the bxCAN's hardware filter lets only two IDs through:

- the hoverboard's motion frame (0x281 for `HOVERBOARD_NODE_ID 1`). Both wheels at 0 rpm and a frame
  less than 200 ms old means the robot can't be turning, so whatever the gyro still reads is bias.
  Without the hoverboard the bias stays where the start-up measurement put it.
- IMU_CMD (0x2A8) from the Pi: `1` measures the gyro bias again, `2` starts a magnetometer
  calibration. On the Pi: `ros2 service call /imu/calibrate_gyro std_srvs/srv/Trigger`.

**CAN.** 1 Mbit/s from the 36 MHz APB1 clock: prescaler 3, 12 time quanta, sample point 75 %, the
same as the hoverboard board. Automatic bus-off recovery is on. When nobody acknowledges our frames
(alone on the bus, wrong bitrate, CAN_H and CAN_L swapped), the three transmit mailboxes fill and stay
full; after 20 ms they are emptied, so the Pi gets fresh samples, not old ones, once the bus works.
The IMU frames take about 40 kbit/s, 4 % of the bus.

**Robustness.** A 1 s MCU watchdog, fed by the supervisor task only while every task is on time
(see [Tasks](#tasks)). Every start (power-up, reset button, watchdog) frees the I2C bus
first, in case the sensor was left half way through a byte, then resets the sensor. A sensor that
stops answering is looked for again every 2 s. Once a second the node also checks that the sensor still
has its measuring ranges, because a dip on its supply resets them and every rate would read double. If the transceiver has no power, its RXD holds the
CAN controller in initialisation; the node retries every second and says why on the console.

## Moving the IMU off the Blackpill

1. Flash this firmware and wire the node with the sensor (table above). On the bench, power it from
   the ST-Link or the adapter only if the TJA1050 still gets 5 V from somewhere.
2. On the Blackpill, set `IMU_ENABLED 0` in `include/config.h` and flash it. Only one node may send
   the IMU frames: two senders would mix their sample counters and the Pi would drop most sets.
3. Power up with the robot still. The LED blinks at 2 Hz for about a second, then flashes once a
   second.
4. On the Pi: `candump can0,2A0:7F0` shows 0x2A0 to 0x2A2 at 100 Hz and 0x2A3 at 20 Hz, and
   `ros2 topic hz /imu/data` reads about 100.
5. Check the axes: tip the robot nose down and `imu` must show positive pitch; turn it left on the
   spot and gyro z must be positive. If not, set `IMU_MOUNT_YAW_DEG` / `IMU_MOUNT_UPSIDE_DOWN`.
6. Stand still for a minute with the hoverboard on: `imu` shows the bias update count growing and
   "wheels still".

## Configuration

[`include/config.h`](include/config.h): CAN retry and stuck-mailbox times, the hoverboard's node ID
and motion timeout, LED and console, and the IMU block. Its values match the Blackpill's on purpose.
[`platformio.ini`](platformio.ini): `CAN_BITRATE` (all nodes must match), the serial buffer sizes,
the pinned platform and FreeRTOS versions. Task periods, priorities, stacks and deadlines are in
[`src/tasks.cpp`](src/tasks.cpp).

## Testing

The bit timing, the wheel gate and the LED patterns ([`src/node_logic.cpp`](src/node_logic.cpp))
have no hardware dependency and have a host test. It also checks that the timing for the
hoverboard's 32 MHz clock comes out the same as the hoverboard's own driver.

```bash
g++ -std=c++17 -Isrc test_host/node_host_test.cpp src/node_logic.cpp -o node_test && ./node_test
```

On Windows without a compiler: `pip install ziglang`, then `python -m ziglang c++` instead of `g++`.
The IMU maths is tested in the [library](../Libraries/amr_imu/README.md#testing). CI runs both and
builds the firmware.

## Project layout

```text
Bluepill_IMU_Node/
├── platformio.ini              envs: bluepill (SWD), bluepill_clone (CS32/CKS32 chips), bluepill_128k (lights)
├── include/config.h            pins, CAN, LED, IMU and lights settings
├── include/STM32FreeRTOSConfig.h   FreeRTOS settings: 1 kHz tick, static allocation only
├── src/main.cpp                the can, imu and indicate tasks, start-up
├── src/tasks.{h,cpp}           task table, supervisor and watchdog, the "tasks" command, reset notes
├── src/bxcan.{h,cpp}           the F103's CAN controller, register level, polled
├── src/node_logic.{h,cpp}      bit timing, wheel gate, LED patterns (hardware independent)
├── src/console.{h,cpp}         USART1 console and its task, shared output
├── src/app.h                   state shared with the console
└── test_host/                  host test of node_logic
                                the IMU code: ../Libraries/amr_imu (shared with the Blackpill)
                                the NeoPixel lights: ../Libraries/amr_lights (either board)
```

## Status

| Verified | Not yet verified |
|---|---|
| All three environments build with no warnings from this project's code | Everything on a real Bluepill: CAN, I2C, INT pin, LED, console, NeoPixel output |
| Host tests: bit timing (Bluepill and hoverboard clocks), wheel gate, LED | The FreeRTOS version has not run on any hardware yet: task timing, stack use, the supervisor and the reset notes are untested |
| The IMU code itself runs on the Blackpill with the real sensor | A clone chip (CS32F103 / CKS32F103) on the bus |
| | Flashing `bluepill_128k` onto a chip with 128 KB |

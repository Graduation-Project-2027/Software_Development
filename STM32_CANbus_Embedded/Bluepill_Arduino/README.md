# Bluepill IMU node, plain Arduino build

This is the IMU node firmware as it was before the FreeRTOS port: one `loop()`, no tasks. It sends
the same frames and has the same console as the FreeRTOS build in
[`../Bluepill_IMU_Node`](../Bluepill_IMU_Node/README.md). See
[../README.md](../README.md#three-builds-of-each-board) for how the builds compare.

The node logic (`node_logic.cpp`) is compiled from `../Bluepill_IMU_Node`, and the IMU code from
`../Libraries/amr_imu`, so fixes there reach this build too. The NeoPixel option (`bluepill_128k`)
exists only in the FreeRTOS build.

Build and upload: `pio run -t upload` here (ST-Link on SWD).

The rest of this file is the README from before the port.

---


Firmware for the robot's IMU node: a Bluepill (STM32F103C8) with a TJA1050 transceiver on its
built-in CAN controller, reading an MPU9250. It runs the orientation filter at 200 Hz and sends the
same frames as the Blackpill does today (0x2A0 to 0x2A3), so the Pi doesn't know or care which
board sends them. The IMU code itself is shared with the Blackpill:
[`../Libraries/amr_imu`](../Libraries/amr_imu/README.md).

Nothing on this node is safety related. If it stops, the Pi's EKF carries on with wheel odometry
and the lidar.

It can also drive the robot's NeoPixel light bars
([`../Libraries/amr_lights`](../Libraries/amr_lights/README.md)), data on PA7. With `LIGHTS_ENABLED 1`
it also receives SAFETY_STATUS, BODY_CMD, LIFT_STATUS and the hoverboard status frame (six IDs in the
hardware filter). The lights only show what the other nodes report: the e-stop works without them.

- [Wiring](#wiring)
- [Building and flashing](#building-and-flashing)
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
pio device monitor                     # console, 115200 baud
```

On Windows the `pio` command is `%USERPROFILE%\.platformio\penv\Scripts\pio.exe` if it isn't on the
PATH. On Linux, the ST-Link needs the PlatformIO udev rules once (see the
[top-level README](../../README.md#laptop-setup-once)).

Many Bluepills carry a clone chip. OpenOCD refuses those with "UNEXPECTED idcode"; the
`bluepill_clone` environment accepts their ID. They usually run CAN fine. If yours misbehaves on
the bus and a genuine STM32 doesn't, the chip is the first suspect. The build is about 48 KB, so it
fits the 64 KB parts.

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
| `log off\|rx\|all` | trace received frames (rx) or all frames. Lines are dropped rather than slow the IMU loop down |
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

**What it listens to.** The bxCAN's hardware filter lets only two IDs through:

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

**Robustness.** A 1 s MCU watchdog. Every start (power-up, reset button, watchdog) frees the I2C bus
first, in case the sensor was left half way through a byte, then resets the sensor. A sensor that
stops answering is looked for again every 2 s. If the transceiver has no power, its RXD holds the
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
[`platformio.ini`](platformio.ini): `CAN_BITRATE` (all nodes must match), the serial buffer sizes.

## Testing

The bit timing, the wheel gate and the LED patterns ([`src/node_logic.cpp`](../Bluepill_IMU_Node/src/node_logic.cpp))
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
├── platformio.ini              envs: bluepill (SWD), bluepill_clone (CS32/CKS32 chips)
├── include/config.h            pins, CAN, LED, IMU settings
├── src/main.cpp                CAN dispatch, IMU frames out, LED, watchdog
├── src/bxcan.{h,cpp}           the F103's CAN controller, register level, polled
├── src/node_logic.{h,cpp}      bit timing, wheel gate, LED patterns (hardware independent)
├── src/console.{h,cpp}         USART1 console
├── src/app.h                   state shared with the console
└── test_host/                  host test of node_logic
                                the IMU code: ../Libraries/amr_imu (shared with the Blackpill)
                                the NeoPixel lights: ../Libraries/amr_lights (either board)
```

## Status

| Verified | Not yet verified |
|---|---|
| Builds without warnings, about 61 KB of 64 KB with the lights (48 KB without) | Everything on a real Bluepill: CAN, I2C, INT pin, LED, console, NeoPixel output |
| Host tests: bit timing (Bluepill and hoverboard clocks), wheel gate, LED | A clone chip (CS32F103 / CKS32F103) on the bus |
| The IMU code itself runs on the Blackpill with the real sensor | |

# STM32 CAN bus embedded software

Firmware for the STM32 nodes on the LEVERAGE AMR's CAN bus, besides the hoverboard motor board
([../Hoverboard_Firmware](../Hoverboard_Firmware/README.md)).

| Folder | Contents |
|---|---|
| [Blackpill_Arduino](Blackpill_Arduino/README.md) | The BODY node firmware as a plain Arduino loop, no RTOS (see "Three builds" below) |
| [Blackpill_Zephyr](Blackpill_Zephyr/README.md) | The BODY node firmware on Zephyr 4.5 |
| [Bluepill_Arduino](Bluepill_Arduino/README.md) | The IMU node firmware as a plain Arduino loop, no RTOS |
| [Libraries/amr_zephyr](Libraries/amr_zephyr) | `millis()`, `micros()` and `delay()` for the Zephyr builds |
| [Blackpill_CAN_Software](Blackpill_CAN_Software/README.md) | **BODY node**, FreeRTOS build: WeAct Blackpill STM32F411CEU6 + MCP2515. E-stop authority (hoverboard power relay, e-stop button, Pi watchdog, `SAFETY_STATUS`), the lift, the stack light and the buzzer, plus the **Blackpill Tool** to build, upload over SWD or DFU and use the debug terminal |
| [Bluepill_IMU_Node](Bluepill_IMU_Node/README.md) | **IMU node**, FreeRTOS build: Bluepill STM32F103C8 with its built-in CAN and a TJA1050, reading the MPU9250 and sending the IMU frames 0x2A0-0x2A3. Takes the IMU over from the Blackpill; console on USART1 |
| [Docs](Docs) | Board references ([Blackpill pinout](Docs/Blackpill_Pinout.jpg)) |
| [RTOS_GUIDE.md](RTOS_GUIDE.md) | How the two STM32 boards run on FreeRTOS: what an RTOS is (from zero), every task and queue, how to build, flash, read the `tasks` command and debug a hang |
| [Libraries](Libraries) | Code shared between the boards: [amr_imu](Libraries/amr_imu/README.md), the MPU9250 driver, orientation filter, gyro calibration and IMU frames used by both the Blackpill and the Bluepill; [amr_lights](Libraries/amr_lights/README.md), the NeoPixel light bars (scenes, system bar, SPI + DMA output), which either board can drive. The MCP2515 driver stays in the Blackpill's `lib/` |

Bus protocol: [hoverboard_can.dbc](../Hoverboard_Firmware/docs/hoverboard_can.dbc). Wiring and pinout:
[wiring.md in Electrical_Development](https://github.com/Graduation-Project-2027/Electrical_Development/blob/main/docs/wiring.md). Bitrate
and the e-stop behaviour on the robot:
[RaspberryPi_ROS2/docs/hardware.md](../RaspberryPi_ROS2/docs/hardware.md#2-can-bus).

## Three builds of each board

The firmware exists in three versions. They do the same job, send the same CAN frames and have the
same console commands, so the Pi, the Blackpill Tool and the bench tests can't tell them apart. They
differ only in how the work is scheduled on the chip.

| | Plain Arduino | FreeRTOS | Zephyr |
|---|---|---|---|
| Body controller (Blackpill) | [Blackpill_Arduino](Blackpill_Arduino/README.md) | [Blackpill_CAN_Software](Blackpill_CAN_Software/README.md) | [Blackpill_Zephyr](Blackpill_Zephyr/README.md) |
| IMU node (Bluepill) | [Bluepill_Arduino](Bluepill_Arduino/README.md) | [Bluepill_IMU_Node](Bluepill_IMU_Node/README.md) | none (does not fit, see below) |
| How the work runs | one `loop()` that does every job in turn | tasks with priorities, queues between them | threads with priorities, message queues between them |
| Drivers | our own (MCP2515, bxCAN, Wire) | our own (MCP2515, bxCAN, Wire) | Zephyr's (CAN, I2C, USB, watchdog) |
| Pins set in | `include/config.h` | `include/config.h` | `zephyr/app.overlay` (devicetree) |
| Blackpill flash / RAM | 94.1 KB / 7.0 KB | 104.7 KB / 39.5 KB | 152.3 KB / 50.3 KB |
| Bluepill flash / RAM | 60.8 KB / 3.8 KB | 56.5 KB / 13.2 KB | |
| Tested on hardware | the Blackpill version was bench tested before the RTOS ports | not yet | not yet |

Use the FreeRTOS build on the robot. It is the one the RTOS guide explains and the one CI tests most.
The plain Arduino build is the simplest to read and the fallback if a task problem is suspected. The
Zephyr build is there for comparison, and for firmware updates over CAN later (MCUboot).

**One copy of the logic.** The e-stop logic (`safety.cpp`), the lift controller (`lift.cpp`), the
stack light (`indicator.cpp`), the protocol header, the MCP2515 driver, the IMU node logic
(`node_logic.cpp`) and the libraries in [Libraries](Libraries) live in the FreeRTOS folders and are
compiled into all three builds. Fix a bug there once and every build gets it; the host tests in CI
cover that shared code. Each build folder holds only its own `main.cpp`, console and hardware glue.

**The Bluepill stays on FreeRTOS and Arduino.** A bare Zephyr image with the drivers this node needs
(CAN, I2C, UART, watchdog, printf with floats) already takes 38 KB of the chip's 64 KB. The node's own
code adds about 18 KB plus the maths library, which leaves 2 to 4 KB free and about 3 KB of RAM. That
is too tight to maintain, so it was not ported. A Bluepill with a 128 KB chip, or a bigger board,
would change that.

Build any of them the same way: open the folder in VS Code with PlatformIO, or run `pio run` and
`pio run -t upload` in it. The first Zephyr build downloads about 200 MB of Zephyr plus its modules
and took 30 minutes here; later builds take under a minute.

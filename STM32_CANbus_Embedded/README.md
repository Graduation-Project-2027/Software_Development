# STM32 CAN bus embedded software

Firmware for the STM32 nodes on the LEVERAGE AMR's CAN bus, besides the hoverboard motor board
([../Hoverboard_Firmware](../Hoverboard_Firmware/README.md)).

| Folder | Contents |
|---|---|
| [Blackpill_CAN_Software](Blackpill_CAN_Software/README.md) | **BODY node**: WeAct Blackpill STM32F411CEU6 + MCP2515. E-stop authority (hoverboard power relay, e-stop button, Pi watchdog, `SAFETY_STATUS`), the lift, the stack light and the buzzer, plus the **Blackpill Tool** to build, upload over SWD or DFU and use the debug terminal |
| [Bluepill_IMU_Node](Bluepill_IMU_Node/README.md) | **IMU node**: Bluepill STM32F103C8 with its built-in CAN and a TJA1050, reading the MPU9250 and sending the IMU frames 0x2A0-0x2A3. Takes the IMU over from the Blackpill; console on USART1 |
| [Docs](Docs) | Board references ([Blackpill pinout](Docs/Blackpill_Pinout.jpg)) |
| [Libraries](Libraries) | Code shared between the boards: [amr_imu](Libraries/amr_imu/README.md), the MPU9250 driver, orientation filter, gyro calibration and IMU frames used by both the Blackpill and the Bluepill; [amr_lights](Libraries/amr_lights/README.md), the NeoPixel light bars (scenes, system bar, SPI + DMA output), which either board can drive. The MCP2515 driver stays in the Blackpill's `lib/` |

Bus protocol: [hoverboard_can.dbc](../Hoverboard_Firmware/docs/hoverboard_can.dbc). Wiring and pinout:
[wiring.md in Electrical_Development](https://github.com/Graduation-Project-2027/Electrical_Development/blob/main/docs/wiring.md). Bitrate
and the e-stop behaviour on the robot:
[RaspberryPi_ROS2/docs/hardware.md](../RaspberryPi_ROS2/docs/hardware.md#2-can-bus).
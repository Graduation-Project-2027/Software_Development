# amr_imu: the IMU code shared by the Blackpill and the Bluepill

One copy of the MPU9250 driver, the orientation filter, the gyro calibration and the CAN frames,
used by both boards that can read the IMU:

- [Blackpill_CAN_Software](../../Blackpill_CAN_Software/README.md), while the sensor is wired to it
- [Bluepill_IMU_Node](../../Bluepill_IMU_Node/README.md), once the IMU moves to its own node

A fix here reaches both boards, and the Pi sees identical frames whichever one sends them. Only one
of them may have `IMU_ENABLED 1` at a time.

## Files

| File | Contents |
|---|---|
| [`src/imu_math.{h,cpp}`](src/imu_math.h) | Mahony filter, gyro bias estimator, mounting rotation, magnetometer calibration, frame packing. No hardware calls |
| [`src/imu_hw.{h,cpp}`](src/imu_hw.h) | MPU9250 and AK8963 over I2C: bus recovery, sensor reset, sampling (INT pin or timer), bias tracking, frame queue, IMU_CMD |
| [`src/imu_console.{h,cpp}`](src/imu_console.h) | the `imu` console command (`imu`, `imu cal`, `imu magcal`) |
| [`src/imu_protocol.h`](src/imu_protocol.h) | frame IDs, status bits, IMU_CMD codes |
| [`test/imu_host_test.cpp`](test/imu_host_test.cpp) | host test of `imu_math` |

## Using it in a project

In `platformio.ini`:

```ini
build_flags =
    -I include                  ; the library reads the project's include/config.h
lib_extra_dirs = ../Libraries
```

The project's `include/config.h` sets the pins and the IMU settings. The list is at the top of
[`src/imu_hw.h`](src/imu_hw.h); copy the IMU block from either board's `config.h` to start.
`IMU_PIN_INT` is optional.

The firmware then does four things:

```cpp
imuHw::Log log;
log.event = console::event;          // one line, time-stamped by the console
log.print = console::printf;         // printf style, for the magcal result
imuHw::begin(log);                   // in setup()

imuHw::update(millis(), wheelsStill);          // every loop pass; wheelsStill: both wheels at 0 rpm

imuHw::Frame f;                                 // send what is queued when CAN has room
while (imuHw::peekFrame(f) && sendOnCan(f)) imuHw::popFrame();

imuHw::command(data, len, millis());           // when an IMU_CMD (0x2A8) frame arrives
```

## Frames

Little-endian, robot axes (x forward, y left, z up). Full definitions in
[hoverboard_can.dbc](../../../Hoverboard_Firmware/docs/hoverboard_can.dbc).

| ID | Content | Rate |
|---|---|---|
| 0x2A0 | orientation quaternion w, x, y, z (int16, value / 16384, w ≥ 0) | 100 Hz |
| 0x2A1 | angular rate x, y, z (int16, mrad/s), sample counter (uint16) | 100 Hz |
| 0x2A2 | acceleration x, y, z (int16, mm/s²), status, counter low byte | 100 Hz |
| 0x2A3 | magnetometer x, y, z (int16, 0.1 µT, calibrated), counter low byte | 20 Hz |
| 0x2A8 | Pi to IMU: command (1 gyro bias, 2 magnetometer calibration), argument (seconds) | on request |

Status bits in 0x2A2 byte 6: 0x01 sensor answering, 0x02 gyro bias measured, 0x04 magnetometer
answering, 0x08 magnetometer calibrated, 0x10 this sample corrected the tilt.

## How the gyro bias is handled

At start-up the driver averages the gyro in one-second blocks and accepts the first block whose
standard deviation is under 2 °/s and whose mean is under 5.7 °/s on every axis. Vibration from the
lidar motors passes; a robot being turned doesn't. Until then the status bit 0x02 is clear and the
Pi doesn't publish `/imu/data`.

A MEMS gyro's bias drifts as the chip warms up. On the bench, with the start-up bias only, the heading crept
0.08 °/s with the robot standing still. So while the board is told the wheels stand still, every quiet second's leftover rate
(under 1.1 °/s) is taken as bias, and 30 % of it goes into the stored bias. The robot can't turn
with both wheels stopped, so a real turn is never mistaken for bias. Pushing the robot by hand gives
more than 1.1 °/s and that second is ignored.

## Testing

From this folder:

```bash
g++ -std=c++17 -Isrc test/imu_host_test.cpp src/imu_math.cpp -o imu_test && ./imu_test
```

On Windows without a compiler: `pip install ziglang`, then `python -m ziglang c++` instead of `g++`.
The test checks that tilt converges to gravity, yaw follows the gyro, bumps don't move the tilt, the
bias estimator accepts vibration and refuses a slow turn, the mounting rotations, the magnetometer
calibration, and the frame encoding. CI runs it and builds both boards.

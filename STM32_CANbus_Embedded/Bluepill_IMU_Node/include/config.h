/*
 * IMU node configuration. Wiring: Electrical_Development docs/wiring.md, section 8 (IMU node).
 *
 *   PB8  CAN RX (remapped)  <- TJA1050 RXD (PB8 is 5 V tolerant)
 *   PB9  CAN TX (remapped)  -> TJA1050 TXD
 *   PB6  I2C1 SCL           -> MPU9250 SCL
 *   PB7  I2C1 SDA          <-> MPU9250 SDA
 *   PB0  data ready         <- MPU9250 INT
 *   PA9  USART1 TX          -> USB-serial adapter RX   (console, 115200)
 *   PA10 USART1 RX          <- USB-serial adapter TX
 *   PC13 on-board LED (lit when low)
 */
#pragma once

#define FW_NAME    "AMR IMU node"
#define FW_VERSION "1.0.0"

// ---------------------------------------------------------------- CAN (src/bxcan.h)
#ifndef CAN_BITRATE
#define CAN_BITRATE        1000000      // set in platformio.ini; all nodes on the bus must match
#endif
#define CAN_RETRY_MS       1000         // bxCAN did not start (RX held low, no transceiver power): try again
#define CAN_TX_STUCK_MS    20           // all three mailboxes full this long (nobody ACKs): drop them
#define HOVERBOARD_NODE_ID 1            // CAN_NODE_ID of the hoverboard board: its motion frame is 0x280 + id
#define MOTION_TIMEOUT_MS  200          // no motion frame for this long: wheels unknown, bias tracking pauses

// ---------------------------------------------------------------- board
#define PIN_LED            PC13
#define LED_ACTIVE_LOW     1
#define CONSOLE_BAUD       115200
#define IWDG_TIMEOUT_US    1000000      // MCU watchdog: a hung task resets the node after 1 s (src/tasks.cpp)

// ---------------------------------------------------------------- IMU (../Libraries/amr_imu/src/imu_hw.h)
// The same settings as the Blackpill's, so the two give the same results.
#define IMU_ENABLED          1
#define PIN_IMU_SCL          PB6          // I2C1 SCL
#define PIN_IMU_SDA          PB7          // I2C1 SDA
#define IMU_PIN_INT          PB0          // MPU9250 INT: one pulse per sample. Not wired? The driver falls back to a timer
#define IMU_BUS_NAME         "I2C1 (SCL PB6, SDA PB7)"   // for console messages
#define IMU_I2C_HZ           400000
#define IMU_I2C_ADDRESS      0x68         // AD0 low; 0x69 with AD0 high
#define IMU_RATE_HZ          200          // read and filter rate
#define IMU_SEND_DIVIDER     2            // orientation, gyro and accel frames every 2nd sample: 100 Hz
#define IMU_MAG_DIVIDER      10           // magnetometer frame every 10th sample: 20 Hz
#define IMU_FILTER_KP        1.0f         // how fast tilt follows gravity (Mahony proportional gain)
#define IMU_FILTER_KI        0.0f         // 0: the bias comes from the measurement below, not the filter
#define IMU_GYRO_CAL_SAMPLES 200          // ~1 s still after power-up (or "imu cal") to measure the gyro bias
#define IMU_GYRO_MAX_STD     0.035f       // [rad/s] (2 deg/s) gyro noise allowed while measuring it: vibration ok
#define IMU_GYRO_MAX_BIAS    0.1f         // [rad/s] (5.7 deg/s) larger mean = turning, not a bias
// Gyro bias drifts as the chip warms up. While the hoverboard reports both wheels at 0 rpm, every quiet
// second's leftover rate is bias: this share of it goes into the stored bias.
#define IMU_BIAS_TRACK_GAIN  0.3f
#define IMU_BIAS_TRACK_MAX   0.02f        // [rad/s] (1.1 deg/s) more than this with the wheels still = pushed by hand: ignored
// How the breakout is mounted. Robot axes: x forward, y left, z up.
#define IMU_MOUNT_YAW_DEG    0            // 0/90/180/270: board turned anticlockwise (seen from above); 90 = x arrow points left
#define IMU_MOUNT_UPSIDE_DOWN 0           // 1: chip facing the floor (accel z reads -9.8 when still)
#define IMU_RETRY_MS         2000         // look for a missing sensor this often
// Magnetometer calibration: run "imu magcal" with the robot fully built, paste the result here.
#define IMU_MAG_OFFSET_X     0.0f         // [uT]
#define IMU_MAG_OFFSET_Y     0.0f
#define IMU_MAG_OFFSET_Z     0.0f
#define IMU_MAG_SCALE_X      1.0f
#define IMU_MAG_SCALE_Y      1.0f
#define IMU_MAG_SCALE_Z      1.0f

// ---------------------------------------------------------------- NeoPixel lights (../Libraries/amr_lights)
// Four 8-pixel bars on the body and one system bar, chained on one data line. Only one node drives
// them (or each node its own strip). With nothing connected the output does no harm.
// Off by default: FreeRTOS and the lights together need more than the 64 KB a STM32F103C8 promises.
// The env bluepill_128k turns them on for chips that really have 128 KB (README, "Flash size").
// The Blackpill can drive the lights instead.
#ifndef LIGHTS_ENABLED
#define LIGHTS_ENABLED       0            // data on PA7 (SPI1 MOSI, DMA1 channel 3), through a 5 V level shifter
#endif
#define LIGHTS_PIXELS_PER_BAR 8
// Chain order from the MCU outwards, and which bars have their input at the outer end ("lights id").
#define LIGHTS_CHAIN         {lights::SYSTEM, lights::FRONT_LEFT, lights::FRONT_RIGHT, lights::REAR_RIGHT, lights::REAR_LEFT}
#define LIGHTS_OUTER_FIRST   ((1 << lights::FRONT_LEFT) | (1 << lights::REAR_RIGHT))
#define LIGHTS_COLOR_ORDER   lights::ORDER_GRB  // WS2812B
#define LIGHTS_BRIGHTNESS    160          // body bars, 0-255
#define LIGHTS_SYSTEM_BRIGHTNESS 60       // system bar (looked at from close by)
#define LIGHTS_MAX_MA        1500         // estimated strip current cap [mA]; size the 5 V supply for it

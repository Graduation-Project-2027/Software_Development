/*
 * IMU frames on the robot CAN bus (Hoverboard_Firmware/docs/hoverboard_can.dbc). Sent by whichever node
 * reads the MPU9250: the Blackpill (BODY) for now, the Bluepill IMU node later. The frames are the same
 * either way, so the Pi does not care which one sends them. Standard 11-bit IDs, little-endian payloads,
 * robot axes (x forward, y left, z up).
 */
#pragma once

#include <stdint.h>

namespace proto {

constexpr uint16_t ID_IMU_QUAT  = 0x2A0;  // i16 w, x, y, z  [1/16384]                                  100 Hz
constexpr uint16_t ID_IMU_GYRO  = 0x2A1;  // i16 x, y, z [mrad/s], u16 sample counter                     100 Hz
constexpr uint16_t ID_IMU_ACCEL = 0x2A2;  // i16 x, y, z [mm/s^2], u8 status (IMU_STATUS_*), u8 counter    100 Hz
constexpr uint16_t ID_IMU_MAG   = 0x2A3;  // i16 x, y, z [0.1 uT, calibrated], u8 counter low byte, u8 0    20 Hz
constexpr uint16_t ID_IMU_CMD   = 0x2A8;  // Pi -> IMU: u8 command (ImuCommand), u8 argument

// IMU_ACCEL byte 6.
constexpr uint8_t IMU_STATUS_OK        = 0x01;  // sensor answering
constexpr uint8_t IMU_STATUS_GYRO_CAL  = 0x02;  // gyro bias measured: orientation and rates are usable
constexpr uint8_t IMU_STATUS_MAG_OK    = 0x04;  // magnetometer answering
constexpr uint8_t IMU_STATUS_MAG_CAL   = 0x08;  // magnetometer offsets set in config.h
constexpr uint8_t IMU_STATUS_ACCEL_REF = 0x10;  // last sample was used to correct tilt (near 1 g)

// IMU_CMD byte 0.
enum ImuCommand : uint8_t {
    IMU_CMD_GYRO_CAL = 1,   // measure the gyro bias again (robot still for about a second; yaw restarts at 0)
    IMU_CMD_MAG_CAL  = 2,   // magnetometer calibration for byte 1 seconds (0 = 30 s); result on the console
};

}  // namespace proto

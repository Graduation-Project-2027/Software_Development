/*
 * MPU9250 (gyro, accelerometer, AK8963 magnetometer) on I2C3, read at IMU_RATE_HZ. Runs the orientation
 * filter and queues the IMU frames (proto::ID_IMU_*). The main loop sends one queued frame per pass, after
 * the safety frames, so the IMU never delays an e-stop.
 */
#pragma once

#include <stdint.h>

#include "MCP2515.h"
#include "imu_math.h"

namespace imuHw {

struct Info {
    bool present = false;       // WHO_AM_I answered and the sensor is configured
    uint8_t whoAmI = 0;         // 0x71 MPU9250, 0x73 MPU9255, 0x70 MPU6500 (no magnetometer)
    bool magPresent = false;
    bool sdaStuck = false, sclStuck = false;   // line still low after freeing the bus
    bool gyroCalibrated = false;
    bool magCalibrated = false; // offsets in config.h
    bool magCalRunning = false;
    uint32_t samples = 0, errors = 0, dropped = 0;
    uint32_t biasUpdates = 0;   // bias corrections made while the wheels stood still
    bool stationary = false;    // last update: both wheels at 0 rpm
    imu::Vec3 gyro, accel, mag, gyroBias;   // robot axes, bias-corrected gyro, calibrated mag
    imu::Quat q;
};

void begin();
void update(uint32_t nowMs, bool wheelsStill);   // wheelsStill: hoverboard reports 0 rpm on both wheels
bool peekFrame(CanFrame &f);
void popFrame();
const Info &info();
const imu::Vec3 &calibrationNoise();  // gyro standard deviation of the last bias block [rad/s]
const imu::Vec3 &calibrationMean();   // and its mean
void recalibrateGyro();               // keep the robot still for about a second
void startMagCalibration(uint32_t nowMs, uint32_t durationMs);

}  // namespace imuHw

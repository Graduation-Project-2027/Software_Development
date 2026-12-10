/*
 * MPU9250 (gyro, accelerometer, AK8963 magnetometer) on one I2C bus, read at IMU_RATE_HZ. Runs the
 * orientation filter and queues the IMU frames (proto::ID_IMU_*). The caller sends the queued frames
 * whenever its CAN controller has room: peekFrame(), send, popFrame() if it went out.
 *
 * Shared by the Blackpill (BODY) and the Bluepill IMU node. Each project's include/config.h sets:
 *   IMU_ENABLED, PIN_IMU_SDA, PIN_IMU_SCL, IMU_BUS_NAME ("I2C1 (SCL PB6, SDA PB7)", for messages),
 *   IMU_I2C_HZ, IMU_I2C_ADDRESS, IMU_RATE_HZ, IMU_SEND_DIVIDER, IMU_MAG_DIVIDER, IMU_FILTER_KP,
 *   IMU_FILTER_KI, IMU_GYRO_CAL_SAMPLES, IMU_GYRO_MAX_STD, IMU_GYRO_MAX_BIAS, IMU_BIAS_TRACK_GAIN,
 *   IMU_BIAS_TRACK_MAX, IMU_MOUNT_YAW_DEG, IMU_MOUNT_UPSIDE_DOWN, IMU_RETRY_MS,
 *   IMU_MAG_OFFSET_X/Y/Z, IMU_MAG_SCALE_X/Y/Z
 * and optionally IMU_PIN_INT: the sensor's INT pin. With it, each sample is read when the sensor says
 * it is ready, so none is read twice or skipped. If the pin stays silent the driver falls back to a timer.
 */
#pragma once

#include <stdint.h>

#include "imu_math.h"
#include "imu_protocol.h"

namespace imuHw {

struct Frame {
    uint16_t id = 0;
    uint8_t len = 0;
    uint8_t data[8] = {0};
};

// Where messages go. event: one line, the console adds the time stamp. print: printf style, as is.
struct Log {
    void (*event)(const char *msg) = nullptr;
    void (*print)(const char *fmt, ...) = nullptr;
};

struct Info {
    bool present = false;       // WHO_AM_I answered and the sensor is configured
    uint8_t whoAmI = 0;         // 0x71 MPU9250, 0x73 MPU9255, 0x70 MPU6500 (no magnetometer)
    bool magPresent = false;
    bool sdaStuck = false, sclStuck = false;   // line still low after freeing the bus
    bool dataReady = false;     // sampling on the INT pin (false: on a timer)
    bool gyroCalibrated = false;
    bool magCalibrated = false; // offsets in config.h
    bool magCalRunning = false;
    uint32_t samples = 0, errors = 0, dropped = 0;
    uint32_t biasUpdates = 0;   // bias corrections made while the wheels stood still
    bool stationary = false;    // last update: both wheels at 0 rpm
    imu::Vec3 gyro, accel, mag, gyroBias;   // robot axes, bias-corrected gyro, calibrated mag
    imu::Quat q;
};

void begin(const Log &log);
void update(uint32_t nowMs, bool wheelsStill);   // wheelsStill: hoverboard reports 0 rpm on both wheels
bool peekFrame(Frame &f);
void popFrame();
bool command(const uint8_t *data, uint8_t len, uint32_t nowMs);   // an IMU_CMD payload; false if unknown
const Info &info();
const imu::Vec3 &calibrationNoise();  // gyro standard deviation of the last bias block [rad/s]
const imu::Vec3 &calibrationMean();   // and its mean
void recalibrateGyro();               // keep the robot still for about a second
void startMagCalibration(uint32_t nowMs, uint32_t durationMs);

}  // namespace imuHw

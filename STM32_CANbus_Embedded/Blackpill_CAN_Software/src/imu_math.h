/*
 * IMU maths with no hardware calls, so the host tests can run it: the orientation filter, gyro bias
 * and magnetometer calibration, and the CAN payloads (proto::ID_IMU_*).
 *
 * Axes are the robot's: x forward, y left, z up. Units: rad/s, m/s^2, microtesla.
 */
#pragma once

#include <stdint.h>

namespace imu {

constexpr float GRAVITY = 9.80665f;

struct Vec3 {
    float x = 0, y = 0, z = 0;
};

struct Quat {
    float w = 1, x = 0, y = 0, z = 0;
};

// Mahony complementary filter on the gyro and the accelerometer (6 axes). Roll and pitch are held to
// gravity; yaw is integrated gyro and drifts slowly. The EKF on the Pi takes the yaw rate, not the yaw.
class Mahony {
public:
    Mahony(float kp, float ki) : kp_(kp), ki_(ki) {}
    void reset();
    void initFromAccel(const Vec3 &accel);                      // level to gravity, yaw 0
    void update(const Vec3 &gyro, const Vec3 &accel, float dt);
    const Quat &q() const { return q_; }
    bool accelUsed() const { return accelUsed_; }               // last update corrected with gravity

private:
    float kp_, ki_;
    Quat q_;
    Vec3 integral_;
    bool accelUsed_ = false;
};

void toEuler(const Quat &q, float &roll, float &pitch, float &yaw);   // radians, ZYX

// Averages the gyro while the robot stands still, in blocks of `samples`. A block is accepted when
// every axis has a standard deviation below maxStd (vibration from lidar motors or a running drive is
// fine, turning is not) and a mean below maxMean (a robot turning slowly at a steady rate has a small
// spread but a large mean). Otherwise the next block is tried.
class BiasEstimator {
public:
    BiasEstimator(uint16_t samples, float maxStd, float maxMean)
        : samples_(samples), maxStd_(maxStd), maxMean_(maxMean) {}
    void restart();
    bool add(const Vec3 &gyro);     // true once a bias has been accepted
    bool done() const { return done_; }
    const Vec3 &bias() const { return bias_; }
    const Vec3 &lastStd() const { return std_; }     // of the last complete block, for the console
    const Vec3 &lastMean() const { return mean_; }

private:
    uint16_t samples_, n_ = 0;
    float maxStd_, maxMean_;
    Vec3 sum_, sumSq_, bias_, std_, mean_;
    bool done_ = false;
};

// Sensor axes to robot axes (x forward, y left, z up). yawDeg: how far the board is turned about the
// vertical, 0/90/180/270 (anticlockwise seen from above; 90 = its x arrow points left). upsideDown:
// chip facing the floor, turned over about its own x axis.
Vec3 mountToRobot(const Vec3 &v, int yawDeg, bool upsideDown);

// Hard-iron offset and a per-axis scale (a simple soft-iron correction) from the extremes seen while
// the sensor is turned through every direction.
class MagCalibrator {
public:
    void restart();
    void add(const Vec3 &raw);
    bool usable() const;            // every axis has seen a large enough span
    Vec3 offset() const;
    Vec3 scale() const;

private:
    Vec3 min_, max_;
    uint32_t n_ = 0;
};

int16_t sat16(float v);

// "-12.345" style text with a fixed number of decimals. newlib-nano's printf has no %f.
void formatFixed(char *buf, unsigned n, float v, int decimals);

// Payloads, little-endian. Bytes not written here are set by the caller.
void packQuat(const Quat &q, uint8_t out[8]);                 // 0x2A0: w, x, y, z  x 16384
void packVec(const Vec3 &v, float scale, uint8_t out[8]);     // bytes 0-5: x, y, z  x scale

}  // namespace imu

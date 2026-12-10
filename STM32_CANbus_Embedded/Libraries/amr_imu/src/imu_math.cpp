#include "imu_math.h"

#include <math.h>
#include <stdio.h>

namespace imu {

void Mahony::reset() {
    q_ = Quat();
    integral_ = Vec3();
    accelUsed_ = false;
}

void Mahony::initFromAccel(const Vec3 &a) {
    const float roll = atan2f(a.y, a.z);
    const float pitch = atan2f(-a.x, sqrtf(a.y * a.y + a.z * a.z));
    const float cr = cosf(roll / 2), sr = sinf(roll / 2), cp = cosf(pitch / 2), sp = sinf(pitch / 2);
    q_ = {cr * cp, sr * cp, cr * sp, -sr * sp};
    integral_ = Vec3();
}

void Mahony::update(const Vec3 &gyro, const Vec3 &a, float dt) {
    float gx = gyro.x, gy = gyro.y, gz = gyro.z;
    float q0 = q_.w, q1 = q_.x, q2 = q_.y, q3 = q_.z;

    // Gravity only describes tilt while nothing else accelerates the sensor. Bumps, hard braking and
    // the lift starting all push the reading away from 1 g: skip the correction then.
    const float n = sqrtf(a.x * a.x + a.y * a.y + a.z * a.z);
    accelUsed_ = n > 0.85f * GRAVITY && n < 1.15f * GRAVITY;
    if (accelUsed_) {
        const float ax = a.x / n, ay = a.y / n, az = a.z / n;
        // "Up" in the sensor frame, as the current orientation predicts it.
        const float vx = 2 * (q1 * q3 - q0 * q2);
        const float vy = 2 * (q0 * q1 + q2 * q3);
        const float vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;
        const float ex = ay * vz - az * vy, ey = az * vx - ax * vz, ez = ax * vy - ay * vx;
        if (ki_ > 0) {
            integral_.x += ki_ * ex * dt;
            integral_.y += ki_ * ey * dt;
            integral_.z += ki_ * ez * dt;
        }
        gx += kp_ * ex + integral_.x;
        gy += kp_ * ey + integral_.y;
        gz += kp_ * ez + integral_.z;
    }

    const float h = 0.5f * dt;
    q_.w = q0 + h * (-q1 * gx - q2 * gy - q3 * gz);
    q_.x = q1 + h * (q0 * gx + q2 * gz - q3 * gy);
    q_.y = q2 + h * (q0 * gy - q1 * gz + q3 * gx);
    q_.z = q3 + h * (q0 * gz + q1 * gy - q2 * gx);
    const float norm = sqrtf(q_.w * q_.w + q_.x * q_.x + q_.y * q_.y + q_.z * q_.z);
    if (norm > 0) {
        q_.w /= norm;
        q_.x /= norm;
        q_.y /= norm;
        q_.z /= norm;
    } else {
        q_ = Quat();
    }
}

void toEuler(const Quat &q, float &roll, float &pitch, float &yaw) {
    roll = atan2f(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y));
    float s = 2 * (q.w * q.y - q.z * q.x);
    s = s > 1 ? 1 : (s < -1 ? -1 : s);
    pitch = asinf(s);
    yaw = atan2f(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
}

void BiasEstimator::restart() {
    n_ = 0;
    sum_ = sumSq_ = Vec3();
    done_ = false;
}

static float stddev(float sum, float sumSq, uint16_t n) {
    const float mean = sum / n;
    const float var = sumSq / n - mean * mean;
    return var > 0 ? sqrtf(var) : 0;
}

bool BiasEstimator::add(const Vec3 &g) {
    if (done_) return true;
    if (n_ == 0) sum_ = sumSq_ = Vec3();
    sum_.x += g.x;
    sum_.y += g.y;
    sum_.z += g.z;
    sumSq_.x += g.x * g.x;
    sumSq_.y += g.y * g.y;
    sumSq_.z += g.z * g.z;
    if (++n_ < samples_) return false;
    mean_ = {sum_.x / n_, sum_.y / n_, sum_.z / n_};
    std_ = {stddev(sum_.x, sumSq_.x, n_), stddev(sum_.y, sumSq_.y, n_), stddev(sum_.z, sumSq_.z, n_)};
    const bool quiet = std_.x < maxStd_ && std_.y < maxStd_ && std_.z < maxStd_;
    const bool small = fabsf(mean_.x) < maxMean_ && fabsf(mean_.y) < maxMean_ && fabsf(mean_.z) < maxMean_;
    if (quiet && small) {
        bias_ = mean_;
        done_ = true;
    }
    n_ = 0;   // moving: try the next block
    return done_;
}

Vec3 mountToRobot(const Vec3 &v, int yawDeg, bool upsideDown) {
    Vec3 s = v;
    if (upsideDown) {   // turned over about x: y and z flip
        s.y = -s.y;
        s.z = -s.z;
    }
    switch (((yawDeg % 360) + 360) % 360) {
        case 90:  return {-s.y, s.x, s.z};
        case 180: return {-s.x, -s.y, s.z};
        case 270: return {s.y, -s.x, s.z};
        default:  return s;
    }
}

void MagCalibrator::restart() {
    n_ = 0;
    min_ = max_ = Vec3();
}

void MagCalibrator::add(const Vec3 &m) {
    if (n_++ == 0) {
        min_ = max_ = m;
        return;
    }
    min_ = {fminf(min_.x, m.x), fminf(min_.y, m.y), fminf(min_.z, m.z)};
    max_ = {fmaxf(max_.x, m.x), fmaxf(max_.y, m.y), fmaxf(max_.z, m.z)};
}

bool MagCalibrator::usable() const {
    // The Earth's field is 25-65 uT. Turning through every direction swings each axis by about twice
    // that; less than 30 uT means that axis was never pointed along the field.
    return n_ > 50 && max_.x - min_.x > 30 && max_.y - min_.y > 30 && max_.z - min_.z > 30;
}

Vec3 MagCalibrator::offset() const {
    return {(max_.x + min_.x) / 2, (max_.y + min_.y) / 2, (max_.z + min_.z) / 2};
}

Vec3 MagCalibrator::scale() const {
    const float rx = (max_.x - min_.x) / 2, ry = (max_.y - min_.y) / 2, rz = (max_.z - min_.z) / 2;
    const float avg = (rx + ry + rz) / 3;
    return {rx > 0 ? avg / rx : 1, ry > 0 ? avg / ry : 1, rz > 0 ? avg / rz : 1};
}

int16_t sat16(float v) {
    if (!(v == v)) return 0;   // NaN
    if (v >= 32767.0f) return 32767;
    if (v <= -32768.0f) return -32768;
    return (int16_t)lroundf(v);
}

void formatFixed(char *buf, unsigned n, float v, int decimals) {
    long scale = 1;
    for (int i = 0; i < decimals; i++) scale *= 10;
    long x = lroundf(v * scale);
    const char *sign = x < 0 ? "-" : "";
    if (x < 0) x = -x;
    snprintf(buf, n, "%s%ld.%0*ld", sign, x / scale, decimals, x % scale);
}

static void put16(uint8_t *p, int16_t v) {
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((uint16_t)v >> 8);
}

void packQuat(const Quat &q, uint8_t out[8]) {
    // Keep w >= 0: q and -q are the same rotation, and one sign makes the frames easy to compare.
    const float s = q.w < 0 ? -16384.0f : 16384.0f;
    put16(out + 0, sat16(q.w * s));
    put16(out + 2, sat16(q.x * s));
    put16(out + 4, sat16(q.y * s));
    put16(out + 6, sat16(q.z * s));
}

void packVec(const Vec3 &v, float scale, uint8_t out[8]) {
    put16(out + 0, sat16(v.x * scale));
    put16(out + 2, sat16(v.y * scale));
    put16(out + 4, sat16(v.z * scale));
}

}  // namespace imu

// Host test of the IMU maths (src/imu_math.cpp): filter, calibration, CAN payloads. From the project folder:
//   g++ -std=c++17 -Iinclude -Isrc test_host/imu_host_test.cpp src/imu_math.cpp -o imu_test && ./imu_test
// (any host compiler: g++, clang++, or "python -m ziglang c++" after "pip install ziglang")
#include <cmath>
#include <cstdio>
#include <cstring>

#include "imu_math.h"

static int failures = 0;
#define CHECK(cond)                                                       \
    do {                                                                  \
        if (!(cond)) {                                                    \
            std::printf("  FAIL line %d: %s\n", __LINE__, #cond);         \
            failures++;                                                   \
        }                                                                 \
    } while (0)

static const float DEG = 3.14159265f / 180.0f;
static bool near(float a, float b, float tol) { return std::fabs(a - b) <= tol; }
static int16_t le16(const uint8_t *p) { return (int16_t)(p[0] | (p[1] << 8)); }

// What a still accelerometer reads at the given roll and pitch (specific force, "up" positive).
static imu::Vec3 gravityAt(float roll, float pitch) {
    imu::Vec3 a;
    a.x = -std::sin(pitch) * imu::GRAVITY;
    a.y = std::sin(roll) * std::cos(pitch) * imu::GRAVITY;
    a.z = std::cos(roll) * std::cos(pitch) * imu::GRAVITY;
    return a;
}

static void testFormatting() {
    char b[16];
    imu::formatFixed(b, sizeof b, -12.34f, 1);
    CHECK(!std::strcmp(b, "-12.3"));
    imu::formatFixed(b, sizeof b, 0.05f, 3);
    CHECK(!std::strcmp(b, "0.050"));
    imu::formatFixed(b, sizeof b, -0.04f, 1);
    CHECK(!std::strcmp(b, "0.0"));   // rounds to zero: no "-0.0"
    imu::formatFixed(b, sizeof b, 1.0f, 3);
    CHECK(!std::strcmp(b, "1.000"));
}

static void testPacking() {
    CHECK(imu::sat16(40000.0f) == 32767);
    CHECK(imu::sat16(-40000.0f) == -32768);
    CHECK(imu::sat16(NAN) == 0);
    CHECK(imu::sat16(12.6f) == 13);

    uint8_t d[8] = {0};
    imu::Quat q;
    q.w = -0.5f;
    q.x = 0.5f;
    q.y = -0.5f;
    q.z = 0.5f;
    imu::packQuat(q, d);   // same rotation, sign flipped so w >= 0
    CHECK(le16(d + 0) == 8192 && le16(d + 2) == -8192 && le16(d + 4) == 8192 && le16(d + 6) == -8192);

    imu::Vec3 v;
    v.x = 1.234f;
    v.y = -0.5f;
    v.z = 40.0f;   // accel above 32.767 m/s^2 saturates
    std::memset(d, 0xAA, sizeof d);
    imu::packVec(v, 1000.0f, d);
    CHECK(le16(d + 0) == 1234 && le16(d + 2) == -500 && le16(d + 4) == 32767);
    CHECK(d[6] == 0xAA && d[7] == 0xAA);   // bytes 6 and 7 belong to the caller
}

static void testLevelAndStill() {
    imu::Mahony f(1.0f, 0.0f);
    const imu::Vec3 zero, level = gravityAt(0, 0);
    for (int i = 0; i < 2000; i++) f.update(zero, level, 0.005f);
    float r, p, y;
    imu::toEuler(f.q(), r, p, y);
    CHECK(near(r, 0, 0.001f) && near(p, 0, 0.001f) && near(y, 0, 0.001f));
    CHECK(f.accelUsed());
}

static void testInitFromAccel() {
    imu::Mahony f(1.0f, 0.0f);
    f.initFromAccel(gravityAt(20 * DEG, -10 * DEG));
    float r, p, y;
    imu::toEuler(f.q(), r, p, y);
    CHECK(near(r, 20 * DEG, 0.2f * DEG) && near(p, -10 * DEG, 0.2f * DEG) && near(y, 0, 0.001f));
}

static void testTiltConverges() {
    // Starts level, the sensor is actually rolled 30 degrees: gravity pulls the estimate over.
    imu::Mahony f(1.0f, 0.0f);
    const imu::Vec3 zero, tilted = gravityAt(30 * DEG, 0);
    for (int i = 0; i < 200 * 10; i++) f.update(zero, tilted, 0.005f);   // 10 s
    float r, p, y;
    imu::toEuler(f.q(), r, p, y);
    CHECK(near(r, 30 * DEG, 0.5f * DEG));
    CHECK(near(p, 0, 0.5f * DEG));
}

static void testYawFollowsGyro() {
    // 0.5 rad/s about z for pi seconds is a quarter turn. Gravity cannot see yaw, so the filter must
    // integrate it without pulling it back.
    imu::Mahony f(1.0f, 0.0f);
    imu::Vec3 g;
    g.z = 0.5f;
    const imu::Vec3 level = gravityAt(0, 0);
    const int steps = (int)std::lround(3.14159265 / 0.005);
    for (int i = 0; i < steps; i++) f.update(g, level, 0.005f);
    float r, p, y;
    imu::toEuler(f.q(), r, p, y);
    CHECK(near(y, 90 * DEG, 0.5f * DEG));
    CHECK(near(r, 0, 0.1f * DEG) && near(p, 0, 0.1f * DEG));
}

static void testAccelGate() {
    // A 2 g bump says nothing about tilt: the filter must ignore it.
    imu::Mahony f(1.0f, 0.0f);
    imu::Vec3 bump = gravityAt(0, 0), zero;
    bump.x = 2 * imu::GRAVITY;
    for (int i = 0; i < 400; i++) f.update(zero, bump, 0.005f);
    CHECK(!f.accelUsed());
    float r, p, y;
    imu::toEuler(f.q(), r, p, y);
    CHECK(near(r, 0, 0.001f) && near(p, 0, 0.001f));
}

static void testBias() {
    imu::BiasEstimator b(200, 0.035f, 0.1f);
    imu::Vec3 g;
    bool done = false;
    // Moving for the first block: rejected.
    for (int i = 0; i < 200; i++) {
        g.x = (i % 2) ? 0.2f : -0.2f;
        done = b.add(g);
    }
    CHECK(!done && !b.done());
    // Still, with a small offset and a little noise: accepted.
    for (int i = 0; i < 200 && !done; i++) {
        g.x = 0.01f + ((i % 3) - 1) * 0.002f;
        g.y = -0.02f;
        g.z = 0.005f;
        done = b.add(g);
    }
    CHECK(done && b.done());
    CHECK(near(b.bias().x, 0.01f, 0.001f) && near(b.bias().y, -0.02f, 0.0001f) && near(b.bias().z, 0.005f, 0.0001f));
    b.restart();
    CHECK(!b.done());
}

static void testBiasWithVibrationAndSlowTurn() {
    // Vibration measured on the bench: about +-1.5 deg/s around a ~1 deg/s offset. Must be accepted.
    imu::BiasEstimator b(200, 0.035f, 0.1f);
    unsigned seed = 1;
    bool done = false;
    for (int i = 0; i < 200 && !done; i++) {
        seed = seed * 1103515245u + 12345u;
        const float n = (((seed >> 16) & 0x7FFF) / 32767.0f - 0.5f) * 3.0f * DEG;   // uniform +-1.5 deg/s
        imu::Vec3 g;
        g.x = -1.0f * DEG + n;
        g.y = 0.9f * DEG - n;
        g.z = 1.0f * DEG + 0.5f * n;
        done = b.add(g);
    }
    CHECK(done);
    CHECK(near(b.bias().x, -1.0f * DEG, 0.2f * DEG) && near(b.bias().z, 1.0f * DEG, 0.2f * DEG));
    CHECK(b.lastStd().x < 0.035f);

    // Turning slowly and steadily: tiny spread, but the mean is a rotation, not a bias.
    imu::BiasEstimator t(200, 0.035f, 0.1f);
    for (int i = 0; i < 1000; i++) {
        imu::Vec3 g;
        g.z = 0.3f;
        CHECK(!t.add(g));
    }
    CHECK(near(t.lastMean().z, 0.3f, 1e-4f));
}

static void testMounting() {
    imu::Vec3 up;
    up.z = -imu::GRAVITY;   // upside down and still: the chip's z points at the floor
    imu::Vec3 r = imu::mountToRobot(up, 0, true);
    CHECK(near(r.x, 0, 1e-6f) && near(r.y, 0, 1e-6f) && near(r.z, imu::GRAVITY, 1e-4f));

    imu::Vec3 fwd;
    fwd.x = 1.0f;   // along the board's x arrow
    r = imu::mountToRobot(fwd, 90, false);    // arrow points left: robot +y
    CHECK(near(r.x, 0, 1e-6f) && near(r.y, 1, 1e-6f));
    r = imu::mountToRobot(fwd, 180, false);   // arrow points backwards
    CHECK(near(r.x, -1, 1e-6f) && near(r.y, 0, 1e-6f));
    r = imu::mountToRobot(fwd, 270, false);   // arrow points right
    CHECK(near(r.x, 0, 1e-6f) && near(r.y, -1, 1e-6f));
    r = imu::mountToRobot(fwd, -90, false);   // same as 270
    CHECK(near(r.y, -1, 1e-6f));

    imu::Vec3 left;
    left.y = 1.0f;   // along the board's y arrow, board upside down: that is the robot's right
    r = imu::mountToRobot(left, 0, true);
    CHECK(near(r.y, -1, 1e-6f));
}

static void testMagCalibration() {
    imu::MagCalibrator m;
    const imu::Vec3 offset = {5.0f, -3.0f, 12.0f};
    const float field = 40.0f, stretchX = 1.2f;   // x reads 20 % high (soft iron)
    // Turned through every direction.
    for (int i = 0; i <= 36; i++) {
        for (int j = 0; j <= 18; j++) {
            const float az = i * 10 * DEG, el = (j * 10 - 90) * DEG;
            imu::Vec3 r;
            r.x = field * std::cos(el) * std::cos(az) * stretchX + offset.x;
            r.y = field * std::cos(el) * std::sin(az) + offset.y;
            r.z = field * std::sin(el) + offset.z;
            m.add(r);
        }
    }
    CHECK(m.usable());
    const imu::Vec3 o = m.offset(), s = m.scale();
    CHECK(near(o.x, 5.0f, 0.2f) && near(o.y, -3.0f, 0.2f) && near(o.z, 12.0f, 0.2f));
    // After correction every axis has the same radius.
    CHECK(near(48.0f * s.x, 40.0f * s.y, 0.5f) && near(40.0f * s.y, 40.0f * s.z, 0.5f));

    imu::MagCalibrator flat;   // only turned about z: z never sees the field
    for (int i = 0; i < 360; i += 5) {
        imu::Vec3 r;
        r.x = field * std::cos(i * DEG);
        r.y = field * std::sin(i * DEG);
        r.z = 20.0f;
        flat.add(r);
    }
    CHECK(!flat.usable());
}

int main() {
    testFormatting();
    testPacking();
    testLevelAndStill();
    testInitFromAccel();
    testTiltConverges();
    testYawFollowsGyro();
    testAccelGate();
    testBias();
    testBiasWithVibrationAndSlowTurn();
    testMounting();
    testMagCalibration();
    if (failures) {
        std::printf("imu: %d check(s) failed\n", failures);
        return 1;
    }
    std::printf("imu: all checks passed\n");
    return 0;
}

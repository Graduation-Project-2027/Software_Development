#include "imu_hw.h"

#include <math.h>
#include <stdio.h>

#ifdef __ZEPHYR__
// Zephyr build (Blackpill_Zephyr): the I2C controller comes from the devicetree alias "imu-i2c", its
// speed from that node's clock-frequency. Time helpers: zephyr_time.h (Libraries/amr_zephyr).
#include <zephyr/device.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/irq.h>

#include "zephyr_time.h"
#else
#include <Arduino.h>
#include <Wire.h>
#endif

#include "config.h"

#if defined(__ZEPHYR__) && defined(IMU_PIN_INT)
#error "IMU_PIN_INT is not supported in the Zephyr build yet: leave it undefined, the driver reads on a timer"
#endif

static_assert(1000 % IMU_RATE_HZ == 0 && IMU_RATE_HZ >= 50 && IMU_RATE_HZ <= 500,
              "IMU_RATE_HZ must divide the sensor's 1 kHz rate (50, 100, 125, 200, 250, 500)");
static_assert(IMU_SEND_DIVIDER >= 1 && IMU_MAG_DIVIDER % IMU_SEND_DIVIDER == 0,
              "IMU_MAG_DIVIDER must be a multiple of IMU_SEND_DIVIDER");

namespace {

// MPU9250 registers
constexpr uint8_t MPU_ADDR = IMU_I2C_ADDRESS;
constexpr uint8_t SMPLRT_DIV = 0x19, CONFIG = 0x1A, GYRO_CONFIG = 0x1B, ACCEL_CONFIG = 0x1C, ACCEL_CONFIG2 = 0x1D,
                  INT_PIN_CFG = 0x37, INT_ENABLE = 0x38, ACCEL_XOUT_H = 0x3B, USER_CTRL = 0x6A, PWR_MGMT_1 = 0x6B,
                  PWR_MGMT_2 = 0x6C, WHO_AM_I = 0x75;
// AK8963 magnetometer, reached through the MPU9250's I2C bypass
constexpr uint8_t AK_ADDR = 0x0C;
constexpr uint8_t AK_WIA = 0x00, AK_ST1 = 0x02, AK_CNTL1 = 0x0A, AK_ASAX = 0x10;

constexpr float ACCEL_SCALE = imu::GRAVITY / 8192.0f;          // +-4 g
constexpr float GYRO_SCALE = (3.14159265f / 180.0f) / 65.5f;  // +-500 deg/s
constexpr float MAG_SCALE = 0.15f;                             // uT per LSB, 16-bit output
constexpr uint32_t PERIOD_US = 1000000UL / IMU_RATE_HZ;
constexpr uint8_t RATE_DIVIDER = 1000 / IMU_RATE_HZ - 1;       // SMPLRT_DIV: 1 kHz / (1 + div)
constexpr uint8_t MAG_READ_DIVIDER = IMU_RATE_HZ / 50 > 0 ? IMU_RATE_HZ / 50 : 1;   // AK8963 at 100 Hz; read at 50 Hz
constexpr uint32_t INT_SILENT_US = 100000;                     // no data-ready pulse this long: use the timer
constexpr uint8_t FAILS_BEFORE_LOST = 5;
constexpr uint8_t QUEUE_LEN = 8;

#ifdef __ZEPHYR__
const struct device *const i2c_ = DEVICE_DT_GET(DT_ALIAS(imu_i2c));
#else
TwoWire bus(PIN_IMU_SDA, PIN_IMU_SCL);
#endif
imu::Mahony filter(IMU_FILTER_KP, IMU_FILTER_KI);
imu::BiasEstimator biasEstimator(IMU_GYRO_CAL_SAMPLES, IMU_GYRO_MAX_STD, IMU_GYRO_MAX_BIAS);
imu::BiasEstimator biasTracker(IMU_GYRO_CAL_SAMPLES, IMU_GYRO_MAX_STD, IMU_BIAS_TRACK_MAX);   // leftover, wheels still
imu::MagCalibrator magCalibrator;
imuHw::Info info_;
imuHw::Log log_;

const imu::Vec3 MAG_OFFSET = {IMU_MAG_OFFSET_X, IMU_MAG_OFFSET_Y, IMU_MAG_OFFSET_Z};
const imu::Vec3 MAG_SCALE_CAL = {IMU_MAG_SCALE_X, IMU_MAG_SCALE_Y, IMU_MAG_SCALE_Z};

float asa_[3] = {1, 1, 1};
bool started_ = false, useInt_ = false;
uint32_t lastUs_ = 0, dueUs_ = 0, lastRetry_ = 0, magCalEnd_ = 0;
uint16_t counter_ = 0;
uint8_t fails_ = 0, magTick_ = 0;

imuHw::Frame queue_[QUEUE_LEN];
uint8_t head_ = 0, count_ = 0;

#ifdef IMU_PIN_INT
volatile uint32_t drdyUs_ = 0;
volatile bool drdy_ = false;
void onDataReady() {
    drdyUs_ = micros();
    drdy_ = true;
}
#endif

void event(const char *msg) {
    if (log_.event) log_.event(msg);
}

int16_t be16(const uint8_t *p) { return (int16_t)((p[0] << 8) | p[1]); }
int16_t le16(const uint8_t *p) { return (int16_t)(p[0] | (p[1] << 8)); }

#ifdef __ZEPHYR__
bool writeReg(uint8_t addr, uint8_t reg, uint8_t value) { return i2c_reg_write_byte(i2c_, addr, reg, value) == 0; }

bool readRegs(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t n) { return i2c_burst_read(i2c_, addr, reg, buf, n) == 0; }

// The same recovery as the Arduino build below (clock pulses, then a STOP), done by the I2C driver:
// CONFIG_I2C_STM32_BUS_RECOVERY and the scl-gpios / sda-gpios of the I2C node. The driver does not
// report which line stayed low, so sdaStuck / sclStuck stay false.
void releaseBus(bool) {
    if (!device_is_ready(i2c_)) return;
    (void)i2c_recover_bus(i2c_);
}
#else
bool writeReg(uint8_t addr, uint8_t reg, uint8_t value) {
    bus.beginTransmission(addr);
    bus.write(reg);
    bus.write(value);
    return bus.endTransmission() == 0;
}

bool readRegs(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t n) {
    bus.beginTransmission(addr);
    bus.write(reg);
    if (bus.endTransmission(false) != 0) return false;
    if (bus.requestFrom(addr, n) != n) return false;
    for (uint8_t i = 0; i < n; i++) buf[i] = (uint8_t)bus.read();
    return true;
}


// The board can reset in the middle of a read (flashing, watchdog, the reset button) while the sensor
// keeps its power. The sensor is then still half way through a byte: it may hold SDA low, or answer
// every new request with garbage (WHO_AM_I 0xFF) until it is power-cycled. Clock pulses until it lets
// go of SDA, then a STOP, put its I2C logic back to idle without touching its power.
void releaseBus(bool started) {
    if (started) bus.end();
    const auto pause = [] { delayMicroseconds(5); };
    pinMode(PIN_IMU_SDA, INPUT_PULLUP);
    pinMode(PIN_IMU_SCL, OUTPUT_OPEN_DRAIN);
    digitalWrite(PIN_IMU_SCL, HIGH);
    pause();
    for (int i = 0; i < 9 && digitalRead(PIN_IMU_SDA) == LOW; i++) {
        digitalWrite(PIN_IMU_SCL, LOW);
        pause();
        digitalWrite(PIN_IMU_SCL, HIGH);
        pause();
    }
    // STOP: SDA rises while SCL is high.
    digitalWrite(PIN_IMU_SCL, LOW);
    pause();
    pinMode(PIN_IMU_SDA, OUTPUT_OPEN_DRAIN);
    digitalWrite(PIN_IMU_SDA, LOW);
    pause();
    digitalWrite(PIN_IMU_SCL, HIGH);
    pause();
    digitalWrite(PIN_IMU_SDA, HIGH);
    pause();
    pinMode(PIN_IMU_SDA, INPUT_PULLUP);
    pause();
    info_.sdaStuck = digitalRead(PIN_IMU_SDA) == LOW;
    info_.sclStuck = digitalRead(PIN_IMU_SCL) == LOW;
    bus.begin();
    bus.setClock(IMU_I2C_HZ);
}
#endif

void push(const imuHw::Frame &f) {
    if (count_ == QUEUE_LEN) {   // CAN busy for a while: drop the oldest frame
        head_ = (head_ + 1) % QUEUE_LEN;
        count_--;
        info_.dropped++;
    }
    queue_[(head_ + count_) % QUEUE_LEN] = f;
    count_++;
}

bool initMagnetometer() {
    uint8_t wia = 0, asa[3];
    if (!readRegs(AK_ADDR, AK_WIA, &wia, 1) || wia != 0x48) return false;
    // Sensitivity adjustment values are in fuse ROM: power down, open the ROM, read, power down.
    if (!writeReg(AK_ADDR, AK_CNTL1, 0x00)) return false;
    delay(1);
    if (!writeReg(AK_ADDR, AK_CNTL1, 0x0F)) return false;
    delay(1);
    if (!readRegs(AK_ADDR, AK_ASAX, asa, 3)) return false;
    for (int i = 0; i < 3; i++) asa_[i] = (asa[i] - 128) / 256.0f + 1.0f;
    if (!writeReg(AK_ADDR, AK_CNTL1, 0x00)) return false;
    delay(1);
    return writeReg(AK_ADDR, AK_CNTL1, 0x16);   // 16-bit output, continuous measurement at 100 Hz
}

bool tryInit() {
    uint8_t who = 0;
    if (!readRegs(MPU_ADDR, WHO_AM_I, &who, 1)) return false;
    info_.whoAmI = who;
    if (who != 0x71 && who != 0x73 && who != 0x70 && who != 0x74 && who != 0x75) return false;
    // Start from a known state: whatever an earlier firmware or a half-finished start left behind.
    if (!writeReg(MPU_ADDR, PWR_MGMT_1, 0x80)) return false;
    delay(100);   // the datasheet's reset time; once per start
    bool intEnabled = false;
#ifdef IMU_PIN_INT
    intEnabled = true;
#endif
    const bool ok = writeReg(MPU_ADDR, PWR_MGMT_1, 0x01) &&      // awake, gyro PLL clock
                    (delay(5), true) &&
                    writeReg(MPU_ADDR, PWR_MGMT_2, 0x00) &&      // all axes on
                    writeReg(MPU_ADDR, CONFIG, 0x04) &&          // gyro low-pass 20 Hz (vibration), 1 kHz internal
                    writeReg(MPU_ADDR, SMPLRT_DIV, RATE_DIVIDER) &&
                    writeReg(MPU_ADDR, GYRO_CONFIG, 0x08) &&     // +-500 deg/s
                    writeReg(MPU_ADDR, ACCEL_CONFIG, 0x08) &&    // +-4 g
                    writeReg(MPU_ADDR, ACCEL_CONFIG2, 0x04) &&   // accel low-pass 20 Hz
                    writeReg(MPU_ADDR, USER_CTRL, 0x00) &&       // internal I2C master off...
                    writeReg(MPU_ADDR, INT_PIN_CFG, 0x02) &&     // ...and bypass on, so the AK8963 is on our bus.
                                                                 // INT: active high, push-pull, 50 us pulse
                    writeReg(MPU_ADDR, INT_ENABLE, intEnabled ? 0x01 : 0x00);   // pulse when a sample is ready
    if (!ok) return false;
    info_.magPresent = initMagnetometer();
    return true;
}

void finishMagCalibration() {
    info_.magCalRunning = false;
    if (!magCalibrator.usable()) {
        event("IMU magcal: not enough rotation. Turn through every direction (roll it over too) and retry");
        return;
    }
    const imu::Vec3 o = magCalibrator.offset(), s = magCalibrator.scale();
    const float ov[3] = {o.x, o.y, o.z}, sv[3] = {s.x, s.y, s.z};
    const char axis[3] = {'X', 'Y', 'Z'};
    event("IMU magcal done. Paste into include/config.h and rebuild:");
    if (!log_.print) return;
    char a[16];
    for (int i = 0; i < 3; i++) {
        imu::formatFixed(a, sizeof a, ov[i], 1);
        log_.print("#define IMU_MAG_OFFSET_%c     %sf\r\n", axis[i], a);
    }
    for (int i = 0; i < 3; i++) {
        imu::formatFixed(a, sizeof a, sv[i], 3);
        log_.print("#define IMU_MAG_SCALE_%c      %sf\r\n", axis[i], a);
    }
}

void readMagnetometer(uint32_t nowMs) {
    uint8_t b[8];   // ST1, X, Y, Z (little-endian), ST2
    if (!readRegs(AK_ADDR, AK_ST1, b, 8)) return;
    if (!(b[0] & 0x01) || (b[7] & 0x08)) return;   // no new data, or magnetic overflow
    const float mx = le16(&b[1]) * asa_[0] * MAG_SCALE;
    const float my = le16(&b[3]) * asa_[1] * MAG_SCALE;
    const float mz = le16(&b[5]) * asa_[2] * MAG_SCALE;
    // The AK8963's axes are not the accelerometer's: its x is the chip's y, and its z points down.
    const imu::Vec3 raw = imu::mountToRobot({my, mx, -mz}, IMU_MOUNT_YAW_DEG, IMU_MOUNT_UPSIDE_DOWN != 0);
    if (info_.magCalRunning) {
        magCalibrator.add(raw);
        if ((int32_t)(nowMs - magCalEnd_) >= 0) finishMagCalibration();
    }
    info_.mag = {(raw.x - MAG_OFFSET.x) * MAG_SCALE_CAL.x, (raw.y - MAG_OFFSET.y) * MAG_SCALE_CAL.y,
                 (raw.z - MAG_OFFSET.z) * MAG_SCALE_CAL.z};
}

void queueFrames(bool mag) {
    const uint8_t status = proto::IMU_STATUS_OK | (info_.gyroCalibrated ? proto::IMU_STATUS_GYRO_CAL : 0) |
                           (info_.magPresent ? proto::IMU_STATUS_MAG_OK : 0) |
                           (info_.magCalibrated ? proto::IMU_STATUS_MAG_CAL : 0) |
                           (filter.accelUsed() ? proto::IMU_STATUS_ACCEL_REF : 0);
    imuHw::Frame f;
    f.len = 8;

    f.id = proto::ID_IMU_QUAT;
    imu::packQuat(info_.q, f.data);
    push(f);

    f.id = proto::ID_IMU_GYRO;
    imu::packVec(info_.gyro, 1000.0f, f.data);
    f.data[6] = (uint8_t)counter_;
    f.data[7] = (uint8_t)(counter_ >> 8);
    push(f);

    f.id = proto::ID_IMU_ACCEL;
    imu::packVec(info_.accel, 1000.0f, f.data);
    f.data[6] = status;
    f.data[7] = (uint8_t)counter_;
    push(f);

    if (mag) {
        f.id = proto::ID_IMU_MAG;
        imu::packVec(info_.mag, 10.0f, f.data);
        f.data[6] = (uint8_t)counter_;
        f.data[7] = 0;
        push(f);
    }
}

void lost(const char *why) {
    info_.present = false;
    info_.gyroCalibrated = false;
    count_ = 0;
    event(why);
    releaseBus(true);
}

}  // namespace

namespace imuHw {

void begin(const Log &log) {
    log_ = log;
    info_.magCalibrated = MAG_OFFSET.x != 0 || MAG_OFFSET.y != 0 || MAG_OFFSET.z != 0 || MAG_SCALE_CAL.x != 1 ||
                          MAG_SCALE_CAL.y != 1 || MAG_SCALE_CAL.z != 1;
#if IMU_ENABLED
#ifdef IMU_PIN_INT
    pinMode(IMU_PIN_INT, INPUT);
    attachInterrupt(digitalPinToInterrupt(IMU_PIN_INT), onDataReady, RISING);
#endif
    releaseBus(false);
    started_ = true;
    lastRetry_ = millis() - IMU_RETRY_MS;   // look for it on the first update
#endif
}

void update(uint32_t nowMs, bool wheelsStill) {
    info_.stationary = wheelsStill;
    if (!started_) return;
    if (!info_.present) {
        if (nowMs - lastRetry_ < IMU_RETRY_MS) return;
        lastRetry_ = nowMs;
        releaseBus(true);
        if (!tryInit()) return;
        info_.present = true;
        fails_ = 0;
        biasEstimator.restart();
        biasTracker.restart();
        info_.gyroCalibrated = false;
        filter.reset();
        lastUs_ = micros();
        dueUs_ = lastUs_ + PERIOD_US;
#ifdef IMU_PIN_INT
        useInt_ = true;
        drdy_ = false;
#endif
        info_.dataReady = useInt_;
        char msg[96];
        snprintf(msg, sizeof msg, "IMU found (WHO_AM_I 0x%02X), magnetometer %s. Keep still ~1 s for the gyro bias",
                 info_.whoAmI, info_.magPresent ? "found" : "not found");
        event(msg);
        return;
    }

    uint32_t us;
#ifdef IMU_PIN_INT
    if (useInt_) {
        if (!drdy_) {
            if (micros() - lastUs_ > INT_SILENT_US) {
                useInt_ = false;
                info_.dataReady = false;
                dueUs_ = micros();
                event("IMU: no pulses on the INT pin; reading on a timer instead (check the INT wire)");
            }
            return;
        }
        noInterrupts();
        us = drdyUs_;
        drdy_ = false;
        interrupts();
    } else
#endif
    {
        // Paced by a schedule, not by the last read: the caller polls every millisecond or so, and
        // restarting the period at each read would lose that slack every sample (rate below IMU_RATE_HZ).
        us = micros();
        if ((int32_t)(us - dueUs_) < 0) return;
        dueUs_ += PERIOD_US;
        if ((int32_t)(us - dueUs_) > (int32_t)(2 * PERIOD_US)) dueUs_ = us + PERIOD_US;   // stalled: start afresh
    }
    float dt = (us - lastUs_) * 1e-6f;
    if (dt > 0.05f || dt <= 0) dt = 1.0f / IMU_RATE_HZ;   // after a stall, do not integrate the gap
    lastUs_ = us;

    uint8_t b[14];   // accel x, y, z, temperature, gyro x, y, z (big-endian)
    if (!readRegs(MPU_ADDR, ACCEL_XOUT_H, b, sizeof b)) {
        info_.errors++;
        if (++fails_ >= FAILS_BEFORE_LOST) lost("IMU stopped answering on " IMU_BUS_NAME ". Looking for it again every 2 s");
        return;
    }
    fails_ = 0;
    info_.samples++;
    // A dip on the sensor's own supply resets it between two reads. It keeps answering, but with its
    // default ranges (+-250 deg/s, +-2 g), and every rate and acceleration would be twice the real one.
    if (info_.samples % IMU_RATE_HZ == 0) {
        uint8_t cfg[3];   // GYRO_CONFIG, ACCEL_CONFIG, ACCEL_CONFIG2; bits 3-4 are the range
        if (readRegs(MPU_ADDR, GYRO_CONFIG, cfg, sizeof cfg) && ((cfg[0] & 0x18) != 0x08 || (cfg[1] & 0x18) != 0x08)) {
            lost("IMU lost its settings (a dip on its 3.3 V supply?). Setting it up again");
            return;
        }
    }
    // Chip axes to robot axes, as mounted (IMU_MOUNT_* in config.h).
    const bool flip = IMU_MOUNT_UPSIDE_DOWN != 0;
    info_.accel = imu::mountToRobot({be16(&b[0]) * ACCEL_SCALE, be16(&b[2]) * ACCEL_SCALE, be16(&b[4]) * ACCEL_SCALE},
                                    IMU_MOUNT_YAW_DEG, flip);
    const imu::Vec3 gyroRaw = imu::mountToRobot(
        {be16(&b[8]) * GYRO_SCALE, be16(&b[10]) * GYRO_SCALE, be16(&b[12]) * GYRO_SCALE}, IMU_MOUNT_YAW_DEG, flip);

    if (!info_.gyroCalibrated && biasEstimator.add(gyroRaw)) {
        info_.gyroCalibrated = true;
        info_.gyroBias = biasEstimator.bias();
        filter.initFromAccel(info_.accel);
        biasTracker.restart();
        event("IMU gyro bias measured; orientation running");
    }
    const imu::Vec3 &bias = info_.gyroBias;
    info_.gyro = {gyroRaw.x - bias.x, gyroRaw.y - bias.y, gyroRaw.z - bias.z};
    if (info_.gyroCalibrated) {
        if (!wheelsStill) {
            biasTracker.restart();   // the robot may be turning: this second says nothing about the bias
        } else if (biasTracker.add(info_.gyro)) {
            // A quiet second with the wheels stopped: what the bias-corrected gyro still reads is bias.
            const imu::Vec3 &left = biasTracker.bias();
            info_.gyroBias.x += IMU_BIAS_TRACK_GAIN * left.x;
            info_.gyroBias.y += IMU_BIAS_TRACK_GAIN * left.y;
            info_.gyroBias.z += IMU_BIAS_TRACK_GAIN * left.z;
            info_.biasUpdates++;
            biasTracker.restart();
        }
        filter.update(info_.gyro, info_.accel, dt);
        info_.q = filter.q();
    }

    if (info_.magPresent && ++magTick_ >= MAG_READ_DIVIDER) {
        magTick_ = 0;
        readMagnetometer(nowMs);
    }

    counter_++;
    if (counter_ % IMU_SEND_DIVIDER == 0) queueFrames(info_.magPresent && counter_ % IMU_MAG_DIVIDER == 0);
}

bool peekFrame(Frame &f) {
    if (count_ == 0) return false;
    f = queue_[head_];
    return true;
}

void popFrame() {
    if (count_ == 0) return;
    head_ = (head_ + 1) % QUEUE_LEN;
    count_--;
}

bool command(const uint8_t *data, uint8_t len, uint32_t nowMs) {
    if (len < 1) return false;
    if (data[0] == proto::IMU_CMD_GYRO_CAL) {
        recalibrateGyro();
        event("IMU: gyro bias requested over CAN. Measuring; keep the robot still");
        return true;
    }
    if (data[0] == proto::IMU_CMD_MAG_CAL) {
        if (!info_.magPresent) {
            event("IMU: magnetometer calibration requested over CAN, but there is no magnetometer");
            return false;
        }
        const uint32_t sec = len > 1 && data[1] ? data[1] : 30;
        startMagCalibration(nowMs, sec * 1000);
        char msg[96];
        snprintf(msg, sizeof msg, "IMU: magnetometer calibration requested over CAN, %lu s. Turn it every way",
                 (unsigned long)sec);
        event(msg);
        return true;
    }
    return false;
}

const Info &info() { return info_; }

const imu::Vec3 &calibrationNoise() { return biasEstimator.lastStd(); }
const imu::Vec3 &calibrationMean() { return biasEstimator.lastMean(); }

void recalibrateGyro() {
    biasEstimator.restart();
    biasTracker.restart();
    info_.gyroCalibrated = false;
    info_.gyroBias = imu::Vec3();
}

void startMagCalibration(uint32_t nowMs, uint32_t durationMs) {
    magCalibrator.restart();
    magCalEnd_ = nowMs + durationMs;
    info_.magCalRunning = true;
}

}  // namespace imuHw

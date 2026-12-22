/*
 * AMR IMU node - Bluepill STM32F103C8 + TJA1050 + MPU9250.
 *
 * Reads the MPU9250 at 200 Hz, runs the orientation filter and sends the IMU frames 0x2A0-0x2A3 on the
 * robot's CAN bus (the same frames and code as the Blackpill, ../Libraries/amr_imu). Listens to the
 * hoverboard's motion frame to know when the wheels stand still (gyro bias tracking) and to IMU_CMD
 * (0x2A8) for calibration requests from the Pi. Nothing on this node is safety related: if it stops,
 * the Pi's EKF carries on with wheel odometry.
 *
 * It can also drive the robot's NeoPixel bars (LIGHTS_ENABLED, ../Libraries/amr_lights): it then also
 * listens to the e-stop, Pi, lift and hoverboard status frames. The lights only show the robot's state;
 * the e-stop works without them.
 *
 * Wiring: include/config.h and Electrical_Development docs/wiring.md, section 8.
 */
#include <Arduino.h>
#include <IWatchdog.h>

#include "app.h"
#include "bxcan.h"
#include "config.h"
#include "console.h"
#include "imu_hw.h"
#include "imu_protocol.h"
#include "lights.h"

namespace app {
node::WheelGate wheels(MOTION_TIMEOUT_MS);
bxcan::Result canResult = bxcan::Result::OK;
const char *resetCause = "?";
}  // namespace app

namespace {

constexpr uint16_t ID_HB_MOTION = 0x280 + HOVERBOARD_NODE_ID;
const uint16_t ACCEPT_IDS[] = {
    ID_HB_MOTION, proto::ID_IMU_CMD,
#if LIGHTS_ENABLED
    // what the lights show (at most 8 IDs in the hardware filter)
    lights::bus::ID_SAFETY_STATUS, lights::bus::ID_BODY_CMD, lights::bus::ID_LIFT_STATUS,
    (uint16_t)(lights::bus::ID_HB_STATUS_BASE + HOVERBOARD_NODE_ID),
#endif
};
static_assert(sizeof ACCEPT_IDS / sizeof ACCEPT_IDS[0] <= 8, "the bxCAN filter takes up to 8 IDs");

uint32_t lastCanTry_ = 0, lastHealth_ = 0;
bxcan::Status lastStatus_;

void writeLed(bool on) { digitalWrite(PIN_LED, on != (LED_ACTIVE_LOW != 0) ? HIGH : LOW); }

const char *readResetCause() {
    const uint32_t csr = RCC->CSR;
    RCC->CSR |= RCC_CSR_RMVF;   // clear the flags for next time
    if (csr & RCC_CSR_IWDGRSTF) return "MCU watchdog (the loop hung)";
    if (csr & RCC_CSR_SFTRSTF) return "software (reboot command)";
    if (csr & RCC_CSR_PORRSTF) return "power-on";
    if (csr & RCC_CSR_PINRSTF) return "reset pin (button or ST-Link)";
    if (csr & RCC_CSR_LPWRRSTF) return "low power";
    return "unknown";
}

void startCan() {
    lastCanTry_ = millis();
    const bxcan::Result r = bxcan::begin(CAN_BITRATE, ACCEPT_IDS, sizeof ACCEPT_IDS / sizeof ACCEPT_IDS[0]);
    const bool changed = r != app::canResult || r == bxcan::Result::OK;
    app::canResult = r;
    if (!changed) return;   // the same failure as last time: say it once
    if (r == bxcan::Result::OK) {
        const node::BitTiming &t = bxcan::timing();
        console::printf("[%6lu.%03lu] CAN ready: %lu kbit/s, %u TQ, sample point %u.%u %%\r\n",
                        (unsigned long)(lastCanTry_ / 1000), (unsigned long)(lastCanTry_ % 1000),
                        (unsigned long)(CAN_BITRATE / 1000), t.tq, t.samplePermille / 10, t.samplePermille % 10);
    } else {
        char msg[120];
        snprintf(msg, sizeof msg, "CAN start failed: %s. Retrying every %u ms", bxcan::resultText(r), CAN_RETRY_MS);
        console::event(msg);
    }
}

void pollCan(uint32_t now) {
    bxcan::Frame f;
    for (int i = 0; i < 3 && bxcan::receive(f); i++) {
        console::onFrame(f, false);
        lights::onFrame(f.id, f.data, f.len, now, true);
        if (f.id == ID_HB_MOTION) app::wheels.onMotion(f.data, f.len, now);
        else if (f.id == proto::ID_IMU_CMD) imuHw::command(f.data, f.len, now);
    }
}

// Report changes of the bus state once, not continuously.
void checkCanHealth(uint32_t now) {
    if (now - lastHealth_ < 100) return;
    lastHealth_ = now;
    const bxcan::Status s = bxcan::status();
    if (s.busOff != lastStatus_.busOff || s.passive != lastStatus_.passive) {
        char msg[200];
        if (s.busOff) snprintf(msg, sizeof msg, "CAN bus off (TEC %u). Recovers by itself once the bus is quiet", s.tec);
        else if (s.passive)
            snprintf(msg, sizeof msg,
                     "CAN error passive (TEC %u, REC %u, last error: %s): nobody acknowledges our frames. "
                     "Check CAN_H/CAN_L, the bitrate and that another node is on",
                     s.tec, s.rec, bxcan::errorName(s.lastError));
        else snprintf(msg, sizeof msg, "CAN back to normal (TEC %u, REC %u)", s.tec, s.rec);
        console::event(msg);
    }
    lastStatus_ = s;
}

// Up to three IMU frames per pass: one per transmit mailbox.
void sendImu(uint32_t now) {
    imuHw::Frame imu;
    for (int i = 0; i < 3 && imuHw::peekFrame(imu); i++) {
        bxcan::Frame f;
        f.id = imu.id;
        f.len = imu.len;
        memcpy(f.data, imu.data, sizeof f.data);
        if (!bxcan::send(f, now)) break;
        console::onFrame(f, true);
        lights::onFrame(f.id, f.data, f.len, now, false);   // our own IMU status, for the system bar
        imuHw::popFrame();
    }
}

void updateLed(uint32_t now) {
    const bxcan::Status s = bxcan::status();
    const bool canHealthy = bxcan::started() && !s.busOff && !s.passive;
    const imuHw::Info &i = imuHw::info();
    writeLed(node::ledOn(node::ledPattern(i.present, canHealthy, i.gyroCalibrated), now));
}

void updateLights(uint32_t now) {
    const bxcan::Status s = bxcan::status();
    lights::CanHealth h;
    h.ready = bxcan::started();
    h.passive = s.passive || s.warning;
    h.busOff = s.busOff;
    lights::setCan(h);
    lights::update(now);
}

}  // namespace

void setup() {
    app::resetCause = readResetCause();
    pinMode(PIN_LED, OUTPUT);
    writeLed(true);
    console::begin();
    console::printf("\r\n%s %s. Last reset: %s. Type help\r\n", FW_NAME, FW_VERSION, app::resetCause);

    imuHw::Log log;
    log.event = console::event;
    log.print = console::printf;
    imuHw::begin(log);
    lights::begin(millis());
    startCan();

    IWatchdog.begin(IWDG_TIMEOUT_US);
}

void loop() {
    const uint32_t now = millis();
    IWatchdog.reload();

    if (bxcan::started()) {
        pollCan(now);
        checkCanHealth(now);
    } else if (now - lastCanTry_ >= CAN_RETRY_MS) {
        startCan();
    }

    imuHw::update(now, app::wheels.still(now));
    sendImu(now);
    updateLights(now);
    updateLed(now);
    console::poll(now);
}

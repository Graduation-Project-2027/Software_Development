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
 * Runs on FreeRTOS: one task per job, see src/tasks.h. This file has the can, imu and indicate tasks.
 *
 * Wiring: include/config.h and Electrical_Development docs/wiring.md, section 8.
 */
#include <Arduino.h>
#include <STM32FreeRTOS.h>

#include "app.h"
#include "bxcan.h"
#include "config.h"
#include "console.h"
#include "imu_hw.h"
#include "imu_protocol.h"
#include "tasks.h"
#if LIGHTS_ENABLED
#include "lights.h"   // ../Libraries/amr_lights, left out of the build when the lights are off
#endif

namespace app {
volatile bxcan::Result canResult = bxcan::Result::OK;
const char *resetCause = "?";
volatile uint32_t lightsQueueDrops = 0;
volatile uint32_t imuCmdDrops = 0;

namespace {
node::WheelGate wheels_(MOTION_TIMEOUT_MS);
}

void wheelsOnMotion(const uint8_t *data, uint8_t len, uint32_t nowMs) {
    taskENTER_CRITICAL();
    wheels_.onMotion(data, len, nowMs);
    taskEXIT_CRITICAL();
}

node::WheelGate wheels() {
    taskENTER_CRITICAL();
    const node::WheelGate copy = wheels_;
    taskEXIT_CRITICAL();
    return copy;
}
}  // namespace app

// The Arduino core's delay() spins on yield(). Once the scheduler runs, sleep for a tick instead, so
// the IMU library's waits (sensor reset, magnetometer start) let lower-priority tasks run.
extern "C" void yield(void) {
    // Sleep only from a task with interrupts enabled (not an ISR, critical section or masked code).
    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING && __get_IPSR() == 0 && __get_BASEPRI() == 0 &&
        __get_PRIMASK() == 0)
        vTaskDelay(1);
}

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

// ---------------------------------------------------------------- queues between the tasks
// imu -> can: IMU frames to send. The library keeps its own queue behind this one and counts what
// it has to drop, so this only needs to cover one burst (orientation, gyro, accel, mag).
constexpr UBaseType_t IMU_TX_DEPTH = 8;
// can -> imu: IMU_CMD frames from the Pi (calibration requests, a few per session).
constexpr UBaseType_t IMU_CMD_DEPTH = 2;
StaticQueue_t imuTxQueue_, imuCmdQueue_;
uint8_t imuTxStorage_[IMU_TX_DEPTH * sizeof(imuHw::Frame)];
uint8_t imuCmdStorage_[IMU_CMD_DEPTH * sizeof(bxcan::Frame)];
QueueHandle_t imuTx_ = nullptr, imuCmd_ = nullptr;

#if LIGHTS_ENABLED
// can -> indicate: every frame received and sent, for the lights. In 20 ms the node sends about 7
// IMU frames and receives a few status frames.
struct LightsFrame {
    bxcan::Frame f;
    uint32_t at;
    bool received;
};
constexpr UBaseType_t LIGHTS_DEPTH = 16;
StaticQueue_t lightsQueue_;
uint8_t lightsStorage_[LIGHTS_DEPTH * sizeof(LightsFrame)];
QueueHandle_t lights_ = nullptr;

void toLights(const bxcan::Frame &f, uint32_t now, bool received) {
    const LightsFrame lf = {f, now, received};
    if (xQueueSend(lights_, &lf, 0) != pdPASS) app::lightsQueueDrops++;
}
#endif

// ---------------------------------------------------------------- can task
uint32_t lastCanTry_ = 0, lastHealth_ = 0;
bxcan::Status lastStatus_;

void writeLed(bool on) { digitalWrite(PIN_LED, on != (LED_ACTIVE_LOW != 0) ? HIGH : LOW); }

const char *readResetCause() {
    const uint32_t csr = RCC->CSR;
    RCC->CSR |= RCC_CSR_RMVF;   // clear the flags for next time
    const char *note = tasks::resetNote();
    static char text[96];
    if (csr & RCC_CSR_IWDGRSTF) {
        if (!*note) return "MCU watchdog (a task hung)";
        snprintf(text, sizeof text, "MCU watchdog: %s", note);
        return text;
    }
    if (csr & RCC_CSR_SFTRSTF) {
        if (!*note) return "software (reboot command)";
        snprintf(text, sizeof text, "software: %s", note);
        return text;
    }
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
        console::eventf("CAN start failed: %s. Retrying every %u ms", bxcan::resultText(r), CAN_RETRY_MS);
    }
}

void pollCan(uint32_t now) {
    bxcan::Frame f;
    for (int i = 0; i < 3 && bxcan::receive(f); i++) {
        console::onFrame(f, false);
#if LIGHTS_ENABLED
        toLights(f, now, true);
#endif
        if (f.id == ID_HB_MOTION) app::wheelsOnMotion(f.data, f.len, now);
        else if (f.id == proto::ID_IMU_CMD && xQueueSend(imuCmd_, &f, 0) != pdPASS) app::imuCmdDrops++;
    }
}

// Report changes of the bus state once, not continuously.
void checkCanHealth(uint32_t now) {
    if (now - lastHealth_ < 100) return;
    lastHealth_ = now;
    const bxcan::Status s = bxcan::status();
    if (s.busOff != lastStatus_.busOff || s.passive != lastStatus_.passive) {
        if (s.busOff) console::eventf("CAN bus off (TEC %u). Recovers by itself once the bus is quiet", s.tec);
        else if (s.passive)
            console::eventf("CAN error passive (TEC %u, REC %u, last error: %s): nobody acknowledges our frames. "
                            "Check CAN_H/CAN_L, the bitrate and that another node is on",
                            s.tec, s.rec, bxcan::errorName(s.lastError));
        else console::eventf("CAN back to normal (TEC %u, REC %u)", s.tec, s.rec);
    }
    lastStatus_ = s;
}

// Up to three IMU frames per pass: one per transmit mailbox. A frame leaves the queue only once a
// mailbox took it.
void sendImu(uint32_t now) {
    imuHw::Frame imu;
    for (int i = 0; i < 3 && xQueuePeek(imuTx_, &imu, 0) == pdPASS; i++) {
        bxcan::Frame f;
        f.id = imu.id;
        f.len = imu.len;
        memcpy(f.data, imu.data, sizeof f.data);
        if (!bxcan::send(f, now)) break;
        xQueueReceive(imuTx_, &imu, 0);
        console::onFrame(f, true);
#if LIGHTS_ENABLED
        toLights(f, now, false);   // our own IMU status, for the system bar
#endif
    }
}

// ---------------------------------------------------------------- indicate task
void updateLed(uint32_t now) {
    const bxcan::Status s = bxcan::status();
    const bool canHealthy = bxcan::started() && !s.busOff && !s.passive;
    const imuHw::Info &i = imuHw::info();   // two flags, each one byte: read without a lock
    writeLed(node::ledOn(node::ledPattern(i.present, canHealthy, i.gyroCalibrated), now));
}

#if LIGHTS_ENABLED
void updateLights(uint32_t now) {
    LightsFrame lf;
    while (xQueueReceive(lights_, &lf, 0) == pdPASS) lights::onFrame(lf.f.id, lf.f.data, lf.f.len, lf.at, lf.received);
    const bxcan::Status s = bxcan::status();
    lights::CanHealth h;
    h.ready = bxcan::started();
    h.passive = s.passive || s.warning;
    h.busOff = s.busOff;
    lights::setCan(h);
    lights::update(now);
}
#endif

}  // namespace

// Sole owner of bxCAN.
void canTask(void *) {
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        tasks::waitNext(wake, 1);
        tasks::checkIn(tasks::CAN);
        const uint32_t now = millis();
        if (bxcan::started()) {
            pollCan(now);
            checkCanHealth(now);
        } else if (now - lastCanTry_ >= CAN_RETRY_MS) {
            startCan();
        }
        sendImu(now);
    }
}

// Sole owner of imuHw. Polled every millisecond: with the INT wire the library takes each sample
// from the pin's interrupt time stamp, so the poll adds at most 1 ms of delay but no timing error.
void imuTask(void *) {
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        tasks::waitNext(wake, 1);
        tasks::checkIn(tasks::IMU);
        const uint32_t now = millis();
        bxcan::Frame cmd;
        while (xQueueReceive(imuCmd_, &cmd, 0) == pdPASS) imuHw::command(cmd.data, cmd.len, now);
        imuHw::update(now, app::wheels().still(now));
        imuHw::Frame f;
        while (imuHw::peekFrame(f) && xQueueSend(imuTx_, &f, 0) == pdPASS) imuHw::popFrame();
        console::serve(console::Owner::IMU);
    }
}

// The LED and the lights. The lights library is not thread-safe: every lights:: call is made here.
void indicateTask(void *) {
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        tasks::waitNext(wake, 20);
        tasks::checkIn(tasks::INDICATE);
        const uint32_t now = millis();
#if LIGHTS_ENABLED
        updateLights(now);
#endif
        updateLed(now);
        console::serve(console::Owner::INDICATE);
    }
}

void setup() {
    app::resetCause = readResetCause();
    pinMode(PIN_LED, OUTPUT);
    writeLed(true);
    console::begin();
    console::printf("\r\n%s %s. Last reset: %s. Type help\r\n", FW_NAME, FW_VERSION, app::resetCause);

    imuTx_ = xQueueCreateStatic(IMU_TX_DEPTH, sizeof(imuHw::Frame), imuTxStorage_, &imuTxQueue_);
    imuCmd_ = xQueueCreateStatic(IMU_CMD_DEPTH, sizeof(bxcan::Frame), imuCmdStorage_, &imuCmdQueue_);
#if LIGHTS_ENABLED
    lights_ = xQueueCreateStatic(LIGHTS_DEPTH, sizeof(LightsFrame), lightsStorage_, &lightsQueue_);
#endif

    imuHw::Log log;
    log.event = console::event;
    log.print = console::printf;
    imuHw::begin(log);
#if LIGHTS_ENABLED
    lights::begin(millis());
#endif
    startCan();

    tasks::start();   // starts the watchdog and the scheduler; does not return
}

void loop() {}   // not reached: the tasks do the work

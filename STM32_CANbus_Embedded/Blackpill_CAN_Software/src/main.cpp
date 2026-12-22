/*
 * AMR body controller (BODY node) - STM32F411CEU6 Blackpill + MCP2515.
 *
 * E-stop authority on the robot CAN bus: switches the relay that powers the hoverboard board, reads
 * the e-stop button, watches the Pi (HB_CMD) and reports SAFETY_STATUS (0x011). It also drives the
 * stack light and the buzzer (BODY_CMD 0x020), and for now reads the IMU (frames 0x2A0-0x2A3). It can
 * drive the NeoPixel bars too (LIGHTS_ENABLED, ../Libraries/amr_lights). Behaviour and protocol:
 * RaspberryPi_ROS2/docs/hardware.md and Hoverboard_Firmware/docs/hoverboard_can.dbc. Wiring: docs/wiring.md
 * in Electrical_Development.
 *
 * Runs on FreeRTOS: setup() brings up the hardware in the same order as before, then starts the tasks
 * described in rtos.h. Each piece of hardware belongs to one task; app.h lists the paths between them.
 */
#include <Arduino.h>
#include <IWatchdog.h>
#include <SPI.h>

#include "app.h"
#include "config.h"
#include "console.h"
#include "imu_hw.h"
#include "irq_lock.h"
#include "lift_hw.h"
#include "lights.h"
#include "protocol.h"
#include "rtos.h"

static_assert(MCP2515_CRYSTAL_HZ / (2 * CAN_BITRATE) >= 8,
              "MCP2515 crystal too slow for CAN_BITRATE (an 8 MHz crystal reaches at most 500 kbit/s)");

namespace app {
MCP2515 can(SPI, PIN_MCP_CS, MCP_SPI_HZ);
Indicator indicator({INDICATOR_TIMEOUT_MS, ESTOP_BEEPS, ESTOP_BEEP_MS});
Stats stats;
}  // namespace app

namespace {

constexpr uint32_t SAFETY_PERIOD_MS = 2, CAN_PERIOD_MS = 1, LIFT_PERIOD_MS = 1, IMU_PERIOD_MS = 1,
                   INDICATE_PERIOD_MS = 20;

// safety task only
Safety safety({
    HOST_TIMEOUT_MS, BUTTON_DEBOUNCE_MS, BRAKE_STOP_RPM, BRAKE_STOP_HOLD_MS, BRAKE_TIMEOUT_MS, MOTION_TIMEOUT_MS,
    HB_STATUS_TIMEOUT_MS, ESTOP_RESEND_MS, WATCHDOG_ARM_ON_BOOT != 0, BOOT_LATCHED != 0,
});

// ---------------------------------------------------------------- queues (static)
template <typename T, UBaseType_t N>
struct Queue {
    StaticQueue_t control;
    uint8_t storage[N * sizeof(T)];
    QueueHandle_t h = nullptr;
    void create() { h = xQueueCreateStatic(N, sizeof(T), storage, &control); }
    bool send(const T &v, TickType_t wait = 0) { return h && xQueueSend(h, &v, wait) == pdTRUE; }
    bool receive(T &v) { return h && xQueueReceive(h, &v, 0) == pdTRUE; }
    bool peek(T &v) { return h && xQueuePeek(h, &v, 0) == pdTRUE; }
};

struct CmdMsg {             // LIFT_CMD / IMU_CMD payload
    uint8_t len;
    uint8_t data[8];
};
struct LightsMsg {          // every standard frame received or sent, for the lights and BODY_CMD
    uint32_t t;
    uint16_t id;
    uint8_t len;
    bool received;
    uint8_t data[8];
};

Queue<app::SafetyMsg, 16> safetyQ_;   // can, console -> safety
Queue<uint8_t, 4> estopQ_;            // safety -> can: ESTOP broadcasts, sent first
Queue<CanFrame, 16> txQ_;             // any task -> can: everything else (LIFT_STATUS, IMU, console tests)
Queue<CmdMsg, 4> liftQ_;              // can -> lift
Queue<CmdMsg, 4> imuQ_;               // can -> imu
Queue<LightsMsg, 32> lightsQ_;        // can -> indicate

// ---------------------------------------------------------------- published views
app::SafetyView safetyView_ = {};
app::CanView canView_ = {};
app::IndicatorView indicatorView_ = {};
uint32_t safetyChanges_ = 0;

// ---------------------------------------------------------------- I/O
bool readButton() { return digitalRead(PIN_ESTOP_BUTTON) == BUTTON_PRESSED_LEVEL; }

void writeRelay(bool closed) { digitalWrite(PIN_RELAY, closed == (RELAY_ACTIVE_HIGH != 0) ? HIGH : LOW); }

void writeLed(bool on) { digitalWrite(PIN_LED, on != (LED_ACTIVE_LOW != 0) ? HIGH : LOW); }

void writeOutput(uint32_t pin, bool on) { digitalWrite(pin, on == (OUTPUT_ACTIVE_HIGH != 0) ? HIGH : LOW); }

const uint32_t OUTPUT_PINS[] = {PIN_LIGHT_RED, PIN_LIGHT_AMBER, PIN_LIGHT_GREEN, PIN_BUZZER};

void countQueueDrop() {
    IrqLock lock;
    app::stats.queueDrops++;
}

// ================================================================ safety task
void publishSafety(uint32_t now) {
    app::SafetyView v;
    v.active = safety.active();
    v.relayClosed = safety.relayClosed();
    v.buttonPressed = safety.buttonPressed();
    v.hostArmed = safety.hostArmed();
    v.motionFresh = safety.motionFresh(now);
    v.hbStatusFresh = safety.hbStatusFresh(now);
    v.hbEstop = safety.hbEstop();
    v.wheelsStill = v.motionFresh && safety.rpmLeft() == 0 && safety.rpmRight() == 0;
    v.cause = safety.cause();
    v.status0 = safety.statusByte0();
    v.rpmLeft = safety.rpmLeft();
    v.rpmRight = safety.rpmRight();
    v.hostAge = safety.hostAge(now);
    v.changes = safetyChanges_;
    IrqLock lock;
    safetyView_ = v;
}

void notifyConsole(uint32_t result) {
    TaskHandle_t c = rtos::handle(rtos::CONSOLE);
    if (c) xTaskNotify(c, app::RESULT_DONE | result, eSetValueWithOverwrite);
}

void applySafety(const app::SafetyMsg &m, uint32_t now) {
    switch (m.type) {
        case app::SafetyIn::ESTOP_FRAME:  safety.onEstopFrame(m.flag, now); break;
        case app::SafetyIn::HOST_COMMAND: safety.onHostCommand(now); break;
        case app::SafetyIn::MOTION:       safety.onMotion(m.a, m.b, now); break;
        case app::SafetyIn::HB_STATUS:    safety.onHoverboardStatus(m.flag, now); break;
        case app::SafetyIn::CONSOLE_TRIP:
            safety.trip(proto::CAUSE_HOST_REQUEST, true, now);
            notifyConsole(app::RESULT_OK);
            break;
        case app::SafetyIn::CONSOLE_RELEASE: {
            uint32_t r = 0;
            if (safety.release(now)) {
                r |= app::RESULT_OK;
                const uint8_t zero = 0;
                if (app::canReady() && estopQ_.send(zero)) r |= app::RESULT_SENT;
            }
            notifyConsole(r);
            break;
        }
    }
}

// Reads the button, runs the e-stop logic and writes the relay. Never waits on anything but its own
// period: queues are read and written without blocking, the views are copied under an interrupt lock.
void safetyTask(void *) {
    TickType_t last = xTaskGetTickCount();
    for (;;) {
        rtos::sleepUntilNext(last, SAFETY_PERIOD_MS);
        rtos::checkIn(rtos::SAFETY);
        const uint32_t now = millis();
        app::SafetyMsg m;
        while (safetyQ_.receive(m)) applySafety(m, now);
        safety.update(now, readButton());
        writeRelay(safety.relayClosed());
        // An ESTOP broadcast stays pending (Safety keeps it) while CAN is down or the queue is full.
        const int8_t b = safety.pendingBroadcast();
        if (b >= 0 && app::canReady()) {
            const uint8_t v = (uint8_t)b;
            if (estopQ_.send(v)) safety.ackBroadcast();
        }
        if (safety.takeChanged()) safetyChanges_++;
        publishSafety(now);
    }
}

// ================================================================ can task
bool canReady_ = false;
MCP2515::Result lastInit_ = MCP2515::OK;
uint32_t lastCanTry_ = 0, lastStatus_ = 0, lastHealth_ = 0;
uint8_t heartbeat_ = 0, lastEflg_ = 0;
bool statusDue_ = true;
uint32_t sentChanges_ = 0;

void publishCan(uint8_t tec, uint8_t rec) {
    IrqLock lock;
    canView_.ready = canReady_;
    canView_.eflg = lastEflg_;
    canView_.tec = tec;
    canView_.rec = rec;
}

const char *initError(MCP2515::Result r) {
    switch (r) {
        case MCP2515::NO_RESPONSE:  return "no SPI response (check wiring, 5 V/3.3 V supply, CS PA4)";
        case MCP2515::BAD_BITRATE:  return "bitrate not reachable with this crystal";
        case MCP2515::MODE_TIMEOUT: return "did not enter normal mode";
        default:                    return "ok";
    }
}

void initCan() {
    lastCanTry_ = millis();
    MCP2515::Result r = app::can.begin(MCP2515_CRYSTAL_HZ, CAN_BITRATE);
    canReady_ = r == MCP2515::OK;
    if (canReady_) {
        const CanTiming &t = app::can.timing();
        console::printf("[%6lu.%03lu] CAN ready: %lu kbit/s, MCP2515 %lu MHz, %u TQ, sample point %u.%u %%\r\n",
                        (unsigned long)(lastCanTry_ / 1000), (unsigned long)(lastCanTry_ % 1000),
                        (unsigned long)(CAN_BITRATE / 1000), (unsigned long)(MCP2515_CRYSTAL_HZ / 1000000), t.tq,
                        t.samplePermille / 10, t.samplePermille % 10);
        lastEflg_ = 0;
        statusDue_ = true;
    } else {
        app::stats.canInitFail++;
        if (r != lastInit_) {
            char msg[100];
            snprintf(msg, sizeof msg, "CAN init failed: %s. Retrying every %u ms", initError(r), CAN_RETRY_MS);
            console::event(msg);
        }
    }
    lastInit_ = r;
    publishCan(0, 0);
}

void toLights(uint16_t id, const uint8_t *data, uint8_t len, uint32_t now, bool received) {
    LightsMsg m;
    m.t = now;
    m.id = id;
    m.len = len;
    m.received = received;
    memcpy(m.data, data, sizeof m.data);
    if (!lightsQ_.send(m)) countQueueDrop();
}

void postCmd(Queue<CmdMsg, 4> &q, const CanFrame &f) {
    CmdMsg c;
    c.len = f.len;
    memcpy(c.data, f.data, sizeof c.data);
    if (!q.send(c)) countQueueDrop();
}

void postSafetyFromCan(app::SafetyIn type, bool flag, int16_t a = 0, int16_t b = 0) {
    if (!app::postSafety({type, flag, a, b})) countQueueDrop();
}

void dispatch(const CanFrame &f, uint32_t now) {
    app::stats.rx++;
    console::onFrame(f, false, now);
    if (f.ext || f.rtr) return;
    toLights((uint16_t)f.id, f.data, f.len, now, true);   // also carries BODY_CMD to the indicator
    const uint32_t id = f.id;
    if (id == proto::ID_ESTOP) {
        if (f.len >= 1) postSafetyFromCan(app::SafetyIn::ESTOP_FRAME, f.data[0] & 0x01);
    } else if (id == proto::ID_LIFT_CMD) {
        postCmd(liftQ_, f);
    } else if (id == proto::ID_HB_CMD_BASE + HOVERBOARD_NODE_ID) {
        postSafetyFromCan(app::SafetyIn::HOST_COMMAND, false);
    } else if (id == proto::ID_HB_MOTION_BASE + HOVERBOARD_NODE_ID) {
        if (f.len >= 4)
            postSafetyFromCan(app::SafetyIn::MOTION, false, proto::le16(&f.data[0]), proto::le16(&f.data[2]));
    } else if (id == proto::ID_IMU_CMD) {
        postCmd(imuQ_, f);
    } else if (id == proto::ID_HB_STATUS_BASE + HOVERBOARD_NODE_ID) {
        if (f.len > proto::HB_STATUS_FLAGS_BYTE)
            postSafetyFromCan(app::SafetyIn::HB_STATUS, f.data[proto::HB_STATUS_FLAGS_BYTE] & proto::HB_STATUS_ESTOP_BIT);
    }
}

void pollCan(uint32_t now) {
    CanFrame f;
    for (int i = 0; i < 16 && app::can.receive(f); i++) dispatch(f, now);
}

void checkCanHealth(uint32_t now) {
    if (now - lastHealth_ < 100) return;
    lastHealth_ = now;
    if (!app::can.responding(MCP2515::NORMAL)) {   // module unplugged, reset or brown-out
        canReady_ = false;
        lastInit_ = MCP2515::OK;
        console::event("MCP2515 stopped responding; re-initialising");
        initCan();
        return;
    }
    uint8_t e = app::can.eflg();
    if (e & (MCP2515::EFLG_RX0OVR | MCP2515::EFLG_RX1OVR)) {
        app::stats.rxOverflow++;
        app::can.clearOverflow();
    }
    const uint8_t rising = e & ~lastEflg_;
    if (rising & MCP2515::EFLG_TXBO) {
        app::stats.busOff++;
        console::event("CAN bus-off (no other node acknowledges, or wrong bitrate). Recovering automatically");
    } else if (rising & MCP2515::EFLG_TXEP) {
        console::event("CAN transmit error-passive: check termination, wiring and bitrate");
    }
    if ((lastEflg_ & MCP2515::EFLG_TXBO) && !(e & MCP2515::EFLG_TXBO)) console::event("CAN bus-off recovered");
    lastEflg_ = e & ~(MCP2515::EFLG_RX0OVR | MCP2515::EFLG_RX1OVR);
    publishCan(app::can.tec(), app::can.rec());
}

// Safety frames first (ESTOP broadcasts, then SAFETY_STATUS), then the queue of everything else.
void transmit(uint32_t now) {
    CanFrame f;
    uint8_t v;
    if (!canReady_) {
        // Nothing goes out without a controller; the producers retry fresh. ESTOP too: an ESTOP=1 kept
        // here would go out after a release made meanwhile and latch the hoverboard. While the hoverboard
        // must be latched, Safety asks for another one, and it opens the relay without motion frames.
        while (txQ_.receive(f)) {}
        while (estopQ_.receive(v)) {}
        return;
    }
    while (estopQ_.peek(v) && app::sendEstop(v == 1)) estopQ_.receive(v);

    const app::SafetyView s = app::safetyView();
    if (statusDue_ || s.changes != sentChanges_ || now - lastStatus_ >= STATUS_PERIOD_MS) {
        f = CanFrame();
        f.id = proto::ID_SAFETY_STATUS;
        f.len = 2;
        f.data[0] = s.status0;
        f.data[1] = heartbeat_;
        if (app::sendFrame(f)) {
            heartbeat_++;
            lastStatus_ = now;
            statusDue_ = false;
            sentChanges_ = s.changes;
        }
    }

    while (txQ_.peek(f) && app::sendFrame(f)) txQ_.receive(f);
}

void canTask(void *) {
    TickType_t last = xTaskGetTickCount();
    for (;;) {
        rtos::sleepUntilNext(last, CAN_PERIOD_MS);
        rtos::checkIn(rtos::CAN);
        const uint32_t now = millis();
        if (canReady_) {
            pollCan(now);
            checkCanHealth(now);
        } else if (now - lastCanTry_ >= CAN_RETRY_MS) {
            initCan();
        }
        transmit(millis());
        app::serviceJobs(app::Owner::CAN);
    }
}

// ================================================================ lift task
uint32_t lastLiftStatus_ = 0;
uint8_t liftHeartbeat_ = 0, lastLiftState_ = 0xFF;

void sendLiftStatus(uint32_t now) {
    Lift &lift = liftHw::controller();
    if (!app::canReady()) return;
    if (lift.state() == lastLiftState_ && now - lastLiftStatus_ < LIFT_STATUS_PERIOD_MS) return;
    const liftHw::Raw &raw = liftHw::raw();
    const int16_t pos = liftHw::positionTenthMm(), skew = liftHw::skewTenthMm();
    CanFrame f;
    f.id = proto::ID_LIFT_STATUS;
    f.len = 8;
    f.data[0] = lift.state();
    f.data[1] = (lift.homed() ? proto::LIFT_FLAG_HOMED : 0) | (lift.atTarget() ? proto::LIFT_FLAG_AT_TARGET : 0) |
                (raw.limitA ? proto::LIFT_FLAG_LIMIT_A : 0) | (raw.limitB ? proto::LIFT_FLAG_LIMIT_B : 0);
    f.data[2] = (uint8_t)pos;
    f.data[3] = (uint8_t)(pos >> 8);
    f.data[4] = (uint8_t)skew;
    f.data[5] = (uint8_t)(skew >> 8);
    f.data[6] = lift.fault();
    f.data[7] = liftHeartbeat_;
    if (app::queueFrame(f)) {
        liftHeartbeat_++;
        lastLiftStatus_ = now;
        lastLiftState_ = lift.state();
    }
}

void liftTask(void *) {
    TickType_t last = xTaskGetTickCount();
    for (;;) {
        rtos::sleepUntilNext(last, LIFT_PERIOD_MS);
        rtos::checkIn(rtos::LIFT);
        const uint32_t now = millis();
        CmdMsg c;
        while (liftQ_.receive(c)) {
            if (c.len >= 1 && c.data[0] == proto::LIFT_HOME) liftHw::home();
            else if (c.len >= 1 && c.data[0] == proto::LIFT_STOP) liftHw::stop();
            else if (c.len >= 3 && c.data[0] == proto::LIFT_GOTO) liftHw::goToTenthMm((uint16_t)(c.data[1] | (c.data[2] << 8)));
        }
        liftHw::update(now, app::safetyView().active);
        sendLiftStatus(now);
        app::serviceJobs(app::Owner::LIFT);
    }
}

// ================================================================ imu task
// The driver reads a sample when IMU_RATE_HZ says one is due, so it is called every millisecond.
void imuTask(void *) {
    TickType_t last = xTaskGetTickCount();
    for (;;) {
        rtos::sleepUntilNext(last, IMU_PERIOD_MS);
        rtos::checkIn(rtos::IMU);
        const uint32_t now = millis();
        CmdMsg c;
        while (imuQ_.receive(c)) imuHw::command(c.data, c.len, now);
        imuHw::update(now, app::safetyView().wheelsStill);
        // Frames stay in the driver's own queue while CAN is down or the transmit queue is full.
        imuHw::Frame imu;
        for (int i = 0; i < 4 && imuHw::peekFrame(imu); i++) {
            CanFrame f;
            f.id = imu.id;
            f.len = imu.len;
            memcpy(f.data, imu.data, sizeof f.data);
            if (!app::queueFrame(f)) break;
            imuHw::popFrame();
        }
        app::serviceJobs(app::Owner::IMU);
    }
}

// ================================================================ indicate task
bool wasActive_ = false;

void publishIndicator(uint32_t now) {
    app::IndicatorView v;
    v.hostFresh = app::indicator.hostFresh(now);
    v.mode = app::indicator.mode();
    v.buzzer = app::indicator.buzzer();
    IrqLock lock;
    indicatorView_ = v;
}

void updateIndicator(uint32_t now, bool active) {
    if (active && !wasActive_) app::indicator.onEstopTrip(now);
    wasActive_ = active;
    const Indicator::Outputs o = app::indicator.update(now, active);
    writeOutput(PIN_LIGHT_RED, o.red);
    writeOutput(PIN_LIGHT_AMBER, o.amber);
    writeOutput(PIN_LIGHT_GREEN, o.green);
    writeOutput(PIN_BUZZER, o.buzzer);
}

// The lights read the e-stop state straight from the safety logic, so they show it even while the
// MCP2515 is missing; everything else comes from the frames.
void updateLights(uint32_t now, const app::SafetyView &s, const app::CanView &c) {
    const uint8_t status[2] = {s.status0, 0};
    lights::onFrame(proto::ID_SAFETY_STATUS, status, sizeof status, now, false);
    lights::CanHealth h;
    h.ready = c.ready;
    h.passive = c.eflg & (MCP2515::EFLG_TXEP | MCP2515::EFLG_RXEP | MCP2515::EFLG_EWARN);
    h.busOff = c.eflg & MCP2515::EFLG_TXBO;
    lights::setCan(h);
    lights::update(now);
}

void updateLed(uint32_t now, bool canOk, bool active) {
    bool on;
    if (!canOk) on = (now / 50) % 2;               // fast flicker: CAN controller missing
    else if (active) on = (now / 250) % 2;         // 2 Hz: e-stop latched
    else on = now % 1000 < 60;                     // short heartbeat: running
    writeLed(on);
}

// Yellow LED of the RJ45 jack: blinks at 5 Hz while this board receives CAN frames, dark when it
// has heard none for 500 ms.
void updateCanLed(uint32_t now) {
    static uint32_t lastCount = 0, lastRx = 0;
    static bool heard = false;
    const uint32_t count = app::stats.rx;   // one aligned word: read without a lock
    if (count != lastCount) {
        lastCount = count;
        lastRx = now;
        heard = true;
    }
    if (now - lastRx >= 500) heard = false;
    const bool on = heard && (now / 100) % 2;
    digitalWrite(PIN_CAN_LED, on ? HIGH : LOW);
}

void handleLightsMsg(const LightsMsg &m) {
    lights::onFrame(m.id, m.data, m.len, m.t, m.received);
    if (m.received && m.id == proto::ID_BODY_CMD && m.len >= 2) app::indicator.onHostFrame(m.data[0], m.data[1], millis());
}

// Every lights:: call after setup() happens in this task: the library is not thread-safe. Frames are
// handled as they arrive; the outputs are refreshed every INDICATE_PERIOD_MS.
void indicateTask(void *) {
    TickType_t next = xTaskGetTickCount();
    for (;;) {
        next += pdMS_TO_TICKS(INDICATE_PERIOD_MS);
        for (;;) {
            const TickType_t t = xTaskGetTickCount();
            if ((int32_t)(next - t) <= 0) {
                if ((int32_t)(t - next) > (int32_t)pdMS_TO_TICKS(INDICATE_PERIOD_MS)) next = t;   // fell behind
                break;
            }
            LightsMsg m;
            if (xQueueReceive(lightsQ_.h, &m, next - t) == pdTRUE) handleLightsMsg(m);
        }
        rtos::checkIn(rtos::INDICATE);
        LightsMsg m;
        while (lightsQ_.receive(m)) handleLightsMsg(m);
        const uint32_t now = millis();
        const app::SafetyView s = app::safetyView();
        const app::CanView c = app::canView();
        updateIndicator(now, s.active);
        publishIndicator(now);
        updateLights(now, s, c);
        updateLed(now, c.ready, s.active);
        updateCanLed(now);
        app::serviceJobs(app::Owner::INDICATE);
    }
}

}  // namespace

// ================================================================ shared paths (app.h)
namespace app {

SafetyView safetyView() {
    IrqLock lock;
    return safetyView_;
}

CanView canView() {
    IrqLock lock;
    return canView_;
}

IndicatorView indicatorView() {
    IrqLock lock;
    return indicatorView_;
}

bool postSafety(const SafetyMsg &m, uint32_t waitMs) { return safetyQ_.send(m, pdMS_TO_TICKS(waitMs)); }

bool queueFrame(const CanFrame &f) {
    if (!canReady()) return false;
    if (txQ_.send(f)) return true;
    countQueueDrop();
    return false;
}

bool sendFrame(const CanFrame &f) {
    if (!canReady_) return false;
    if (!can.send(f)) {
        stats.txFail++;
        return false;
    }
    stats.tx++;
    const uint32_t now = millis();
    console::onFrame(f, true, now);
    if (!f.ext) toLights((uint16_t)f.id, f.data, f.len, now, false);
    return true;
}

bool sendEstop(bool latch) {
    CanFrame f;
    f.id = proto::ID_ESTOP;
    f.len = 1;
    f.data[0] = latch ? 1 : 0;
    return sendFrame(f);
}

bool canSelfTest(char *msg, size_t n) {
    if (!canReady_) {
        snprintf(msg, n, "MCP2515 not ready");
        return false;
    }
    pollCan(millis());   // keep frames already received
    if (!can.setMode(MCP2515::LOOPBACK)) {
        snprintf(msg, n, "could not enter loopback mode");
        return false;
    }
    CanFrame tx;
    tx.id = 0x7E5;
    tx.len = 8;
    memcpy(tx.data, "SELFTEST", 8);
    bool ok = false;
    if (can.send(tx)) {
        CanFrame rx;
        const uint32_t t0 = millis();
        while (millis() - t0 < 20) {
            if (can.receive(rx)) {
                ok = rx.id == tx.id && rx.len == tx.len && !memcmp(rx.data, tx.data, 8);
                break;
            }
            vTaskDelay(1);
        }
    }
    const bool back = can.setMode(MCP2515::NORMAL);
    if (!back) {
        canReady_ = false;
        publishCan(0, 0);
    }
    snprintf(msg, n, ok ? "frame looped back through the controller%s" : "no loopback frame received%s",
             back ? "" : "; could not return to normal mode");
    return ok && back;
}

void lampTest(uint32_t now) { indicator.lampTest(now, 3000); }

}  // namespace app

void setup() {
    rtos::installFaultHandler();
    pinMode(PIN_RELAY, OUTPUT);
    writeRelay(false);
    pinMode(PIN_ESTOP_BUTTON, INPUT_PULLUP);
    pinMode(PIN_LED, OUTPUT);
    pinMode(PIN_CAN_LED, OUTPUT);
    digitalWrite(PIN_CAN_LED, LOW);
    writeLed(false);
    for (uint32_t pin : OUTPUT_PINS) {
        pinMode(pin, OUTPUT);
        writeOutput(pin, false);
    }

    liftHw::begin();
    imuHw::Log imuLog;
    imuLog.event = console::event;
    imuLog.print = console::printf;
    imuHw::begin(imuLog);
    console::begin();
    const bool watchdogReset = IWatchdog.isReset(true);
    char resetReason[100];
    const bool haveReason = rtos::takeResetReason(resetReason, sizeof resetReason);
    delay(5);   // button pull-up settles

    safety.setEventHandler(console::event);
    safety.begin(millis(), readButton());
    // The relay stays open here: the safety task closes it on its first cycle, after the IWDG and
    // the scheduler run, so a hang in the rest of setup cannot leave it closed unwatched.
    wasActive_ = safety.active();   // no trip beeps for a state that was latched at start-up
    if (safety.takeChanged()) safetyChanges_++;
    publishSafety(millis());

    lights::begin(millis());
    SPI.begin();
    initCan();

    // FreeRTOS objects last: creating them masks the lower-priority interrupts until the scheduler runs.
    safetyQ_.create();
    estopQ_.create();
    txQ_.create();
    liftQ_.create();
    imuQ_.create();
    lightsQ_.create();
    rtos::create(rtos::SAFETY, safetyTask);
    rtos::create(rtos::CAN, canTask);
    rtos::create(rtos::LIFT, liftTask);
    rtos::create(rtos::IMU, imuTask);
    rtos::create(rtos::INDICATE, indicateTask);
    console::startTask();

    IWatchdog.begin(IWDG_TIMEOUT_US);
    if (watchdogReset) console::event("Restarted by the MCU watchdog");
    if (haveReason) console::event(resetReason);
    rtos::start();   // supervisor, then the scheduler; never returns
}

void loop() {}   // not reached: the scheduler never returns

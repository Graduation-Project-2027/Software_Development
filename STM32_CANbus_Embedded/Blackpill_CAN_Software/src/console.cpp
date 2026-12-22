#include "console.h"

#include <Arduino.h>
#include <STM32FreeRTOS.h>
#include <math.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>

#include "app.h"
#include "bootloader.h"
#include "config.h"
#include "imu_console.h"
#include "imu_hw.h"
#include "irq_lock.h"
#include "lift_hw.h"
#include "lights_console.h"
#include "protocol.h"
#include "rtos.h"

namespace console {
namespace {

enum class Trace : uint8_t { OFF, RX, ALL };

char line_[96];
uint8_t lineLen_ = 0;
volatile Trace trace_ = Trace::OFF;
bool stream_ = false;
uint32_t lastStream_ = 0;
bool stalled_ = false;

constexpr int TX_QUEUE = 127;   // USB CDC transmit queue of the core (2 packets - 1)

// ---------------------------------------------------------------- output
// Text from other tasks goes into this buffer; only the console task writes to Serial. A message
// goes in whole or not at all.
constexpr uint32_t RING_SIZE = 2048;
char ring_[RING_SIZE];
uint32_t ringHead_ = 0, ringTail_ = 0;   // free-running; used = head - tail

void countDrop() {
    IrqLock lock;
    app::stats.consoleDrops++;
}

bool ringPut(const char *s, uint32_t n) {
    IrqLock lock;
    if (RING_SIZE - (ringHead_ - ringTail_) < n) return false;
    for (uint32_t i = 0; i < n; i++) ring_[(ringHead_ + i) % RING_SIZE] = s[i];
    ringHead_ += n;
    return true;
}

bool inConsoleTask() { return rtos::isTask(rtos::CONSOLE); }

// Console task only. Writes in chunks as the USB queue drains, for at most waitMs. Gives up (and stays
// quiet until the queue is empty again) when the host does not read.
void out(const char *s, size_t n, uint32_t waitMs) {
    if (stalled_) {
        if (Serial.availableForWrite() < TX_QUEUE) { countDrop(); return; }
        stalled_ = false;
    }
    const uint32_t t0 = millis();
    while (n > 0) {
        int room = Serial.availableForWrite();
        if (room > 0) {
            size_t k = (size_t)room < n ? (size_t)room : n;
            size_t w = Serial.write(reinterpret_cast<const uint8_t *>(s), k);
            if (w == 0) return;   // not connected
            s += w;
            n -= w;
            continue;
        }
        if (millis() - t0 >= waitMs) {
            stalled_ = true;
            countDrop();
            return;
        }
        rtos::checkIn(rtos::CONSOLE);   // a slow host must not add up to a watchdog miss over a long reply
        vTaskDelay(1);
    }
}

// Console task only: moves the buffered text of the other tasks to USB.
void flushRing(uint32_t waitMs) {
    for (;;) {
        uint32_t start, len;
        {
            IrqLock lock;
            const uint32_t used = ringHead_ - ringTail_;
            if (used == 0) return;
            start = ringTail_ % RING_SIZE;
            len = used < RING_SIZE - start ? used : RING_SIZE - start;
        }
        out(&ring_[start], len, waitMs);
        IrqLock lock;
        ringTail_ += len;
    }
}

// From the console task: straight out, after what the other tasks buffered (as before the RTOS: wait up
// to waitMs for the host). From another task: into the buffer; a console job (canWait) may wait up to
// waitMs for room while the console task drains it, everything else never waits.
void emit(const char *s, size_t n, uint32_t waitMs, bool canWait) {
    if (n == 0) return;
    if (inConsoleTask()) {
        flushRing(waitMs);
        out(s, n, waitMs);
        return;
    }
    if (ringPut(s, n)) return;
    if (canWait && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING && !rtos::isTask(rtos::SAFETY)) {
        // A job runs inside another task (lift has a 50 ms deadline): never wait anywhere near it.
        const uint32_t limit = waitMs < 20 ? waitMs : 20;
        const uint32_t t0 = millis();
        while (millis() - t0 < limit) {
            vTaskDelay(1);
            if (ringPut(s, n)) return;
        }
    }
    countDrop();
}

void vout(uint32_t waitMs, bool canWait, const char *fmt, va_list ap) {
    char buf[200];
    int n = vsnprintf(buf, sizeof buf, fmt, ap);
    if (n < 0) return;
    emit(buf, (size_t)n < sizeof buf ? (size_t)n : sizeof buf - 1, waitMs, canWait);
}

// Command replies wait longer than unsolicited output.
void reply(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void reply(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    vout(60, true, fmt, ap);
    va_end(ap);
}

void stamp(char *buf, size_t n, uint32_t ms) {
    snprintf(buf, n, "[%6lu.%03lu] ", (unsigned long)(ms / 1000), (unsigned long)(ms % 1000));
}

// ---------------------------------------------------------------- frames from the can task
// For the CAN trace and the hbtest / hbdrive tests, handled here in the console task.
struct TraceFrame {
    CanFrame f;
    uint32_t t;
    bool tx;
};
StaticQueue_t frameQControl_;
uint8_t frameQStorage_[32 * sizeof(TraceFrame)];
QueueHandle_t frameQ_ = nullptr;
volatile bool testFrames_ = false;   // hbtest or hbdrive running: they want the received frames

// ---------------------------------------------------------------- jobs (app.h)
struct Job {
    app::JobFn fn = nullptr;
    char **argv = nullptr;
    int argc = 0;
    volatile app::Owner owner = app::Owner::NONE;
} job_;

// Console task: waits for a job or a safety request to finish, writing out what it prints meanwhile.
uint32_t waitDone() {
    uint32_t v = 0;
    for (;;) {
        rtos::checkIn(rtos::CONSOLE);
        flushRing(10);
        if (xTaskNotifyWait(0, 0xFFFFFFFFu, &v, pdMS_TO_TICKS(2)) == pdTRUE && (v & app::RESULT_DONE)) return v;
    }
}

void clearNotification() {
    uint32_t v;
    xTaskNotifyWait(0, 0xFFFFFFFFu, &v, 0);
}

// A console request to the safety task (estop, release). 0 if the request did not fit in its queue.
uint32_t askSafety(app::SafetyIn type) {
    clearNotification();
    if (!app::postSafety({type, false, 0, 0}, 20)) return 0;
    return waitDone();
}

const char *onOff(bool v) { return v ? "on" : "off"; }

void printStatus(uint32_t now) {
    const app::SafetyView s = app::safetyView();
    const app::CanView c = app::canView();
    const app::IndicatorView ind = app::indicatorView();
    if (s.active)
        reply("E-stop     : ACTIVE, cause %s\r\n", proto::causeName(s.cause));
    else
        reply("E-stop     : released (last cause: %s)\r\n", proto::causeName(s.cause));
    reply("Relay      : %s\r\n", s.relayClosed ? "closed, hoverboard powered" : "OPEN, hoverboard unpowered");
    reply("Button     : %s\r\n", s.buttonPressed ? "PRESSED" : "released");
    if (s.hostAge == UINT32_MAX)
        reply("Host       : no HB_CMD seen yet, watchdog %s\r\n", s.hostArmed ? "armed" : "not armed");
    else
        reply("Host       : last HB_CMD %lu ms ago, watchdog %s\r\n", (unsigned long)s.hostAge,
              s.hostArmed ? "armed" : "not armed");
    if (s.motionFresh)
        reply("Hoverboard : wheels %d / %d rpm", s.rpmLeft, s.rpmRight);
    else
        reply("Hoverboard : no motion frames");
    if (s.hbStatusFresh)
        reply(", reports e-stop %s\r\n", s.hbEstop ? "latched" : "not latched");
    else
        reply(", no status frames\r\n");
    if (c.ready)
        reply("CAN        : ok, %lu kbit/s, TEC %u, REC %u\r\n", (unsigned long)(CAN_BITRATE / 1000), c.tec, c.rec);
    else
        reply("CAN        : MCP2515 NOT READY (retrying every %u ms)\r\n", CAN_RETRY_MS);
    if (ind.hostFresh)
        reply("Indication : %s, buzzer %u (from the Pi)\r\n", proto::indicationName(ind.mode), ind.buzzer);
    else
        reply("Indication : no BODY_CMD from the Pi (green blinks)\r\n");
    reply("Uptime     : %lu s\r\n", (unsigned long)(now / 1000));
}

// can task (console job)
void printCan() {
    const CanTiming &t = app::can.timing();
    reply("Bitrate    : %lu bit/s, MCP2515 crystal %lu MHz\r\n", (unsigned long)CAN_BITRATE,
          (unsigned long)(MCP2515_CRYSTAL_HZ / 1000000));
    reply("Timing     : %u TQ (BRP %u, prop %u, PS1 %u, PS2 %u, SJW %u), sample point %u.%u %%\r\n", t.tq, t.brp,
          t.prop, t.ps1, t.ps2, t.sjw, t.samplePermille / 10, t.samplePermille % 10);
    reply("Registers  : CNF1 0x%02X, CNF2 0x%02X, CNF3 0x%02X\r\n", t.cnf1, t.cnf2, t.cnf3);
    if (!app::canReady()) {
        reply("State      : MCP2515 NOT READY\r\n");
        return;
    }
    uint8_t e = app::can.eflg();
    reply("State      : mode 0x%02X, TEC %u, REC %u, EFLG 0x%02X%s%s%s%s\r\n", app::can.mode(), app::can.tec(),
          app::can.rec(), e, (e & MCP2515::EFLG_TXBO) ? " bus-off" : "", (e & MCP2515::EFLG_TXEP) ? " tx-passive" : "",
          (e & MCP2515::EFLG_RXEP) ? " rx-passive" : "", (e & MCP2515::EFLG_EWARN) ? " warning" : "");
    reply("Node       : BODY, hoverboard node %u (HB_CMD 0x%03X, motion 0x%03X, status 0x%03X)\r\n",
          HOVERBOARD_NODE_ID, proto::ID_HB_CMD_BASE + HOVERBOARD_NODE_ID, proto::ID_HB_MOTION_BASE + HOVERBOARD_NODE_ID,
          proto::ID_HB_STATUS_BASE + HOVERBOARD_NODE_ID);
}

void printStats() {
    const Stats &s = app::stats;
    reply("rx %lu, tx %lu, tx failed %lu, rx overflow %lu, bus-off %lu, CAN init failures %lu, console drops %lu, "
          "queue drops %lu\r\n",
          (unsigned long)s.rx, (unsigned long)s.tx, (unsigned long)s.txFail, (unsigned long)s.rxOverflow,
          (unsigned long)s.busOff, (unsigned long)s.canInitFail, (unsigned long)s.consoleDrops,
          (unsigned long)s.queueDrops);
}

void printHelp() {
    reply("Commands:\r\n");
    reply("  status              e-stop, relay, button, host link, hoverboard, CAN\r\n");
    reply("  can                 bitrate, bit timing, controller state\r\n");
    reply("  stats               frame and error counters\r\n");
    reply("  tasks               RTOS tasks: state, priority, free stack, watchdog check-ins\r\n");
    reply("  estop               latch the e-stop (broadcasts ESTOP=1)\r\n");
    reply("  release             release the e-stop (broadcasts ESTOP=0; refused while the button is pressed)\r\n");
    reply("  log off|rx|all      trace received (rx) or all CAN frames\r\n");
    reply("  send ID [B0..B7]    send a standard frame, hex: send 010 01\r\n");
    reply("  selftest            MCP2515 loopback test (bus traffic paused for a few ms)\r\n");
    reply("  hbdrive L R [ms]    wheels at L / R rpm (max 80) for ms (default 2000), then a report. Wheels off the ground!\r\n");
    reply("  canscan             listen at every bitrate without sending: finds the hoverboard's real bitrate\r\n");
    reply("  hbtest              check the hoverboard link both ways (motors stay at 0 rpm)\r\n");
    reply("  lamptest            all lights on for 3 s and one beep (wiring check)\r\n");
    reply("  lift                lift state, encoder counts, limit switches\r\n");
    reply("  lift home|stop|up|down|MM   home, stop, or go to a height in mm\r\n");
    reply("  lift jog DUTY       open-loop nudge for 300 ms, + = up (bring-up: no limits checked)\r\n");
    imuConsole::help(reply);
    lightsConsole::help(reply);
    reply("  stream on|off       machine-readable @S status lines (used by the Blackpill Tool)\r\n");
    reply("  version             firmware and build information\r\n");
    reply("  dfu                 reboot into the USB DFU bootloader\r\n");
    reply("  reboot              restart the controller\r\n");
}

void printVersion() {
    reply("%s %s, built %s %s, CAN %lu bit/s, MCP2515 %lu MHz\r\n", FW_NAME, FW_VERSION, __DATE__, __TIME__,
          (unsigned long)CAN_BITRATE, (unsigned long)(MCP2515_CRYSTAL_HZ / 1000000));
}

// lift task (console job)
void printLift() {
    static const char *const STATES[] = {"not homed", "homing", "holding", "moving", "FAULT"};
    Lift &l = liftHw::controller();
    const liftHw::Raw &r = liftHw::raw();
    const int pos = liftHw::positionTenthMm(), skew = liftHw::skewTenthMm();
    reply("Lift       : %s, fault %u, %d.%d mm of %d mm, left-right %d.%d mm\r\n", STATES[l.state() <= 4 ? l.state() : 4],
          l.fault(), pos / 10, abs(pos % 10), LIFT_TRAVEL_MM, skew / 10, abs(skew % 10));
    reply("Counts     : left %ld, right %ld (from home: %ld / %ld, target %ld of %ld)\r\n", (long)r.countsLeft,
          (long)r.countsRight, (long)l.positionLeft(), (long)l.positionRight(), (long)l.target(), (long)LIFT_TRAVEL_COUNTS);
    reply("Switches   : A %s, B %s. Duty: left %d, right %d\r\n", r.limitA ? "ACTUATED" : "free",
          r.limitB ? "ACTUATED" : "free", r.dutyLeft, r.dutyRight);
}

void cmdLift(char **argv, int argc, uint32_t now) {
    const char *a = argc > 1 ? argv[1] : "";
    if (!*a || !strcmp(a, "raw") || !strcmp(a, "status")) printLift();
    else if (!strcmp(a, "home")) { liftHw::home(); reply("homing\r\n"); }
    else if (!strcmp(a, "stop")) { liftHw::stop(); reply("stopped\r\n"); }
    else if (!strcmp(a, "up")) { liftHw::goToTenthMm(LIFT_TRAVEL_MM * 10); reply("going up\r\n"); }
    else if (!strcmp(a, "down")) { liftHw::goToTenthMm(0); reply("going down\r\n"); }
    else if (!strcmp(a, "jog")) {
        const long duty = argc > 2 ? strtol(argv[2], nullptr, 10) : 0;   // not atoi: 40000 must not wrap to -25536 (down)
        if (app::safetyView().active) reply("refused: e-stop is latched\r\n");
        else if (duty == 0 || duty < -1000 || duty > 1000) reply("usage: lift jog DUTY   (-1000..1000, + = up, runs 300 ms, no limits checked)\r\n");
        else { liftHw::jog((int16_t)duty, 300, now); reply("jog %ld for 300 ms\r\n", duty); }
    } else {
        char *end;
        const double mm = strtod(a, &end);
        if (*end || !(mm >= 0 && mm <= LIFT_TRAVEL_MM)) reply("usage: lift [raw|home|stop|up|down|jog DUTY|MM]   (0..%d mm)\r\n", LIFT_TRAVEL_MM);
        else { liftHw::goToTenthMm((uint16_t)(mm * 10 + 0.5)); reply("going to %s mm\r\n", a); }
    }
}

// ---------------------------------------------------------------- bitrate scan ("canscan")
// Listens at each bitrate in listen-only mode: nothing is sent, no ACKs, no error frames, so a node at
// another bitrate is not disturbed and our error counters cannot hide anything. Counts clean frames and
// which IDs they carry. Takes ~1.2 s per bitrate in the can task (console job): no other CAN traffic
// meanwhile, but the safety task keeps reading the button and switching the relay.
void cmdCanScan(char **, int, uint32_t) {
    static const uint32_t RATES[] = {1000000, 800000, 500000, 250000, 125000, 100000};
    reply("listen-only scan, %lu MHz crystal. CAN traffic pauses for about 8 s (button and relay keep working).\r\n",
          (unsigned long)(MCP2515_CRYSTAL_HZ / 1000000));
    for (uint32_t br : RATES) {
        CanTiming t;
        if (!MCP2515::computeTiming(MCP2515_CRYSTAL_HZ, br, t)) {
            reply("  %7lu bit/s: not reachable with this crystal\r\n", (unsigned long)br);
            continue;
        }
        if (app::can.begin(MCP2515_CRYSTAL_HZ, br, MCP2515::LISTEN_ONLY) != MCP2515::OK) {
            reply("  %7lu bit/s: MCP2515 did not enter listen-only mode\r\n", (unsigned long)br);
            continue;
        }
        uint32_t total = 0, hb = 0, ids[4] = {0}, nid = 0;
        const uint32_t t0 = millis();
        CanFrame f;
        while (millis() - t0 < 1200) {
            rtos::checkIn(rtos::CAN);
            vTaskDelay(1);
            while (app::can.receive(f)) {
                total++;
                const uint32_t base = f.id - HOVERBOARD_NODE_ID;
                if (!f.ext && (base == proto::ID_HB_ODOM_BASE || base == proto::ID_HB_MOTION_BASE ||
                               base == proto::ID_HB_STATUS_BASE)) hb++;
                bool seen = false;
                for (uint32_t i = 0; i < nid; i++) seen |= ids[i] == f.id;
                if (!seen && nid < 4) ids[nid++] = f.id;
            }
        }
        const uint8_t e = app::can.eflg();
        reply("  %7lu bit/s: %3lu frames, %3lu from the hoverboard, REC %3u%s   ids", (unsigned long)br,
              (unsigned long)total, (unsigned long)hb, app::can.rec(), (e & MCP2515::EFLG_RXEP) ? " rx-passive" : "");
        for (uint32_t i = 0; i < nid; i++) reply(" %03lX", (unsigned long)ids[i]);
        reply("\r\n");
    }
    const MCP2515::Result r = app::can.begin(MCP2515_CRYSTAL_HZ, CAN_BITRATE);
    reply("back to %lu bit/s, normal mode: %s\r\n", (unsigned long)CAN_BITRATE, r == MCP2515::OK ? "ok" : "FAILED");
    reply("A row with many hoverboard frames and REC 0 is the hoverboard's real bitrate.\r\n");
}

// ---------------------------------------------------------------- hoverboard link test ("hbtest")
// Proves both directions with the motors never commanded above 0 rpm:
//   1 listen     the board's 0x181 / 0x281 / 0x381 arrive            (hoverboard -> us)
//   2 e-stop     ESTOP=1 shows up in its status flags, ESTOP=0 clears (us -> hoverboard)
//   3 command    HB_CMD 0 rpm clears its "command timeout" flag
// Runs in the console task; frames go out through the can task's queue.
enum class Hb : uint8_t { IDLE, LISTEN, ESTOP, RELEASE, COMMAND };

struct HbTest {
    Hb phase = Hb::IDLE;
    uint32_t since = 0, lastSend = 0;
    uint32_t odom = 0, motion = 0, status = 0;
    uint8_t d[8] = {0};
    bool sawLatched = false, sawReleased = false, sawCommanded = false;
} hb_;

constexpr uint32_t HB_LISTEN_MS = 3000, HB_STEP_MS = 700;

void hbFrame(const CanFrame &f) {
    if (hb_.phase == Hb::IDLE || f.ext || f.rtr) return;
    if (f.id == proto::ID_HB_ODOM_BASE + HOVERBOARD_NODE_ID) hb_.odom++;
    else if (f.id == proto::ID_HB_MOTION_BASE + HOVERBOARD_NODE_ID) hb_.motion++;
    else if (f.id == proto::ID_HB_STATUS_BASE + HOVERBOARD_NODE_ID && f.len == 8) {
        hb_.status++;
        memcpy(hb_.d, f.data, 8);
        const bool latched = f.data[proto::HB_STATUS_FLAGS_BYTE] & proto::HB_STATUS_ESTOP_BIT;
        if (hb_.phase == Hb::ESTOP && latched) hb_.sawLatched = true;
        if (hb_.phase == Hb::RELEASE && !latched) hb_.sawReleased = true;
        if (hb_.phase == Hb::COMMAND && !(f.data[proto::HB_STATUS_FLAGS_BYTE] & 0x02)) hb_.sawCommanded = true;
    }
}

void hbStart(uint32_t now) {
    if (!app::canReady()) {
        reply("FAIL: the MCP2515 on this board is not answering (SPI wiring or power)\r\n");
        return;
    }
    // Latched, the relay is open (no hoverboard to test), and our ESTOP=0 step would fight this node's
    // own ESTOP=1 re-sends while it brakes.
    if (app::safetyView().active) {
        reply("refused: the e-stop is latched, so the hoverboard is unpowered (type release first)\r\n");
        return;
    }
    hb_ = HbTest();
    hb_.phase = Hb::LISTEN;
    hb_.since = now;
    reply("listening for hoverboard node %u for %lu s...\r\n", HOVERBOARD_NODE_ID, (unsigned long)(HB_LISTEN_MS / 1000));
}

void hbFinish(bool listened) {
    hb_.phase = Hb::IDLE;
    if (!listened) {
        const app::CanView c = app::canView();
        const uint8_t tec = c.tec, rec = c.rec;
        reply("FAIL: nothing received from the hoverboard. TEC %u, REC %u\r\n", tec, rec);
        if (rec > 0)
            reply("  something is on the bus but unreadable: bitrate or crystal setting differs, or CANH/CANL swapped\r\n");
        else
            reply("  bus silent and nobody acknowledges us: hoverboard powered? VARIANT_CAN flashed? CANH/CANL,\r\n"
                  "  its transceiver's 5 V and GND, TXD on pin 62 (PB9), RXD on pin 61 (PB8)\r\n");
        return;
    }
    const bool tx = hb_.sawLatched && hb_.sawReleased && hb_.sawCommanded;
    reply("e-stop latched: %s, released: %s, 0 rpm command accepted: %s\r\n", hb_.sawLatched ? "yes" : "NO",
          hb_.sawReleased ? "yes" : "NO", hb_.sawCommanded ? "yes" : "NO");
    if (tx) reply("PASS: both directions work\r\n");
    else reply("FAIL: we hear the hoverboard but it does not react to us: check its RXD wire (PB8, pin 61)\r\n");
}

// ---------------------------------------------------------------- wheel test ("hbdrive L R [ms]")
// Drives the hoverboard's wheels at fixed speeds (rpm, + = robot forward) for a short time, then brings
// them to 0 and reports what the board measured: speed, DC current and hall steps per wheel.
// Stops at once if the e-stop latches. Bench use, wheels off the ground.
struct HbDrive {
    bool on = false, stopping = false;
    int16_t cmdL = 0, cmdR = 0;
    uint32_t since = 0, runMs = 0, lastSend = 0, lastShow = 0;
    bool haveStart = false;
    int32_t startL = 0, startR = 0, lastL = 0, lastR = 0;
    int16_t rpmL = 0, rpmR = 0, peakL = 0, peakR = 0;
    int16_t curL = 0, curR = 0, peakCurL = 0, peakCurR = 0;
    uint32_t odomFrames = 0;
} drv_;

constexpr int16_t DRIVE_MAX_RPM = 80;
constexpr uint32_t DRIVE_MAX_MS = 5000, DRIVE_STOP_MS = 800;
constexpr int32_t HALL_STEPS_PER_REV = 90;

int16_t abs16(int16_t v) { return v < 0 ? (int16_t)-v : v; }
int32_t le32(const uint8_t *p) { return (int32_t)((uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24); }

void driveFrame(const CanFrame &f) {
    if (!drv_.on || f.ext || f.rtr || f.len < 8) return;
    if (f.id == proto::ID_HB_ODOM_BASE + HOVERBOARD_NODE_ID) {
        drv_.lastL = le32(&f.data[0]);
        drv_.lastR = le32(&f.data[4]);
        if (!drv_.haveStart) {
            drv_.startL = drv_.lastL;
            drv_.startR = drv_.lastR;
            drv_.haveStart = true;
        }
        drv_.odomFrames++;
    } else if (f.id == proto::ID_HB_MOTION_BASE + HOVERBOARD_NODE_ID) {
        drv_.rpmL = proto::le16(&f.data[0]);
        drv_.rpmR = proto::le16(&f.data[2]);
        drv_.curL = proto::le16(&f.data[4]);
        drv_.curR = proto::le16(&f.data[6]);
        if (abs16(drv_.rpmL) > abs16(drv_.peakL)) drv_.peakL = drv_.rpmL;
        if (abs16(drv_.rpmR) > abs16(drv_.peakR)) drv_.peakR = drv_.rpmR;
        if (abs16(drv_.curL) > abs16(drv_.peakCurL)) drv_.peakCurL = drv_.curL;
        if (abs16(drv_.curR) > abs16(drv_.peakCurR)) drv_.peakCurR = drv_.curR;
    }
}

void sendWheels(int16_t l, int16_t r) {
    CanFrame f;
    f.id = proto::ID_HB_CMD_BASE + HOVERBOARD_NODE_ID;
    f.len = 4;
    f.data[0] = (uint8_t)l;
    f.data[1] = (uint8_t)((uint16_t)l >> 8);
    f.data[2] = (uint8_t)r;
    f.data[3] = (uint8_t)((uint16_t)r >> 8);
    app::queueFrame(f);
}

// Hundredths of an ampere as "1.23".
void amps(char *buf, size_t n, int16_t centi) {
    const int v = centi < 0 ? -centi : centi;
    snprintf(buf, n, "%s%d.%02d", centi < 0 ? "-" : "", v / 100, v % 100);
}

void wheelLine(const char *name, int16_t cmd, int32_t steps, int16_t peak, int16_t peakCur) {
    char a[12];
    amps(a, sizeof a, peakCur);
    const int32_t turns10 = steps * 10 / HALL_STEPS_PER_REV;
    const int32_t mag = turns10 < 0 ? -turns10 : turns10;
    const char *dir = steps > 10 ? "forward (+)" : steps < -10 ? "BACKWARD (-)" : "did not turn";
    reply("  %-5s commanded %4d rpm: %5ld hall steps (%s%ld.%ld turns) %s, peak %d rpm, peak %s A\r\n", name, cmd,
          (long)steps, turns10 < 0 ? "-" : "", (long)(mag / 10), (long)(mag % 10), dir, peak, a);
}

void driveReport() {
    drv_.on = false;
    if (drv_.odomFrames == 0) {
        reply("FAIL: no odometry from the hoverboard during the test (is it on the bus? run hbtest)\r\n");
        return;
    }
    const int32_t dL = drv_.lastL - drv_.startL, dR = drv_.lastR - drv_.startR;
    reply("result:\r\n");
    wheelLine("left", drv_.cmdL, dL, drv_.peakL, drv_.peakCurL);
    wheelLine("right", drv_.cmdR, dR, drv_.peakR, drv_.peakCurR);
    reply("check by eye: a positive command must turn that wheel so the robot would roll FORWARD.\r\n");
}

void cmdHbDrive(char **argv, int argc, uint32_t now) {
    if (argc < 3) {
        reply("usage: hbdrive LEFT RIGHT [ms]   rpm, + = robot forward, |rpm| <= %d, ms <= %lu. e.g. hbdrive 30 0\r\n",
              DRIVE_MAX_RPM, (unsigned long)DRIVE_MAX_MS);
        return;
    }
    if (!app::canReady()) { reply("refused: the MCP2515 is not ready\r\n"); return; }
    if (app::safetyView().active) { reply("refused: the e-stop is latched (type release)\r\n"); return; }
    long l = strtol(argv[1], nullptr, 10), r = strtol(argv[2], nullptr, 10);
    long ms = argc > 3 ? strtol(argv[3], nullptr, 10) : 2000;
    if (l > DRIVE_MAX_RPM) l = DRIVE_MAX_RPM;
    if (l < -DRIVE_MAX_RPM) l = -DRIVE_MAX_RPM;
    if (r > DRIVE_MAX_RPM) r = DRIVE_MAX_RPM;
    if (r < -DRIVE_MAX_RPM) r = -DRIVE_MAX_RPM;
    if (ms < 200) ms = 200;
    if (ms > (long)DRIVE_MAX_MS) ms = DRIVE_MAX_MS;
    drv_ = HbDrive();
    drv_.on = true;
    drv_.cmdL = (int16_t)l;
    drv_.cmdR = (int16_t)r;
    drv_.runMs = (uint32_t)ms;
    drv_.since = drv_.lastShow = now;
    reply("driving left %ld rpm, right %ld rpm for %ld ms (estop stops it)...\r\n", l, r, ms);
}

void drivePoll(uint32_t now) {
    if (!drv_.on) return;
    if (app::safetyView().active) {
        sendWheels(0, 0);
        drv_.on = false;
        reply("stopped: e-stop latched\r\n");
        return;
    }
    const uint32_t t = now - drv_.since;
    if (!drv_.stopping && t >= drv_.runMs) drv_.stopping = true;
    if (now - drv_.lastSend >= 20) {          // 50 Hz, like the Pi's bridge
        drv_.lastSend = now;
        if (drv_.stopping) sendWheels(0, 0);
        else sendWheels(drv_.cmdL, drv_.cmdR);
    }
    if (!drv_.stopping && now - drv_.lastShow >= 500) {
        drv_.lastShow = now;
        char a[12], b[12];
        amps(a, sizeof a, drv_.curL);
        amps(b, sizeof b, drv_.curR);
        reply("  %2lu.%lu s  rpm L %4d R %4d   current L %s A R %s A\r\n", (unsigned long)(t / 1000),
              (unsigned long)(t % 1000 / 100), drv_.rpmL, drv_.rpmR, a, b);
    }
    if (drv_.stopping && t >= drv_.runMs + DRIVE_STOP_MS) driveReport();
}

void hbPoll(uint32_t now) {
    if (hb_.phase == Hb::IDLE) return;
    const uint32_t t = now - hb_.since;
    if (hb_.phase == Hb::LISTEN) {
        if (t < HB_LISTEN_MS) return;
        reply("received: odometry %lu, motion %lu, status %lu frames\r\n", (unsigned long)hb_.odom,
              (unsigned long)hb_.motion, (unsigned long)hb_.status);
        if (hb_.status == 0) { hbFinish(false); return; }
        const int mv10 = hb_.d[0] | (hb_.d[1] << 8);
        reply("  battery %d.%02d V, board %d C, motor errors L %u R %u, its CAN error counter %u\r\n", mv10 / 100,
              mv10 % 100, (int8_t)hb_.d[3], hb_.d[4] & 0x0F, hb_.d[4] >> 4, hb_.d[6]);
        hb_.phase = Hb::ESTOP;
        hb_.since = now;
        return;
    }
    const uint32_t period = hb_.phase == Hb::COMMAND ? 20 : 100;
    if (now - hb_.lastSend >= period) {
        hb_.lastSend = now;
        if (hb_.phase == Hb::COMMAND) {
            CanFrame f;
            f.id = proto::ID_HB_CMD_BASE + HOVERBOARD_NODE_ID;
            f.len = 4;                       // left 0 rpm, right 0 rpm
            app::queueFrame(f);
        } else {
            CanFrame f;
            f.id = proto::ID_ESTOP;
            f.len = 1;
            f.data[0] = hb_.phase == Hb::ESTOP ? 1 : 0;
            app::queueFrame(f);
        }
    }
    if (t < HB_STEP_MS) return;
    hb_.since = now;
    if (hb_.phase == Hb::ESTOP) hb_.phase = Hb::RELEASE;
    else if (hb_.phase == Hb::RELEASE) hb_.phase = Hb::COMMAND;
    else hbFinish(true);
}

bool parseHex(const char *s, uint32_t &v) {
    if (!s || !*s) return false;
    char *end;
    v = strtoul(s, &end, 16);
    return *end == 0;
}

// can task (console job)
void cmdSend(char **argv, int argc, uint32_t) {
    uint32_t id;
    if (argc < 2 || !parseHex(argv[1], id) || id > 0x7FF || argc > 10) {
        reply("usage: send ID [B0..B7]   (hex, standard ID up to 7FF)\r\n");
        return;
    }
    CanFrame f;
    f.id = id;
    f.len = (uint8_t)(argc - 2);
    for (int i = 0; i < f.len; i++) {
        uint32_t b;
        if (!parseHex(argv[2 + i], b) || b > 0xFF) {
            reply("bad byte '%s'\r\n", argv[2 + i]);
            return;
        }
        f.data[i] = (uint8_t)b;
    }
    reply(app::sendFrame(f) ? "sent\r\n" : "not sent (CAN not ready or transmit buffers full)\r\n");
}

// Console jobs: these run in the task that owns the hardware (app::runJob).
void jobCan(char **, int, uint32_t) { printCan(); }
void jobSelfTest(char **, int, uint32_t) {
    char msg[96];
    bool ok = app::canSelfTest(msg, sizeof msg);
    reply("selftest %s: %s\r\n", ok ? "PASSED" : "FAILED", msg);
}
void jobImu(char **argv, int argc, uint32_t now) { imuConsole::command(argv, argc, now, reply); }
void jobLights(char **argv, int argc, uint32_t now) { lightsConsole::command(argv, argc, now, reply); }
void jobLampTest(char **, int, uint32_t now) {
    app::lampTest(now);
    reply("red, amber and green on for 3 s, one beep\r\n");
}

void run(char *cmdline, uint32_t now) {
    char *argv[12];
    int argc = 0;
    for (char *tok = strtok(cmdline, " \t"); tok && argc < 12; tok = strtok(nullptr, " \t")) argv[argc++] = tok;
    if (argc == 0) return;
    for (char *p = argv[0]; *p; p++) *p = (char)tolower(*p);
    const char *c = argv[0];
    const char *arg = argc > 1 ? argv[1] : "";
    using app::Owner;

    if (!strcmp(c, "help") || !strcmp(c, "?")) printHelp();
    else if (!strcmp(c, "status")) printStatus(now);
    else if (!strcmp(c, "can")) app::runJob(Owner::CAN, jobCan, argv, argc);
    else if (!strcmp(c, "stats")) printStats();
    else if (!strcmp(c, "tasks")) rtos::printTasks(reply);
    else if (!strcmp(c, "version")) printVersion();
    else if (!strcmp(c, "estop")) {
        if (askSafety(app::SafetyIn::CONSOLE_TRIP)) reply("e-stop latched\r\n");
        else reply("not done: the safety task's queue is full, try again\r\n");
    } else if (!strcmp(c, "release")) {
        const uint32_t r = askSafety(app::SafetyIn::CONSOLE_RELEASE);
        if (!r) reply("not done: the safety task's queue is full, try again\r\n");
        else if (r & app::RESULT_OK) reply(r & app::RESULT_SENT ? "released, ESTOP=0 sent\r\n" : "released, ESTOP=0 NOT sent\r\n");
        else reply("refused: e-stop button is pressed\r\n");
    } else if (!strcmp(c, "log")) {
        if (!strcmp(arg, "off")) trace_ = Trace::OFF;
        else if (!strcmp(arg, "all")) trace_ = Trace::ALL;
        else if (!strcmp(arg, "rx") || !strcmp(arg, "on")) trace_ = Trace::RX;
        else trace_ = trace_ == Trace::OFF ? Trace::RX : Trace::OFF;
        reply("CAN trace %s\r\n", trace_ == Trace::OFF ? "off" : trace_ == Trace::RX ? "rx" : "rx+tx");
    } else if (!strcmp(c, "stream")) {
        stream_ = !strcmp(arg, "on") || (strcmp(arg, "off") && !stream_);
        reply("stream %s\r\n", onOff(stream_));
    } else if (!strcmp(c, "send")) app::runJob(Owner::CAN, cmdSend, argv, argc);
    else if (!strcmp(c, "selftest")) {
        app::runJob(Owner::CAN, jobSelfTest, argv, argc);
    } else if (!strcmp(c, "hbdrive")) {
        cmdHbDrive(argv, argc, now);
    } else if (!strcmp(c, "canscan")) {
        // The scan stops all CAN traffic for ~8 s, ESTOP frames from the Pi included: only with the
        // e-stop already latched (relay open), so nothing can need stopping meanwhile.
        if (!app::safetyView().active) reply("canscan pauses CAN for about 8 s, so ESTOP frames from the Pi would be missed. Latch the e-stop first ('estop'), then scan\r\n");
        else app::runJob(Owner::CAN, cmdCanScan, argv, argc);
    } else if (!strcmp(c, "hbtest")) {
        hbStart(now);
    } else if (!strcmp(c, "lift")) {
        app::runJob(Owner::LIFT, cmdLift, argv, argc);
    } else if (!strcmp(c, "imu")) {
        app::runJob(Owner::IMU, jobImu, argv, argc);
    } else if (!strcmp(c, "lights")) {
        app::runJob(Owner::INDICATE, jobLights, argv, argc);
    } else if (!strcmp(c, "lamptest")) {
        app::runJob(Owner::INDICATE, jobLampTest, argv, argc);
    } else if (!strcmp(c, "dfu")) {
        reply("Rebooting into the DFU bootloader...\r\n");
        rebootToDfu();
    } else if (!strcmp(c, "reboot")) {
        reply("Rebooting...\r\n");
        vTaskDelay(pdMS_TO_TICKS(20));   // let USB send the line
        NVIC_SystemReset();
    } else reply("unknown command '%s', type help\r\n", c);
}

void streamLine(uint32_t now) {
    const app::SafetyView s = app::safetyView();
    const app::CanView c = app::canView();
    const app::IndicatorView ind = app::indicatorView();
    char buf[240];
    int n = snprintf(buf, sizeof buf,
                     "@S up=%lu active=%u power=%u button=%u cause=%u armed=%u host_ms=%ld motion=%u rpm_l=%d "
                     "rpm_r=%d hb=%u hb_estop=%u can=%u tec=%u rec=%u rx=%lu tx=%lu ind=%d\r\n",
                     (unsigned long)now, s.active, s.relayClosed, s.buttonPressed, s.cause, s.hostArmed,
                     s.hostAge == UINT32_MAX ? -1L : (long)s.hostAge, s.motionFresh, s.rpmLeft, s.rpmRight,
                     s.hbStatusFresh, s.hbEstop, c.ready, c.ready ? c.tec : 0, c.ready ? c.rec : 0,
                     (unsigned long)app::stats.rx, (unsigned long)app::stats.tx,
                     ind.hostFresh ? (int)ind.mode : -1);
    if (n > 0) out(buf, (size_t)n < sizeof buf ? (size_t)n : sizeof buf - 1, 10);
}

void traceLine(const TraceFrame &t) {
    char buf[80];
    stamp(buf, sizeof buf, t.t);
    size_t n = strlen(buf);
    n += snprintf(buf + n, sizeof buf - n, "%s %03lX [%u]", t.tx ? "TX" : "RX", (unsigned long)t.f.id, t.f.len);
    for (uint8_t i = 0; i < t.f.len && n < sizeof buf - 4; i++) n += snprintf(buf + n, sizeof buf - n, " %02X", t.f.data[i]);
    snprintf(buf + n, sizeof buf - n, "\r\n");
    out(buf, strlen(buf), 5);
}

void handleFrames() {
    TraceFrame t;
    while (frameQ_ && xQueueReceive(frameQ_, &t, 0) == pdTRUE) {
        if (!t.tx) {
            hbFrame(t.f);
            driveFrame(t.f);
        }
        if (trace_ == Trace::ALL || (trace_ == Trace::RX && !t.tx)) {
            flushRing(5);   // keep the order of events and trace lines
            traceLine(t);
        }
    }
}

void poll(uint32_t now) {
    while (Serial.available() > 0) {
        int ch = Serial.read();
        if (ch == '\r' || ch == '\n') {
            if (lineLen_ > 0) {
                line_[lineLen_] = 0;
                lineLen_ = 0;
                run(line_, now);
            }
        } else if (ch == 0x08 || ch == 0x7F) {
            if (lineLen_ > 0) lineLen_--;
        } else if (ch >= 0x20 && lineLen_ < sizeof line_ - 1) {
            line_[lineLen_++] = (char)ch;
        }
    }
    hbPoll(now);
    drivePoll(now);
    testFrames_ = hb_.phase != Hb::IDLE || drv_.on;
    if (stream_ && now - lastStream_ >= STREAM_PERIOD_MS) {
        lastStream_ = now;
        streamLine(now);
    }
}

}  // namespace

void begin() {
    Serial.begin(115200);
}

void startTask() {
    frameQ_ = xQueueCreateStatic(32, sizeof(TraceFrame), frameQStorage_, &frameQControl_);
    rtos::create(rtos::CONSOLE, task);
}

void task(void *) {
    for (;;) {
        rtos::checkIn(rtos::CONSOLE);
        handleFrames();
        poll(millis());
        flushRing(10);
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

void printf(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    vout(10, false, fmt, ap);
    va_end(ap);
}

void event(const char *msg) {
    char buf[200];
    stamp(buf, sizeof buf, millis());
    size_t n = strlen(buf);
    snprintf(buf + n, sizeof buf - n, "%s\r\n", msg);
    emit(buf, strlen(buf), 10, false);
}

void onFrame(const CanFrame &f, bool tx, uint32_t now) {
    const Trace tr = trace_;
    const bool want = tr == Trace::ALL || (tr == Trace::RX && !tx) || (!tx && testFrames_);
    if (!want || !frameQ_) return;
    TraceFrame t;
    t.f = f;
    t.t = now;
    t.tx = tx;
    if (xQueueSend(frameQ_, &t, 0) != pdTRUE) countDrop();
}

}  // namespace console

// ---------------------------------------------------------------- console jobs (app.h)
namespace app {

void runJob(Owner owner, JobFn fn, char **argv, int argc) {
    using console::job_;
    console::clearNotification();
    job_.fn = fn;
    job_.argv = argv;
    job_.argc = argc;
    __DMB();
    job_.owner = owner;   // published last: the owner may pick it up at once
    console::waitDone();
}

void serviceJobs(Owner owner) {
    using console::job_;
    if (job_.owner != owner) return;
    job_.fn(job_.argv, job_.argc, millis());
    job_.owner = Owner::NONE;
    TaskHandle_t c = rtos::handle(rtos::CONSOLE);
    if (c) xTaskNotify(c, RESULT_DONE, eSetValueWithOverwrite);
}

}  // namespace app

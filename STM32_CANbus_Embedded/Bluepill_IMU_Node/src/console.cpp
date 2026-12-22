#include "console.h"

#include <Arduino.h>
#include <STM32FreeRTOS.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "app.h"
#include "config.h"
#include "imu_console.h"
#include "imu_hw.h"
#include "tasks.h"
#if LIGHTS_ENABLED
#include "lights_console.h"
#endif

namespace {

enum class Trace : uint8_t { OFF, RX, ALL };

// The "imu" and "lights" replies are written into a buffer by the owning task, then printed here.
// The lights status is the longest reply (about 1 KB).
#if LIGHTS_ENABLED
constexpr size_t CAPTURE_BYTES = 1280;
#else
constexpr size_t CAPTURE_BYTES = 768;
#endif
constexpr size_t CHUNK = 128;                       // console writes at most this much per wait for room
constexpr TickType_t OTHERS_WAIT = pdMS_TO_TICKS(2);   // other tasks wait this long for the mutex at most

using Handler = void (*)(char **argv, int argc, uint32_t nowMs, void (*reply)(const char *fmt, ...));

struct Request {
    Handler fn = nullptr;
    char **argv = nullptr;
    int argc = 0;
    uint32_t now = 0;
};

char line_[80];
uint8_t len_ = 0;
volatile Trace trace_ = Trace::OFF;
volatile uint32_t drops_ = 0;
SemaphoreHandle_t mutex_ = nullptr;
StaticSemaphore_t mutexBuffer_;
TaskHandle_t self_ = nullptr;
Request request_[(int)console::Owner::COUNT];
volatile bool pending_[(int)console::Owner::COUNT] = {};
char capture_[CAPTURE_BYTES];
size_t captureLen_ = 0;
bool captureCut_ = false;

bool isConsoleTask() { return self_ != nullptr && xTaskGetCurrentTaskHandle() == self_; }

// The console task waits for room in the UART buffer, without holding the mutex while it waits.
// Other tasks wait at most `wait` for the mutex and drop the line if the buffer has no room for it.
void emit(const char *buf, size_t n, TickType_t wait) {
    if (n == 0) return;
    if (xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED) {   // start-up: nothing else runs yet
        Serial.write(buf, n);
        return;
    }
    if (isConsoleTask()) {
        while (n > 0) {
            const size_t part = n < CHUNK ? n : CHUNK;
            xSemaphoreTake(mutex_, portMAX_DELAY);
            const bool room = (size_t)Serial.availableForWrite() >= part;
            if (room) Serial.write(buf, part);
            xSemaphoreGive(mutex_);
            if (room) {
                buf += part;
                n -= part;
            } else {
                tasks::checkIn(tasks::CONSOLE);
                vTaskDelay(pdMS_TO_TICKS(2));
            }
        }
        return;
    }
    if (xSemaphoreTake(mutex_, wait) != pdTRUE) {
        drops_++;
        return;
    }
    if ((size_t)Serial.availableForWrite() >= n) Serial.write(buf, n);
    else drops_++;
    xSemaphoreGive(mutex_);
}

void vout(const char *fmt, va_list ap) {
    char buf[200];
    const int n = vsnprintf(buf, sizeof buf, fmt, ap);
    if (n <= 0) return;
    emit(buf, (size_t)n < sizeof buf ? (size_t)n : sizeof buf - 1, OTHERS_WAIT);
}

void reply(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void reply(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    vout(fmt, ap);
    va_end(ap);
}

// Reply function for commands run in another task: appends to the capture buffer.
void capture(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void capture(const char *fmt, ...) {
    const size_t room = sizeof capture_ - captureLen_;
    if (room <= 1) {
        captureCut_ = true;
        return;
    }
    va_list ap;
    va_start(ap, fmt);
    const int n = vsnprintf(capture_ + captureLen_, room, fmt, ap);
    va_end(ap);
    if (n < 0) return;
    if ((size_t)n >= room) {
        captureLen_ = sizeof capture_ - 1;
        captureCut_ = true;
    } else {
        captureLen_ += (size_t)n;
    }
}

// Run a command in the task that owns its state, wait for it, print what it wrote.
void handOver(console::Owner owner, Handler fn, char **argv, int argc, uint32_t now) {
    const int o = (int)owner;
    captureLen_ = 0;
    captureCut_ = false;
    request_[o].fn = fn;
    request_[o].argv = argv;
    request_[o].argc = argc;
    request_[o].now = now;
    __DMB();
    pending_[o] = true;
    while (pending_[o]) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
        tasks::checkIn(tasks::CONSOLE);   // a hung owner is caught by its own deadline, not ours
    }
    __DMB();
    emit(capture_, captureLen_, 0);
    if (captureCut_) reply("(reply cut short: console buffer full)\r\n");
}

void stamp(char *buf, size_t n) {
    const uint32_t ms = millis();
    snprintf(buf, n, "[%6lu.%03lu] ", (unsigned long)(ms / 1000), (unsigned long)(ms % 1000));
}

const char *canState(const bxcan::Status &s) {
    if (!bxcan::started()) return "NOT STARTED";
    if (s.busOff) return "BUS OFF";
    if (s.passive) return "ERROR PASSIVE (frames not acknowledged)";
    if (s.warning) return "error warning";
    return "ok";
}

void printStatus(uint32_t now) {
    reply("%s %s, up %lu s, last reset: %s\r\n", FW_NAME, FW_VERSION, (unsigned long)(now / 1000), app::resetCause);

    const node::BitTiming &t = bxcan::timing();
    const bxcan::Status s = bxcan::status();
    const bxcan::Stats &st = bxcan::stats();
    reply("CAN %lu kbit/s: %s\r\n", (unsigned long)(CAN_BITRATE / 1000), canState(s));
    if (!bxcan::started())
        reply("  start failed: %s (retrying every %u ms)\r\n", bxcan::resultText(app::canResult), CAN_RETRY_MS);
    reply("  PCLK1 %lu MHz, prescaler %u, %u TQ (BS1 %u, BS2 %u, SJW %u), sample point %u.%u %%\r\n",
          (unsigned long)(bxcan::pclkHz() / 1000000), t.prescaler, t.tq, t.bs1, t.bs2, t.sjw, t.samplePermille / 10,
          t.samplePermille % 10);
    reply("  TEC %u, REC %u, last error: %s\r\n", s.tec, s.rec, bxcan::errorName(s.lastError));
    reply("  frames sent %lu, received %lu, dropped from stuck mailboxes %lu, receive overruns %lu\r\n",
          (unsigned long)st.tx, (unsigned long)st.rx, (unsigned long)st.aborted, (unsigned long)st.rxOverruns);

    const node::WheelGate wheels = app::wheels();
    if (!wheels.seen())
        reply("Hoverboard: no motion frames (0x%03X) yet. Gyro bias tracking waits for them\r\n",
              0x280 + HOVERBOARD_NODE_ID);
    else if (!wheels.fresh(now))
        reply("Hoverboard: last motion frame %lu ms ago. Gyro bias tracking paused\r\n",
              (unsigned long)wheels.sinceMs(now));
    else
        reply("Hoverboard: wheels %d / %d rpm (%s)\r\n", wheels.left(), wheels.right(),
              wheels.still(now) ? "still: gyro bias tracking on" : "moving");

    const imuHw::Info &i = imuHw::info();
    if (!i.present) reply("IMU: not found. Type 'imu' for the reason\r\n");
    else
        reply("IMU: %s, %lu samples (%s). Type 'imu' for the values\r\n",
              i.gyroCalibrated ? "running" : "measuring the gyro bias", (unsigned long)i.samples,
              i.dataReady ? "on the INT pin" : "on a timer");
}

void help() {
    reply("%s %s commands:\r\n", FW_NAME, FW_VERSION);
    reply("  help                this list\r\n");
    reply("  status              CAN state and counters, hoverboard wheels, IMU summary\r\n");
    imuConsole::help(reply);
#if LIGHTS_ENABLED
    lightsConsole::help(reply);
#else
    reply("  lights              (off in this build: LIGHTS_ENABLED 0, see the README)\r\n");
#endif
    reply("  log off|rx|all      trace received (rx) or all CAN frames (lines are dropped if the port can't keep up)\r\n");
    reply("  tasks               FreeRTOS tasks: state, priority, free stack, check-ins, watchdog\r\n");
    reply("  version             firmware and build information\r\n");
    reply("  reboot              restart the node\r\n");
}

void run(char *cmd, uint32_t now) {
    char *argv[6];
    int argc = 0;
    char *save = nullptr;
    for (char *tok = strtok_r(cmd, " \t", &save); tok && argc < 6; tok = strtok_r(nullptr, " \t", &save))
        argv[argc++] = tok;
    if (argc == 0) return;
    const char *c = argv[0];
    if (!strcmp(c, "help") || !strcmp(c, "?")) help();
    else if (!strcmp(c, "status")) printStatus(now);
    else if (!strcmp(c, "imu")) handOver(console::Owner::IMU, imuConsole::command, argv, argc, now);
#if LIGHTS_ENABLED
    else if (!strcmp(c, "lights")) handOver(console::Owner::INDICATE, lightsConsole::command, argv, argc, now);
#else
    else if (!strcmp(c, "lights")) reply("Lights disabled (LIGHTS_ENABLED 0 in config.h). Env bluepill_128k has them\r\n");
#endif
    else if (!strcmp(c, "tasks")) {
        tasks::print(reply);
        reply("Lost between tasks: console lines %lu, frames for the lights %lu, IMU_CMD frames %lu\r\n",
              (unsigned long)drops_, (unsigned long)app::lightsQueueDrops, (unsigned long)app::imuCmdDrops);
    }
    else if (!strcmp(c, "log")) {
        const char *a = argc > 1 ? argv[1] : "";
        if (!strcmp(a, "rx")) trace_ = Trace::RX;
        else if (!strcmp(a, "all")) trace_ = Trace::ALL;
        else if (!strcmp(a, "off")) trace_ = Trace::OFF;
        else { reply("usage: log off|rx|all\r\n"); return; }
        reply("trace %s\r\n", a);
    } else if (!strcmp(c, "version")) {
        reply("%s %s, built %s %s, CAN %lu bit/s, I2C %lu Hz\r\n", FW_NAME, FW_VERSION, __DATE__, __TIME__,
              (unsigned long)CAN_BITRATE, (unsigned long)IMU_I2C_HZ);
    } else if (!strcmp(c, "reboot")) {
        reply("rebooting\r\n");
        Serial.flush();
        NVIC_SystemReset();
    } else reply("unknown command '%s'. Type help\r\n", c);
}

void echo(const char *s, size_t n) { emit(s, n, 0); }

void poll(uint32_t nowMs) {
    while (Serial.available() > 0) {
        const char ch = (char)Serial.read();
        if (ch == '\r' || ch == '\n') {
            if (len_ == 0) continue;
            echo("\r\n", 2);
            line_[len_] = 0;
            len_ = 0;
            run(line_, nowMs);
        } else if (ch == 0x08 || ch == 0x7F) {
            if (len_ > 0) {
                len_--;
                echo("\b \b", 3);
            }
        } else if (ch >= ' ' && len_ < sizeof line_ - 1) {
            line_[len_++] = ch;
            echo(&ch, 1);
        }
    }
}

}  // namespace

namespace console {

void begin() {
    Serial.begin(CONSOLE_BAUD);
    mutex_ = xSemaphoreCreateMutexStatic(&mutexBuffer_);
}

// 5 ms between looks at the receive buffer: 58 characters at 115200 baud, it holds 128.
void task(void *) {
    self_ = xTaskGetCurrentTaskHandle();
    for (;;) {
        tasks::checkIn(tasks::CONSOLE);
        poll(millis());
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

void serve(Owner owner) {
    const int o = (int)owner;
    if (!pending_[o]) return;
    __DMB();
    const Request &r = request_[o];
    r.fn(r.argv, r.argc, r.now, capture);
    __DMB();
    pending_[o] = false;
    xTaskNotifyGive(self_);
}

void eventf(const char *fmt, ...) {
    char buf[200];
    stamp(buf, sizeof buf);
    size_t n = strlen(buf);
    va_list ap;
    va_start(ap, fmt);
    const int m = vsnprintf(buf + n, sizeof buf - n - 2, fmt, ap);   // room for the line end
    va_end(ap);
    if (m > 0) n += (size_t)m < sizeof buf - n - 2 ? (size_t)m : sizeof buf - n - 3;
    buf[n++] = '\r';
    buf[n++] = '\n';
    emit(buf, n, OTHERS_WAIT);
}

void event(const char *msg) { eventf("%s", msg); }

void printf(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    vout(fmt, ap);
    va_end(ap);
}

// Called by the can task: never waits, drops the line if the UART buffer has no room.
void onFrame(const bxcan::Frame &f, bool tx) {
    const Trace t = trace_;
    if (t == Trace::OFF || (tx && t != Trace::ALL)) return;
    char buf[80];
    stamp(buf, sizeof buf);
    size_t n = strlen(buf);
    n += snprintf(buf + n, sizeof buf - n, "%s %03X [%u]", tx ? "TX" : "RX", f.id, f.len);
    for (uint8_t i = 0; i < f.len && n < sizeof buf - 4; i++) n += snprintf(buf + n, sizeof buf - n, " %02X", f.data[i]);
    n += snprintf(buf + n, sizeof buf - n, "\r\n");
    emit(buf, n, 0);
}

}  // namespace console

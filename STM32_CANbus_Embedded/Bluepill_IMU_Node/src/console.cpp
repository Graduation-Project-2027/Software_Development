#include "console.h"

#include <Arduino.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "app.h"
#include "config.h"
#include "imu_console.h"
#include "imu_hw.h"
#include "lights_console.h"

namespace {

enum class Trace : uint8_t { OFF, RX, ALL };

char line_[80];
uint8_t len_ = 0;
Trace trace_ = Trace::OFF;
uint32_t traceDrops_ = 0;

// Blocking write: replies and events. The UART always drains, so this never hangs.
void vout(const char *fmt, va_list ap) {
    char buf[200];
    const int n = vsnprintf(buf, sizeof buf, fmt, ap);
    if (n <= 0) return;
    Serial.write(buf, (size_t)n < sizeof buf ? (size_t)n : sizeof buf - 1);
}

void reply(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void reply(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    vout(fmt, ap);
    va_end(ap);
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
    if (!bxcan::started()) reply("  start failed: %s (retrying every %u ms)\r\n", bxcan::resultText(app::canResult), CAN_RETRY_MS);
    reply("  PCLK1 %lu MHz, prescaler %u, %u TQ (BS1 %u, BS2 %u, SJW %u), sample point %u.%u %%\r\n",
          (unsigned long)(bxcan::pclkHz() / 1000000), t.prescaler, t.tq, t.bs1, t.bs2, t.sjw, t.samplePermille / 10,
          t.samplePermille % 10);
    reply("  TEC %u, REC %u, last error: %s\r\n", s.tec, s.rec, bxcan::errorName(s.lastError));
    reply("  frames sent %lu, received %lu, dropped from stuck mailboxes %lu, receive overruns %lu\r\n",
          (unsigned long)st.tx, (unsigned long)st.rx, (unsigned long)st.aborted, (unsigned long)st.rxOverruns);

    if (!app::wheels.seen())
        reply("Hoverboard: no motion frames (0x%03X) yet. Gyro bias tracking waits for them\r\n",
              0x280 + HOVERBOARD_NODE_ID);
    else if (!app::wheels.fresh(now))
        reply("Hoverboard: last motion frame %lu ms ago. Gyro bias tracking paused\r\n",
              (unsigned long)app::wheels.sinceMs(now));
    else
        reply("Hoverboard: wheels %d / %d rpm (%s)\r\n", app::wheels.left(), app::wheels.right(),
              app::wheels.still(now) ? "still: gyro bias tracking on" : "moving");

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
    lightsConsole::help(reply);
    reply("  log off|rx|all      trace received (rx) or all CAN frames (lines are dropped if the port can't keep up)\r\n");
    reply("  version             firmware and build information\r\n");
    reply("  reboot              restart the node\r\n");
}

void run(char *cmd, uint32_t now) {
    char *argv[6];
    int argc = 0;
    for (char *tok = strtok(cmd, " \t"); tok && argc < 6; tok = strtok(nullptr, " \t")) argv[argc++] = tok;
    if (argc == 0) return;
    const char *c = argv[0];
    if (!strcmp(c, "help") || !strcmp(c, "?")) help();
    else if (!strcmp(c, "status")) printStatus(now);
    else if (!strcmp(c, "imu")) imuConsole::command(argv, argc, now, reply);
    else if (!strcmp(c, "lights")) lightsConsole::command(argv, argc, now, reply);
    else if (!strcmp(c, "log")) {
        const char *a = argc > 1 ? argv[1] : "";
        if (!strcmp(a, "rx")) trace_ = Trace::RX;
        else if (!strcmp(a, "all")) trace_ = Trace::ALL;
        else if (!strcmp(a, "off")) trace_ = Trace::OFF;
        else { reply("usage: log off|rx|all\r\n"); return; }
        traceDrops_ = 0;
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

}  // namespace

namespace console {

void begin() {
    Serial.begin(CONSOLE_BAUD);
}

void poll(uint32_t nowMs) {
    for (int n = 0; n < 32 && Serial.available() > 0; n++) {
        const char ch = (char)Serial.read();
        if (ch == '\r' || ch == '\n') {
            if (len_ == 0) continue;
            Serial.write("\r\n");
            line_[len_] = 0;
            len_ = 0;
            run(line_, nowMs);
        } else if (ch == 0x08 || ch == 0x7F) {
            if (len_ > 0) {
                len_--;
                Serial.write("\b \b");
            }
        } else if (ch >= ' ' && len_ < sizeof line_ - 1) {
            line_[len_++] = ch;
            Serial.write(ch);
        }
    }
}

void event(const char *msg) {
    char buf[200];
    stamp(buf, sizeof buf);
    const size_t n = strlen(buf);
    snprintf(buf + n, sizeof buf - n, "%s\r\n", msg);
    Serial.write(buf, strlen(buf));
}

void printf(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    vout(fmt, ap);
    va_end(ap);
}

void onFrame(const bxcan::Frame &f, bool tx) {
    if (trace_ == Trace::OFF || (tx && trace_ != Trace::ALL)) return;
    char buf[80];
    stamp(buf, sizeof buf);
    size_t n = strlen(buf);
    n += snprintf(buf + n, sizeof buf - n, "%s %03X [%u]", tx ? "TX" : "RX", f.id, f.len);
    for (uint8_t i = 0; i < f.len && n < sizeof buf - 4; i++) n += snprintf(buf + n, sizeof buf - n, " %02X", f.data[i]);
    n += snprintf(buf + n, sizeof buf - n, "\r\n");
    // Never let the trace slow the IMU loop down: drop the line if the UART buffer has no room.
    if ((size_t)Serial.availableForWrite() < n) {
        traceDrops_++;
        return;
    }
    Serial.write(buf, n);
}

}  // namespace console

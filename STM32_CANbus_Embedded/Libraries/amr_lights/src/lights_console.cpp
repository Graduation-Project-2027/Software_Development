#include "lights_console.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "config.h"
#include "lights.h"
#include "ws2812_hw.h"

#ifndef LIGHTS_ENABLED
#define LIGHTS_ENABLED 0
#endif

namespace {

using lights::Seen;

const char *age(const Seen &s, uint32_t now, char *buf, size_t n) {
    if (!s.seen) return "never";
    const uint32_t ms = now - s.at;
    if (ms < 10000) snprintf(buf, n, "%lu ms ago", (unsigned long)ms);
    else snprintf(buf, n, "%lu s ago", (unsigned long)(ms / 1000));
    return buf;
}

void printStatus(uint32_t now, lightsConsole::Reply reply) {
    const lights::Info &i = lights::info();
#if !LIGHTS_ENABLED
    reply("Lights disabled (LIGHTS_ENABLED 0 in config.h)\r\n");
    return;
#endif
    if (i.output) {
        const lights::SpiTiming &t = i.timing;
        reply("Lights: data on %s, %u pixels, SPI %lu kHz, %u SPI bits per bit (T0H %u ns, T1H %u ns, bit %u ns)\r\n",
              ws2812::pinName(), i.pixels, (unsigned long)(t.spiHz / 1000), t.subBits, t.t0hNs, t.t1hNs, t.bitNs);
    } else {
        reply("Lights: NO OUTPUT (no SPI clock gives WS2812 timing on this chip); effects still computed\r\n");
    }
    reply("  %s, brightness body %u system %u, ~%u mA, %lu frames, render max %lu us\r\n", i.enabled ? "on" : "OFF",
          i.body, i.system, i.milliamps, (unsigned long)i.frames, (unsigned long)i.renderMaxUs);

    const lights::Director &d = lights::director();
    const lights::Look &l = d.look();
    reply("Scene: %s (%s) for %lu s%s\r\n", lights::sceneName(l.scene), d.reason(),
          (unsigned long)((now - l.since) / 1000), d.forced() ? ", from the console ('lights auto' ends it)" : "");
    reply("  direction %s, turn %s, brake %s, speed %u/255\r\n", l.direction >= 0 ? "forward" : "reverse",
          l.turn > 0 ? "left" : (l.turn < 0 ? "right" : "none"), l.brake ? "on" : "off", l.speed);

    const lights::BusView &v = lights::view();
    char a[20];
    reply("Bus:\r\n");
    reply("  safety  %-12s active %u power %u button %u cause %u\r\n", age(v.safety.rx, now, a, sizeof a),
          v.safety.active, v.safety.power, v.safety.button, v.safety.cause);
    reply("  pi      %-12s mode %u buzzer %u phase %s flags 0x%02X health 0x%02X%s\r\n", age(v.pi.rx, now, a, sizeof a),
          v.pi.mode, v.pi.buzzer, lights::phaseName(v.pi.effectivePhase()), v.pi.flags, v.pi.health,
          v.pi.extended ? "" : " (2-byte frame: older Pi software)");
    reply("  wheels  %-12s %d / %d rpm\r\n", age(v.motion.rx, now, a, sizeof a), v.motion.rpmLeft, v.motion.rpmRight);
    reply("  board   %-12s battery %u.%02u V %u %%, errors %u/%u, flags 0x%02X\r\n", age(v.drive.rx, now, a, sizeof a),
          v.drive.batteryCentiV / 100, v.drive.batteryCentiV % 100, v.drive.batteryPercent, v.drive.errLeft,
          v.drive.errRight, v.drive.flags);
    reply("  lift    %-12s state %u position %d.%d mm\r\n", age(v.lift.rx, now, a, sizeof a), v.lift.state,
          v.lift.position / 10, abs(v.lift.position % 10));
    reply("  imu     %-12s status 0x%02X\r\n", age(v.imu.rx, now, a, sizeof a), v.imu.status);
    reply("System bar:\r\n");
    for (uint8_t s = 0; s < lights::SLOT_COUNT; s++) {
        const lights::Slot &sl = d.slot(s);
        reply("  %u %-8s %s %s\r\n", s, lights::slotName(s), lights::slotColorName(sl.color),
              sl.pattern == lights::PAT_OFF ? "" : lights::patternName(sl.pattern));
    }
}

uint32_t seconds(char **argv, int argc, int index, uint32_t fallback) {
    if (argc <= index) return fallback * 1000;
    const long s = atol(argv[index]);
    return (uint32_t)(s > 0 && s < 3600 ? s : (long)fallback) * 1000;
}

}  // namespace

namespace lightsConsole {

void help(Reply reply) {
    reply("  lights                     scene, bus inputs, system bar, output\r\n");
    reply("  lights test [s]            colour test on every pixel, then a rainbow\r\n");
    reply("  lights id [s]              one colour per bar, pixel 0 blinks (check order and ends)\r\n");
    reply("  lights show <scene> [s]    demo a scene ('lights list'); 'lights auto' ends it\r\n");
    reply("  lights on|off              lights on or dark\r\n");
    reply("  lights bright <b> [s]      brightness body / system bar, 0-255\r\n");
}

void command(char **argv, int argc, uint32_t now, Reply reply) {
    if (argc < 2) return printStatus(now, reply);
    const char *c = argv[1];
    if (!strcmp(c, "test")) {
        lights::show(lights::SCENE_TEST, now, seconds(argv, argc, 2, 10));
        reply("Colour test: red, green, blue, white, then a rainbow\r\n");
    } else if (!strcmp(c, "id")) {
        lights::show(lights::SCENE_IDENTIFY, now, seconds(argv, argc, 2, 30));
        reply("Front-left red, front-right green, rear-left blue, rear-right yellow, system white.\r\n");
        reply("Pixel 0 blinks: the inner end of a body bar, slot 0 (node) of the system bar.\r\n");
        reply("Wrong bar: change LIGHTS_CHAIN. Blinking at the outer end: add the bar to LIGHTS_OUTER_FIRST.\r\n");
    } else if (!strcmp(c, "show")) {
        lights::Scene s;
        if (argc < 3 || !lights::sceneFromName(argv[2], s)) {
            reply("Usage: lights show <scene> [s]. Scenes:");
            for (uint8_t i = 0; i < lights::SCENE_COUNT; i++) reply(" %s", lights::sceneName(i));
            reply("\r\n");
            return;
        }
        lights::show(s, now, seconds(argv, argc, 3, 10));
        reply("Showing %s\r\n", lights::sceneName(s));
    } else if (!strcmp(c, "list")) {
        for (uint8_t i = 0; i < lights::SCENE_COUNT; i++) reply("%s ", lights::sceneName(i));
        reply("\r\n");
    } else if (!strcmp(c, "auto")) {
        lights::automatic();
        reply("Lights follow the robot again\r\n");
    } else if (!strcmp(c, "on") || !strcmp(c, "off")) {
        lights::setOn(c[1] == 'n');
        reply("Lights %s\r\n", c[1] == 'n' ? "on" : "off");
    } else if (!strcmp(c, "bright") && argc >= 3) {
        const int body = atoi(argv[2]);
        const int sys = argc >= 4 ? atoi(argv[3]) : lights::info().system;
        if (body < 0 || body > 255 || sys < 0 || sys > 255) {
            reply("Brightness is 0-255\r\n");
            return;
        }
        lights::setBrightness((uint8_t)body, (uint8_t)sys);
        reply("Brightness body %d, system %d (config.h: LIGHTS_BRIGHTNESS, LIGHTS_SYSTEM_BRIGHTNESS)\r\n", body, sys);
    } else {
        help(reply);
    }
}

}  // namespace lightsConsole

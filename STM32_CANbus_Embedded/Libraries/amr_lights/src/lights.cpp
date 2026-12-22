#include "lights.h"

#include "config.h"
#include "ws2812_hw.h"

#if defined(__ZEPHYR__)
#include "zephyr_time.h"
#define LIGHTS_MICROS() micros()
#elif defined(STM32F1xx) || defined(STM32F4xx)
#include <Arduino.h>
#define LIGHTS_MICROS() micros()
#else
#define LIGHTS_MICROS() 0u
#endif

// ---------------------------------------------------------------- defaults (override in include/config.h)
#ifndef LIGHTS_ENABLED
#define LIGHTS_ENABLED 0
#endif
#ifndef LIGHTS_PIXELS_PER_BAR
#define LIGHTS_PIXELS_PER_BAR 8
#endif
#ifndef LIGHTS_CHAIN
#define LIGHTS_CHAIN {lights::SYSTEM, lights::FRONT_LEFT, lights::FRONT_RIGHT, lights::REAR_RIGHT, lights::REAR_LEFT}
#endif
#ifndef LIGHTS_OUTER_FIRST
#define LIGHTS_OUTER_FIRST ((1 << lights::FRONT_LEFT) | (1 << lights::REAR_RIGHT))
#endif
#ifndef LIGHTS_COLOR_ORDER
#define LIGHTS_COLOR_ORDER lights::ORDER_GRB
#endif
#ifndef LIGHTS_BRIGHTNESS
#define LIGHTS_BRIGHTNESS 160
#endif
#ifndef LIGHTS_SYSTEM_BRIGHTNESS
#define LIGHTS_SYSTEM_BRIGHTNESS 60
#endif
#ifndef LIGHTS_MAX_MA
#define LIGHTS_MAX_MA 1500
#endif
#ifndef LIGHTS_FRAME_MS
#define LIGHTS_FRAME_MS 20
#endif
#ifndef LIGHTS_FAST_RPM
#define LIGHTS_FAST_RPM 120
#endif
#ifndef LIGHTS_BATTERY_LOW_PERCENT
#define LIGHTS_BATTERY_LOW_PERCENT 20
#endif
#ifndef LIGHTS_BATTERY_CRITICAL_PERCENT
#define LIGHTS_BATTERY_CRITICAL_PERCENT 10
#endif

namespace lights {

namespace {

constexpr uint8_t CHAIN[] = LIGHTS_CHAIN;
constexpr uint8_t BARS = sizeof CHAIN;
constexpr uint8_t PPB = LIGHTS_PIXELS_PER_BAR;
constexpr uint16_t PIXELS = BARS * PPB;
static_assert(BARS >= 1 && BARS <= BAR_COUNT, "LIGHTS_CHAIN: 1 to 5 bars");
static_assert(PPB >= 4 && PPB <= MAX_BAR_PIXELS, "LIGHTS_PIXELS_PER_BAR: 4 to 16");
// Worst case 5 SPI bits per WS2812 bit, 4 MHz reset time (300 us).
constexpr uint16_t SPI_BYTES = 1 + (PIXELS * 24 * 5 + 7) / 8 + 160;

BusView view_({HOVERBOARD_NODE_ID});
Director director_({
    500,    // safetyTimeoutMs: SAFETY_STATUS comes at 10 Hz
    1000,   // piTimeoutMs: BODY_CMD at 5 Hz
    500,    // driveTimeoutMs: HB_STATUS
    300,    // motionTimeoutMs: HB_MOTION
    500,    // liftTimeoutMs: LIFT_STATUS at 10 Hz
    500,    // imuTimeoutMs
    5000,   // graceMs: everything else is still booting
    1500,   // bootMs
    1500,   // releasedMs
    3,      // stillRpm
    8,      // turnOnRpm
    4,      // turnOffRpm
    400,    // turnHoldMs
    4,      // brakeDropRpm per 100 ms
    600,    // brakeHoldMs
    LIGHTS_FAST_RPM,
    LIGHTS_BATTERY_LOW_PERCENT,
    LIGHTS_BATTERY_CRITICAL_PERCENT,
});
Canvas canvas_;
CanHealth can_;
Info info_;
Rgb chain_[PIXELS];
uint8_t spi_[SPI_BYTES];
uint32_t lastFrame_ = 0;
bool on_ = LIGHTS_ENABLED != 0;

Layout layout() {
    Layout l = {};
    l.count = BARS;
    for (uint8_t i = 0; i < BARS; i++) l.bars[i] = CHAIN[i];
    l.outerFirstMask = (uint8_t)(LIGHTS_OUTER_FIRST);
    l.pixelsPerBar = PPB;
    l.order = LIGHTS_COLOR_ORDER;
    return l;
}

}  // namespace

void begin(uint32_t now) {
    canvas_.n = PPB;
    canvas_.clear();
    director_.begin(now);
    info_.pixels = PIXELS;
    info_.body = LIGHTS_BRIGHTNESS;
    info_.system = LIGHTS_SYSTEM_BRIGHTNESS;
    info_.enabled = on_;
#if LIGHTS_ENABLED
    info_.output = ws2812::begin(info_.timing);
#endif
    lastFrame_ = now - LIGHTS_FRAME_MS;
}

void onFrame(uint16_t id, const uint8_t *data, uint8_t len, uint32_t now, bool received) {
#if LIGHTS_ENABLED
    view_.onFrame(id, data, len, now, received);
#else
    (void)id, (void)data, (void)len, (void)now, (void)received;
#endif
}

void setCan(const CanHealth &health) { can_ = health; }

void update(uint32_t now) {
#if LIGHTS_ENABLED
    if (now - lastFrame_ < LIGHTS_FRAME_MS) return;
    if (info_.output && ws2812::busy()) return;
    lastFrame_ = now;

    const uint32_t t0 = LIGHTS_MICROS();
    director_.update(now, view_, can_);
    canvas_.clear();
    if (on_) {
        renderSystem(&director_.slot(0), now, canvas_);
        renderBody(director_.look(), now, canvas_);
    }
    const Levels levels = {info_.body, info_.system, LIGHTS_MAX_MA};
    const size_t n = compose(canvas_, layout(), levels, chain_, PIXELS, &info_.milliamps);
    if (info_.output) {
        const size_t len = encode(chain_, n, LIGHTS_COLOR_ORDER, info_.timing, spi_, sizeof spi_);
        if (len) ws2812::start(spi_, (uint16_t)len);
    }
    const uint32_t us = LIGHTS_MICROS() - t0;
    if (us > info_.renderMaxUs) info_.renderMaxUs = us;
    info_.frames++;
#else
    (void)now;
#endif
}

void show(Scene scene, uint32_t now, uint32_t durationMs) { director_.force(scene, now, durationMs); }

void automatic() { director_.release(); }

void setOn(bool on) {
    on_ = on;
    info_.enabled = on && LIGHTS_ENABLED;
}

void setBrightness(uint8_t body, uint8_t system) {
    info_.body = body;
    info_.system = system;
}

const Info &info() { return info_; }
const BusView &view() { return view_; }
const Director &director() { return director_; }
const Canvas &canvas() { return canvas_; }

}  // namespace lights

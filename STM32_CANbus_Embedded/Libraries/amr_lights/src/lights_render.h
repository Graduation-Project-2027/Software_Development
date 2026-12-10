/*
 * Effects: turns a Look (body scene) and the system-bar slots into pixel colours. No hardware access.
 *
 * Bars: four on the body (front left, front right, rear left, rear right) and one system bar.
 * On a body bar, pixel 0 is the inner end (towards the robot's centre line) and the last pixel the
 * outer corner, whatever way the strip is wired (lights_output.h flips it). On the system bar, pixel i
 * is slot i (lights_model.h, SlotIndex).
 *
 * Colours here are "perceived" levels (0..255); lights_output.h applies brightness, gamma and the
 * current limit.
 */
#pragma once

#include <stdint.h>

#include "lights_model.h"

namespace lights {

struct Rgb {
    uint8_t r, g, b;
    bool operator==(const Rgb &o) const { return r == o.r && g == o.g && b == o.b; }
    bool operator!=(const Rgb &o) const { return !(*this == o); }
};

enum Bar : uint8_t { FRONT_LEFT, FRONT_RIGHT, REAR_LEFT, REAR_RIGHT, SYSTEM, BAR_COUNT };
constexpr uint8_t MAX_BAR_PIXELS = 16;

const char *barName(uint8_t b);
inline bool isLeft(uint8_t b) { return b == FRONT_LEFT || b == REAR_LEFT; }
inline bool isFront(uint8_t b) { return b == FRONT_LEFT || b == FRONT_RIGHT; }

struct Canvas {
    uint8_t n = 8;   // pixels per bar
    Rgb px[BAR_COUNT][MAX_BAR_PIXELS];
    void clear();
    void fill(uint8_t bar, Rgb c);
};

namespace color {
constexpr Rgb BLACK      = {0, 0, 0};
constexpr Rgb WHITE      = {255, 255, 255};
constexpr Rgb HEADLIGHT  = {255, 225, 180};   // warm white
constexpr Rgb RED        = {255, 0, 0};
constexpr Rgb AMBER      = {255, 100, 0};
constexpr Rgb YELLOW     = {255, 190, 0};
constexpr Rgb GREEN      = {0, 255, 30};
constexpr Rgb TEAL       = {0, 255, 150};
constexpr Rgb CYAN       = {0, 190, 255};
constexpr Rgb BLUE       = {0, 50, 255};
constexpr Rgb PURPLE     = {150, 0, 255};
constexpr Rgb MAGENTA    = {255, 0, 170};
}  // namespace color

Rgb scale(Rgb c, uint8_t level);              // level 255 = unchanged
Rgb mix(Rgb a, Rgb b, uint8_t t);             // t 0 = a, 255 = b
Rgb wheel(uint8_t hue);                       // rainbow
uint8_t wave(uint32_t now, uint32_t periodMs);   // smooth 0 -> 255 -> 0 over one period
Rgb slotRgb(uint8_t c);
uint8_t patternLevel(uint8_t pattern, uint32_t now);

// The four body bars as one ring, clockwise seen from above (front at the top): front-left outer
// corner first. Used by the lift beacon.
void ringPixel(uint8_t n, uint16_t k, uint8_t &bar, uint8_t &pixel);

void renderSystem(const Slot *slots, uint32_t now, Canvas &c);
void renderBody(const Look &look, uint32_t now, Canvas &c);   // may also take over the system bar (BOOT, TEST, IDENTIFY)

}  // namespace lights

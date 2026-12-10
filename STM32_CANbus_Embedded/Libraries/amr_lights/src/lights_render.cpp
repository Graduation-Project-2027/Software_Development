#include "lights_render.h"

namespace lights {

namespace {

constexpr uint8_t BODY_BARS[] = {FRONT_LEFT, FRONT_RIGHT, REAR_LEFT, REAR_RIGHT};

void set(Canvas &c, uint8_t bar, uint8_t i, Rgb v) {
    if (i < c.n) c.px[bar][i] = v;
}

// Lights `count` pixels from the inner end of every body bar (count may exceed n).
void wipe(Canvas &c, uint32_t t, uint32_t wipeMs, uint32_t holdMs, uint32_t fadeMs, Rgb colour) {
    uint32_t lit = c.n;
    uint8_t level = 255;
    if (t < wipeMs) lit = t * c.n / wipeMs + 1;
    else if (t >= wipeMs + holdMs) {
        const uint32_t f = t - wipeMs - holdMs;
        level = f >= fadeMs ? 0 : (uint8_t)(255 - f * 255 / fadeMs);
    }
    for (uint8_t bar : BODY_BARS)
        for (uint8_t i = 0; i < c.n && i < lit; i++) c.px[bar][i] = scale(colour, level);
}

// Inner pixel of each body bar: what the robot carries or needs.
void applyTag(const Look &look, uint32_t now, Canvas &c, bool showReady) {
    Rgb tag;
    switch (look.tag) {
        case TAG_CARRYING:         tag = color::BLUE; break;
        case TAG_MANUAL:           tag = color::PURPLE; break;
        case TAG_HOLD:             tag = (now % 1000) < 500 ? color::WHITE : color::BLACK; break;
        case TAG_BATTERY_LOW:      tag = (now % 1000) < 500 ? color::AMBER : color::BLACK; break;
        case TAG_BATTERY_CRITICAL: tag = (now % 250) < 125 ? color::RED : color::BLACK; break;
        case TAG_READY:
            if (!showReady) return;
            tag = scale(color::GREEN, (uint8_t)(50 + wave(now, 3000) * 205 / 255));
            break;
        default: return;
    }
    for (uint8_t bar : BODY_BARS) c.px[bar][0] = tag;
}

// Parked: dim white at the front, dim red at the back, so the robot's ends are always visible.
void parkingLights(Canvas &c) {
    for (uint8_t bar : BODY_BARS) c.fill(bar, isFront(bar) ? scale(color::HEADLIGHT, 60) : scale(color::RED, 60));
}

// Sequential amber turn signal on the outer half of the bars on one side.
void turnSignal(const Look &look, uint32_t now, Canvas &c) {
    if (look.turn == 0) return;
    const uint8_t half = c.n / 2, first = c.n - half;
    const uint32_t t = now % 800;
    const uint32_t lit = t < 500 ? t * half / 300 + 1 : 0;   // fills outwards in 300 ms, dark from 500 ms
    for (uint8_t bar : BODY_BARS) {
        if (isLeft(bar) != (look.turn > 0)) continue;
        for (uint8_t k = 0; k < half; k++) c.px[bar][first + k] = k < lit ? color::AMBER : color::BLACK;
    }
}

// The end the robot drives towards shows white, the other end red. Reversing swaps them, so the
// light always tells people which way it is going.
void driving(const Look &look, uint32_t now, Canvas &c, bool docking) {
    const bool frontLeads = look.direction >= 0;
    for (uint8_t bar : BODY_BARS) {
        if (isFront(bar) == frontLeads) {
            if (docking) {
                // Dim white with a cyan scanner: slow and precise.
                c.fill(bar, scale(color::HEADLIGHT, 50));
                const uint32_t span = c.n > 1 ? c.n - 1 : 1, t = now % 1200;
                const uint32_t pos = t < 600 ? t * span / 600 : (1200 - t) * span / 600;
                set(c, bar, (uint8_t)pos, color::CYAN);
                if (pos > 0) set(c, bar, (uint8_t)(pos - 1), scale(color::CYAN, 90));
                if (pos + 1 < c.n) set(c, bar, (uint8_t)(pos + 1), scale(color::CYAN, 90));
            } else {
                c.fill(bar, scale(color::HEADLIGHT, (uint8_t)(150 + look.speed * 105 / 255)));
            }
        } else {
            // Trailing end: tail light, full red while braking or stopped.
            c.fill(bar, look.brake ? color::RED : scale(color::RED, 80));
        }
    }
    turnSignal(look, now, c);
    applyTag(look, now, c, false);
}

}  // namespace

const char *barName(uint8_t b) {
    static const char *const names[BAR_COUNT] = {"front-left", "front-right", "rear-left", "rear-right", "system"};
    return b < BAR_COUNT ? names[b] : "?";
}

void Canvas::clear() {
    for (uint8_t b = 0; b < BAR_COUNT; b++)
        for (uint8_t i = 0; i < MAX_BAR_PIXELS; i++) px[b][i] = color::BLACK;
}

void Canvas::fill(uint8_t bar, Rgb c) {
    for (uint8_t i = 0; i < n; i++) px[bar][i] = c;
}

Rgb scale(Rgb c, uint8_t level) {
    return {(uint8_t)(c.r * level / 255), (uint8_t)(c.g * level / 255), (uint8_t)(c.b * level / 255)};
}

Rgb mix(Rgb a, Rgb b, uint8_t t) {
    return {(uint8_t)((a.r * (255 - t) + b.r * t) / 255), (uint8_t)((a.g * (255 - t) + b.g * t) / 255),
            (uint8_t)((a.b * (255 - t) + b.b * t) / 255)};
}

Rgb wheel(uint8_t h) {
    if (h < 85) return {(uint8_t)(255 - h * 3), (uint8_t)(h * 3), 0};
    if (h < 170) {
        h -= 85;
        return {0, (uint8_t)(255 - h * 3), (uint8_t)(h * 3)};
    }
    h -= 170;
    return {(uint8_t)(h * 3), 0, (uint8_t)(255 - h * 3)};
}

uint8_t wave(uint32_t now, uint32_t periodMs) {
    if (periodMs == 0) return 255;
    const uint32_t p = (now % periodMs) * 512 / periodMs;    // 0..511
    const uint32_t tri = p < 256 ? p : 511 - p;              // 0..255..0
    // smoothstep: 3x^2 - 2x^3, so the ends ease in and out like breathing
    return (uint8_t)(tri * tri * (765 - 2 * tri) / (255 * 255));
}

Rgb slotRgb(uint8_t c) {
    switch (c) {
        case C_GREEN:   return color::GREEN;
        case C_AMBER:   return color::AMBER;
        case C_RED:     return color::RED;
        case C_BLUE:    return color::BLUE;
        case C_CYAN:    return color::CYAN;
        case C_MAGENTA: return color::MAGENTA;
        case C_WHITE:   return color::WHITE;
        case C_TEAL:    return color::TEAL;
        case C_YELLOW:  return color::YELLOW;
        default:        return color::BLACK;
    }
}

uint8_t patternLevel(uint8_t pattern, uint32_t now) {
    switch (pattern) {
        case PAT_STEADY:     return 255;
        case PAT_BLINK_SLOW: return (now % 1000) < 500 ? 255 : 0;
        case PAT_BLINK_FAST: return (now % 250) < 125 ? 255 : 0;
        case PAT_BREATHE:    return (uint8_t)(30 + wave(now, 2000) * 225 / 255);
        case PAT_FLASH:      return (now % 1000) < 80 ? 255 : 50;
        default:             return 0;
    }
}

void ringPixel(uint8_t n, uint16_t k, uint8_t &bar, uint8_t &pixel) {
    k %= (uint16_t)(4 * n);
    const uint8_t seg = (uint8_t)(k / n), i = (uint8_t)(k % n);
    switch (seg) {
        case 0:  bar = FRONT_LEFT;  pixel = (uint8_t)(n - 1 - i); break;   // left corner -> centre
        case 1:  bar = FRONT_RIGHT; pixel = i; break;                      // centre -> right corner
        case 2:  bar = REAR_RIGHT;  pixel = (uint8_t)(n - 1 - i); break;   // right corner -> centre
        default: bar = REAR_LEFT;   pixel = i; break;                      // centre -> left corner
    }
}

void renderSystem(const Slot *slots, uint32_t now, Canvas &c) {
    c.fill(SYSTEM, color::BLACK);
    for (uint8_t i = 0; i < SLOT_COUNT && i < c.n; i++)
        c.px[SYSTEM][i] = scale(slotRgb(slots[i].color), patternLevel(slots[i].pattern, now));
}

void renderBody(const Look &look, uint32_t now, Canvas &c) {
    const uint32_t t = now - look.since;
    for (uint8_t bar : BODY_BARS) c.fill(bar, color::BLACK);

    switch (look.scene) {
        case SCENE_OFF:
            c.fill(SYSTEM, color::BLACK);
            break;

        case SCENE_BOOT:
            wipe(c, t, 700, 300, 500, color::WHITE);
            for (uint8_t i = 0; i < c.n; i++) c.px[SYSTEM][i] = c.px[FRONT_LEFT][i];
            break;

        case SCENE_TEST:
            // Red, green, blue, white on every pixel (a dead colour is a bad pixel or a bad joint), then a rainbow.
            if (t < 2400) {
                static const Rgb steps[] = {color::RED, color::GREEN, color::BLUE, color::WHITE};
                for (uint8_t b = 0; b < BAR_COUNT; b++) c.fill(b, steps[t / 600]);
            } else {
                for (uint8_t b = 0; b < BAR_COUNT; b++)
                    for (uint8_t i = 0; i < c.n; i++) c.px[b][i] = wheel((uint8_t)(i * 256 / c.n + b * 50 + now / 8));
            }
            break;

        case SCENE_IDENTIFY: {
            // One colour per bar, pixel 0 blinking white: shows where each bar sits in the chain and which end is inner.
            static const Rgb ids[BAR_COUNT] = {color::RED, color::GREEN, color::BLUE, color::YELLOW, color::WHITE};
            for (uint8_t b = 0; b < BAR_COUNT; b++) {
                c.fill(b, scale(ids[b], 70));
                c.px[b][0] = (now % 500) < 250 ? color::WHITE : color::BLACK;
            }
            break;
        }

        case SCENE_ESTOP:
            if (t < 1000) {
                // Attention: 10 Hz strobe for the first second.
                const Rgb v = (t % 100) < 50 ? color::RED : color::BLACK;
                for (uint8_t bar : BODY_BARS) c.fill(bar, v);
            } else {
                // Then a double flash, left side and right side taking turns, over dim red.
                const uint32_t p = now % 1000;
                const bool leftOn = p < 70 || (p >= 140 && p < 210);
                const bool rightOn = (p >= 500 && p < 570) || (p >= 640 && p < 710);
                for (uint8_t bar : BODY_BARS)
                    c.fill(bar, (isLeft(bar) ? leftOn : rightOn) ? color::RED : scale(color::RED, 50));
            }
            break;

        case SCENE_SAFETY_LOST: {
            const bool phase = (now / 500) % 2;
            for (uint8_t bar : BODY_BARS) c.fill(bar, scale(isLeft(bar) == phase ? color::RED : color::AMBER, 180));
            break;
        }

        case SCENE_FAULT:
            for (uint8_t bar : BODY_BARS) c.fill(bar, scale(color::RED, (uint8_t)(70 + wave(now, 2000) * 185 / 255)));
            break;

        case SCENE_LIFTING:
        case SCENE_LOWERING: {
            // Amber beacon going round the robot: clockwise while lifting, anticlockwise while lowering.
            for (uint8_t bar : BODY_BARS) c.fill(bar, scale(color::AMBER, 25));
            const uint16_t ring = (uint16_t)(4 * c.n);
            const uint16_t head = (uint16_t)((now % 1200) * ring / 1200);
            const uint8_t tail = c.n > 4 ? 5 : 3;
            for (uint8_t j = 0; j < tail; j++) {
                uint16_t k = (uint16_t)((head + ring - j) % ring);
                if (look.scene == SCENE_LOWERING) k = (uint16_t)(ring - 1 - k);
                uint8_t bar, pixel;
                ringPixel(c.n, k, bar, pixel);
                c.px[bar][pixel] = scale(color::AMBER, (uint8_t)(255 - j * 200 / tail));
            }
            applyTag(look, now, c, false);
            break;
        }

        case SCENE_RELEASED:
            wipe(c, t, 500, 500, 500, color::GREEN);
            break;

        case SCENE_PAUSED:
            for (uint8_t bar : BODY_BARS) c.fill(bar, scale(color::AMBER, (uint8_t)(40 + wave(now, 2400) * 170 / 255)));
            applyTag(look, now, c, false);
            break;

        case SCENE_DOCKING:
            driving(look, now, c, true);
            break;

        case SCENE_DRIVING:
            driving(look, now, c, false);
            break;

        case SCENE_DONE: {
            // Green chase running outwards.
            const uint32_t step = now / 70;
            for (uint8_t bar : BODY_BARS)
                for (uint8_t i = 0; i < c.n; i++)
                    c.px[bar][i] = (step + c.n - i) % c.n < 3 ? color::GREEN : scale(color::GREEN, 25);
            break;
        }

        case SCENE_NO_PI: {
            parkingLights(c);
            const Rgb waiting = scale(color::BLUE, (uint8_t)(40 + wave(now, 3000) * 215 / 255));
            for (uint8_t bar : BODY_BARS) c.px[bar][0] = waiting;
            if (look.tag == TAG_BATTERY_CRITICAL || look.tag == TAG_BATTERY_LOW) applyTag(look, now, c, false);
            break;
        }

        case SCENE_IDLE:
        default:
            parkingLights(c);
            applyTag(look, now, c, true);
            break;
    }
}

}  // namespace lights

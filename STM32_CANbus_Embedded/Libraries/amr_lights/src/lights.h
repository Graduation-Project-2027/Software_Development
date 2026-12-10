/*
 * NeoPixel lights of the robot: four 8-pixel bars on the body (two at the front, two at the back) and
 * one system bar, chained on one data pin. Any node can drive them: it passes every CAN frame it
 * receives or sends, and its own CAN controller state; the rest is in this library.
 *
 *   setup():  lights::begin(millis());
 *   on rx:    lights::onFrame(id, data, len, now, true);
 *   on tx:    lights::onFrame(id, data, len, now, false);
 *   loop():   lights::setCan(health); lights::update(now);
 *
 * Settings come from the project's include/config.h (LIGHTS_*, HOVERBOARD_NODE_ID); see the README.
 * With LIGHTS_ENABLED 0 every call does nothing.
 */
#pragma once

#include <stdint.h>

#include "lights_model.h"
#include "lights_output.h"
#include "lights_render.h"

namespace lights {

struct Info {
    bool enabled = false;   // LIGHTS_ENABLED and not switched off from the console
    bool output = false;    // SPI + DMA running
    uint16_t pixels = 0;
    uint16_t milliamps = 0; // estimate for the last frame
    uint32_t frames = 0;
    uint32_t renderMaxUs = 0;
    uint8_t body = 0, system = 0;
    SpiTiming timing;
};

void begin(uint32_t now);
void onFrame(uint16_t id, const uint8_t *data, uint8_t len, uint32_t now, bool received);
void setCan(const CanHealth &health);
void update(uint32_t now);

void show(Scene scene, uint32_t now, uint32_t durationMs);   // console: test, identify or a demo
void automatic();                                            // back to the robot's state
void setOn(bool on);
void setBrightness(uint8_t body, uint8_t system);

const Info &info();
const BusView &view();
const Director &director();
const Canvas &canvas();

}  // namespace lights

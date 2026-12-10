/*
 * From canvas to the bytes the SPI sends (no hardware access).
 *
 * The bars are chained on one data line in any order, each wired from either end (Layout). Colours get
 * the brightness setting, then gamma, then a cap on the estimated supply current. Each WS2812 bit is
 * sent as a few SPI bits: "0" a short high pulse, "1" a long one, timed for whatever SPI clock the
 * MCU can make (chooseTiming).
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "lights_render.h"

namespace lights {

enum ColorOrder : uint8_t { ORDER_GRB = 0, ORDER_RGB = 1 };   // WS2812B and SK6812: GRB

struct Layout {
    uint8_t count;              // bars on the chain
    uint8_t bars[BAR_COUNT];    // chain order, from the MCU outwards
    uint8_t outerFirstMask;     // bit (1 << bar): strip input at the bar's outer end (body) / slot 7 end (system)
    uint8_t pixelsPerBar;
    ColorOrder order;
};

struct Levels {
    uint8_t body;               // brightness of the body bars, 0..255
    uint8_t system;             // brightness of the system bar
    uint16_t maxMilliamps;      // estimated strip current cap (0 = no cap)
};

uint8_t gamma8(uint8_t v);

// Chain colours ready to send, after brightness, gamma and the current cap. Returns the pixel count.
size_t compose(const Canvas &c, const Layout &layout, const Levels &levels, Rgb *out, size_t cap,
               uint16_t *estimatedMilliamps);

uint16_t estimateMilliamps(const Rgb *px, size_t n);   // 20 mA per colour channel at full, 1 mA idle per pixel

struct SpiTiming {
    uint32_t spiHz = 0;
    uint8_t prescalerBits = 0;  // SPI CR1 BR field: clock = pclk / 2^(BR + 1)
    uint8_t subBits = 0;        // SPI bits per WS2812 bit
    uint8_t high0 = 0, high1 = 0;
    uint16_t resetBytes = 0;    // low time after the data (> 300 us)
    uint16_t t0hNs = 0, t1hNs = 0, bitNs = 0;
};

// Picks the fastest SPI clock up to 4 MHz that gives WS2812 timing inside the datasheet limits.
bool chooseTiming(uint32_t pclkHz, SpiTiming &t);

size_t encodedSize(size_t pixels, const SpiTiming &t);   // one lead byte + data + reset
size_t encode(const Rgb *px, size_t n, ColorOrder order, const SpiTiming &t, uint8_t *out, size_t cap);

}  // namespace lights

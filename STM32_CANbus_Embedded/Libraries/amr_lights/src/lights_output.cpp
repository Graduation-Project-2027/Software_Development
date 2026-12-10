#include "lights_output.h"

#include <string.h>

namespace lights {

uint8_t gamma8(uint8_t v) {
    // About gamma 2.2 (0.8 v^2 + 0.2 v^3), without a table or floating point. Never rounds a lit
    // pixel down to dark.
    if (v == 0) return 0;
    const uint32_t v2 = (uint32_t)v * v / 255, v3 = v2 * v / 255;
    const uint32_t g = (4 * v2 + v3) / 5;
    return (uint8_t)(g ? g : 1);
}

uint16_t estimateMilliamps(const Rgb *px, size_t n) {
    uint32_t sum = 0;
    for (size_t i = 0; i < n; i++) sum += (uint32_t)px[i].r + px[i].g + px[i].b;
    const uint32_t ma = sum * 20 / 255 + n;
    return (uint16_t)(ma > 65535 ? 65535 : ma);
}

size_t compose(const Canvas &c, const Layout &layout, const Levels &levels, Rgb *out, size_t cap,
               uint16_t *estimatedMilliamps) {
    size_t k = 0;
    const uint8_t n = layout.pixelsPerBar < c.n ? layout.pixelsPerBar : c.n;
    for (uint8_t i = 0; i < layout.count && i < BAR_COUNT; i++) {
        const uint8_t bar = layout.bars[i];
        if (bar >= BAR_COUNT) continue;
        const bool flip = layout.outerFirstMask & (1u << bar);
        const uint8_t level = bar == SYSTEM ? levels.system : levels.body;
        for (uint8_t p = 0; p < n && k < cap; p++) {
            const Rgb v = scale(c.px[bar][flip ? n - 1 - p : p], level);
            out[k++] = {gamma8(v.r), gamma8(v.g), gamma8(v.b)};
        }
    }
    uint16_t ma = estimateMilliamps(out, k);
    if (levels.maxMilliamps && ma > levels.maxMilliamps) {
        // Scale everything down by the same share so colours stay the same.
        const uint32_t idle = k, budget = levels.maxMilliamps > idle ? levels.maxMilliamps - idle : 0;
        const uint32_t used = ma - idle;
        const uint32_t f = used ? budget * 256 / used : 256;
        for (size_t i = 0; i < k; i++)
            out[i] = {(uint8_t)(out[i].r * f / 256), (uint8_t)(out[i].g * f / 256), (uint8_t)(out[i].b * f / 256)};
        ma = estimateMilliamps(out, k);
    }
    if (estimatedMilliamps) *estimatedMilliamps = ma;
    return k;
}

bool chooseTiming(uint32_t pclkHz, SpiTiming &t) {
    // WS2812B: T0H 0.4 us, T1H 0.8 us (+-150 ns), bit 1.25 us (+-600 ns). The limits below are a bit
    // tighter than that, and also fit the SK6812 and the older WS2812.
    for (uint8_t br = 0; br < 8; br++) {
        const uint32_t hz = pclkHz >> (br + 1);
        if (hz > 4000000) continue;
        if (hz < 1500000) return false;
        const uint32_t subNs = 1000000000u / hz;
        for (uint8_t n = 3; n <= 5; n++) {
            const uint32_t bitNs = n * subNs;
            if (bitNs < 900 || bitNs > 1700) continue;
            uint8_t h0 = (uint8_t)((350 + subNs / 2) / subNs);
            if (h0 == 0) h0 = 1;
            uint8_t h1 = (uint8_t)((750 + subNs / 2) / subNs);
            if (h1 >= n) h1 = n - 1;
            const uint32_t t0h = h0 * subNs, t1h = h1 * subNs;
            if (t0h < 200 || t0h > 500 || t1h < 580 || t1h > 1000 || h1 <= h0) continue;
            t.spiHz = hz;
            t.prescalerBits = br;
            t.subBits = n;
            t.high0 = h0;
            t.high1 = h1;
            t.resetBytes = (uint16_t)((uint64_t)hz * 300 / 1000000 / 8 + 2);
            t.t0hNs = (uint16_t)t0h;
            t.t1hNs = (uint16_t)t1h;
            t.bitNs = (uint16_t)bitNs;
            return true;
        }
    }
    return false;
}

size_t encodedSize(size_t pixels, const SpiTiming &t) {
    return 1 + (pixels * 24 * t.subBits + 7) / 8 + t.resetBytes;
}

size_t encode(const Rgb *px, size_t n, ColorOrder order, const SpiTiming &t, uint8_t *out, size_t cap) {
    const size_t total = encodedSize(n, t);
    if (total > cap || t.subBits == 0) return 0;
    memset(out, 0, total);
    size_t bit = 8;   // out[0] stays low: a clean start
    auto put = [&](uint8_t value) {
        for (int b = 7; b >= 0; b--) {
            const uint8_t high = (value >> b) & 1 ? t.high1 : t.high0;
            for (uint8_t s = 0; s < t.subBits; s++, bit++)
                if (s < high) out[bit >> 3] |= (uint8_t)(0x80 >> (bit & 7));
        }
    };
    for (size_t i = 0; i < n; i++) {
        if (order == ORDER_GRB) {
            put(px[i].g);
            put(px[i].r);
        } else {
            put(px[i].r);
            put(px[i].g);
        }
        put(px[i].b);
    }
    return total;
}

}  // namespace lights

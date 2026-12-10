#include "node_logic.h"

namespace node {

bool bitTiming(uint32_t pclkHz, uint32_t bitrate, BitTiming &t) {
    if (bitrate == 0) return false;
    for (uint8_t tq = 16; tq >= 8; tq--) {
        const uint32_t perBit = bitrate * tq;
        if (pclkHz % perBit != 0) continue;
        const uint32_t prescaler = pclkHz / perBit;
        if (prescaler < 1 || prescaler > 1024) continue;
        uint8_t bs2 = (uint8_t)((tq + 2) / 4);   // 25 % of the bit after the sample point, rounded
        if (bs2 < 1) bs2 = 1;
        if (bs2 > 8) bs2 = 8;
        const uint8_t bs1 = (uint8_t)(tq - 1 - bs2);
        if (bs1 < 1 || bs1 > 16) continue;
        t.prescaler = (uint16_t)prescaler;
        t.tq = tq;
        t.bs1 = bs1;
        t.bs2 = bs2;
        t.sjw = bs2 < 4 ? bs2 : 4;
        t.samplePermille = (uint16_t)((1 + bs1) * 1000u / tq);
        return true;
    }
    return false;
}

uint32_t btrValue(const BitTiming &t) {
    return ((uint32_t)(t.sjw - 1) << 24) | ((uint32_t)(t.bs2 - 1) << 20) | ((uint32_t)(t.bs1 - 1) << 16) |
           (uint32_t)(t.prescaler - 1);
}

void WheelGate::onMotion(const uint8_t *data, uint8_t len, uint32_t nowMs) {
    if (len < 4) return;
    left_ = (int16_t)(data[0] | (data[1] << 8));
    right_ = (int16_t)(data[2] | (data[3] << 8));
    last_ = nowMs;
    seen_ = true;
}

Led ledPattern(bool sensorPresent, bool canHealthy, bool gyroCalibrated) {
    if (!sensorPresent) return Led::NO_SENSOR;
    if (!canHealthy) return Led::CAN_TROUBLE;
    if (!gyroCalibrated) return Led::CALIBRATING;
    return Led::RUNNING;
}

bool ledOn(Led pattern, uint32_t nowMs) {
    switch (pattern) {
        case Led::NO_SENSOR:   return (nowMs / 50) % 2;
        case Led::CAN_TROUBLE: return true;
        case Led::CALIBRATING: return (nowMs / 250) % 2;
        case Led::RUNNING:     return nowMs % 1000 < 50;
    }
    return false;
}

}  // namespace node

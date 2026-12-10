/*
 * The node's logic with no hardware calls, so the host tests can run it: CAN bit timing, the
 * "wheels stand still" gate from the hoverboard's motion frames, and the LED patterns.
 */
#pragma once

#include <stdint.h>

namespace node {

// bxCAN bit timing. One bit = 1 (sync) + bs1 + bs2 time quanta of prescaler / pclk each.
struct BitTiming {
    uint16_t prescaler = 0;
    uint8_t tq = 0, bs1 = 0, bs2 = 0, sjw = 0;
    uint16_t samplePermille = 0;   // sample point, 750 = 75.0 %
};

// Picks the largest number of time quanta (8..16) that divides pclk evenly, with the sample point
// nearest 75 % like the hoverboard board. False if no setting is exact.
bool bitTiming(uint32_t pclkHz, uint32_t bitrate, BitTiming &t);
uint32_t btrValue(const BitTiming &t);   // the CAN_BTR register (normal mode)

// The hoverboard's motion frame (0x280 + node id): i16 rpm left, i16 rpm right, ...
class WheelGate {
public:
    explicit WheelGate(uint32_t timeoutMs) : timeoutMs_(timeoutMs) {}
    void onMotion(const uint8_t *data, uint8_t len, uint32_t nowMs);
    bool fresh(uint32_t nowMs) const { return seen_ && nowMs - last_ <= timeoutMs_; }
    bool still(uint32_t nowMs) const { return fresh(nowMs) && left_ == 0 && right_ == 0; }
    int16_t left() const { return left_; }
    int16_t right() const { return right_; }
    uint32_t sinceMs(uint32_t nowMs) const { return nowMs - last_; }
    bool seen() const { return seen_; }

private:
    uint32_t timeoutMs_, last_ = 0;
    int16_t left_ = 0, right_ = 0;
    bool seen_ = false;
};

enum class Led : uint8_t {
    NO_SENSOR,     // 10 Hz flicker: the MPU9250 does not answer
    CAN_TROUBLE,   // on steady: CAN not started, error passive or bus off (frames not acknowledged)
    CALIBRATING,   // 2 Hz blink: measuring the gyro bias, keep still
    RUNNING,       // short flash once a second
};

Led ledPattern(bool sensorPresent, bool canHealthy, bool gyroCalibrated);
bool ledOn(Led pattern, uint32_t nowMs);

}  // namespace node

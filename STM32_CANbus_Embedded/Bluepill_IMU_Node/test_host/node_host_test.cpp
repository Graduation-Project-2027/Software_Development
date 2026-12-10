// Host test of the IMU node's logic (src/node_logic.cpp): CAN bit timing, the wheel gate, the LED.
// From the project folder:
//   g++ -std=c++17 -Isrc test_host/node_host_test.cpp src/node_logic.cpp -o node_test && ./node_test
#include <cstdio>
#include <initializer_list>

#include "node_logic.h"

static int failures = 0;
#define CHECK(cond)                                                       \
    do {                                                                  \
        if (!(cond)) {                                                    \
            std::printf("  FAIL line %d: %s\n", __LINE__, #cond);         \
            failures++;                                                   \
        }                                                                 \
    } while (0)

static void bitTimingBluepill() {
    node::BitTiming t;
    // PCLK1 36 MHz (72 MHz core, APB1 / 2)
    CHECK(node::bitTiming(36000000, 1000000, t));
    CHECK(t.prescaler == 3 && t.tq == 12 && t.bs1 == 8 && t.bs2 == 3 && t.sjw == 3);
    CHECK(t.samplePermille == 750);
    CHECK(node::btrValue(t) == ((2u << 24) | (2u << 20) | (7u << 16) | 2u));
    for (uint32_t rate : {500000u, 250000u, 125000u}) {
        CHECK(node::bitTiming(36000000, rate, t));
        CHECK(36000000u / (t.prescaler * t.tq) == rate);
        CHECK(t.samplePermille >= 700 && t.samplePermille <= 800);
    }
}

static void bitTimingMatchesHoverboard() {
    // The hoverboard board: PCLK1 32 MHz, 16 TQ, BS1 11, BS2 4, SJW 4 (Hoverboard_Firmware/Src/can.c).
    node::BitTiming t;
    CHECK(node::bitTiming(32000000, 1000000, t));
    CHECK(t.prescaler == 2 && t.tq == 16 && t.bs1 == 11 && t.bs2 == 4 && t.sjw == 4);
}

static void bitTimingRefusesInexact() {
    node::BitTiming t;
    CHECK(!node::bitTiming(36000000, 0, t));
    CHECK(!node::bitTiming(36000000, 333333, t));
    CHECK(!node::bitTiming(1000000, 1000000, t));   // fewer than 8 TQ per bit
}

static void wheelGate() {
    node::WheelGate g(200);
    CHECK(!g.seen() && !g.fresh(0) && !g.still(0));
    const uint8_t still[8] = {0, 0, 0, 0, 0x10, 0, 0x10, 0};
    g.onMotion(still, 8, 1000);
    CHECK(g.fresh(1000) && g.still(1100) && g.still(1200));
    CHECK(!g.still(1201));                          // stale: the wheels may be moving by now
    const uint8_t moving[8] = {0xFB, 0xFF, 5, 0, 0, 0, 0, 0};   // -5 / +5 rpm: turning on the spot
    g.onMotion(moving, 8, 1300);
    CHECK(g.left() == -5 && g.right() == 5);
    CHECK(g.fresh(1300) && !g.still(1300));
    g.onMotion(still, 3, 1400);                     // too short: ignored
    CHECK(!g.still(1400));
    // millis() wrap-around
    g.onMotion(still, 8, 0xFFFFFFF0u);
    CHECK(g.still(0x50));
}

static void led() {
    CHECK(node::ledPattern(false, true, true) == node::Led::NO_SENSOR);
    CHECK(node::ledPattern(true, false, true) == node::Led::CAN_TROUBLE);
    CHECK(node::ledPattern(true, true, false) == node::Led::CALIBRATING);
    CHECK(node::ledPattern(true, true, true) == node::Led::RUNNING);
    CHECK(node::ledOn(node::Led::CAN_TROUBLE, 12345));
    CHECK(node::ledOn(node::Led::RUNNING, 2010) && !node::ledOn(node::Led::RUNNING, 2500));
    int changes = 0;
    bool last = node::ledOn(node::Led::NO_SENSOR, 0);
    for (uint32_t t = 1; t < 1000; t++) {
        const bool on = node::ledOn(node::Led::NO_SENSOR, t);
        changes += on != last;
        last = on;
    }
    CHECK(changes >= 18);   // about 10 Hz
}

int main() {
    bitTimingBluepill();
    bitTimingMatchesHoverboard();
    bitTimingRefusesInexact();
    wheelGate();
    led();
    if (failures) {
        std::printf("node: %d check(s) failed\n", failures);
        return 1;
    }
    std::printf("node: all checks passed\n");
    return 0;
}

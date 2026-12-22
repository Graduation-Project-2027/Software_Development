// Host test of src/can_link.cpp against a small model of the MCP2515 and Zephyr's driver (fake/fake_zephyr.h):
// a missing, unplugged or reset chip, a frame that is never reported sent, and the bit timing.
//   g++ -std=c++17 -Itest_host/fake -Isrc test_host/can_link_host_test.cpp src/can_link.cpp -o can_link_test && ./can_link_test
#include <stdio.h>

#include "can_link.h"
#include "fake_zephyr.h"

fake::World fake::w;
using canLink::Result;
using canLink::State;
using fake::w;

static int failures = 0;
#define CHECK(c) \
    do { \
        if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); failures++; } \
    } while (0)

static State now() {
    uint8_t tec, rec;
    return canLink::state(tec, rec);
}

int main() {
    CanFrame f;
    f.id = 0x010;
    f.len = 1;

    // No chip at power-up: said at once, never "ready", within the can thread's 100 ms deadline.
    w.plugged = false;
    uint32_t t0 = w.now;
    CHECK(canLink::begin(1000000) == Result::NO_RESPONSE);
    CHECK(w.now - t0 < 50);
    CHECK(!canLink::send(f));
    CHECK(!canLink::responding());

    // Plugged in later: the retry finds it.
    w.plugged = true;
    fake::powerOn();
    CHECK(canLink::begin(1000000) == Result::OK);
    CHECK(canLink::responding());
    CHECK(canLink::timing().tq == 8 && canLink::timing().sjw == 2 && canLink::timing().ps2 == 3);   // as in the FreeRTOS build
    CHECK(canLink::timing().samplePermille == 625);
    for (int i = 0; i < 5; i++) CHECK(canLink::send(f));
    CHECK(w.onWire == 5 && canLink::takeTxErrors() == 0);

    // Unplugged with a frame pending, then back: noticed, recovers, the next frame leaves.
    w.othersOnBus = false;
    CHECK(canLink::send(f));
    CHECK(!canLink::send(f));   // one at a time
    w.plugged = false;
    CHECK(!canLink::responding());
    t0 = w.now;
    CHECK(canLink::begin(1000000) == Result::NO_RESPONSE);
    CHECK(w.now - t0 < 50);
    w.plugged = w.othersOnBus = true;
    fake::powerOn();
    CHECK(canLink::begin(1000000) == Result::OK);
    CHECK(canLink::takeTxErrors() == 1);
    CHECK(canLink::send(f) && w.onWire == 6);

    // A brown-out resets the chip behind the driver's back.
    fake::powerOn();
    CHECK(!canLink::responding());
    CHECK(canLink::begin(1000000) == Result::OK && canLink::responding());

    // Alone on the bus: the chip keeps trying, no restart. The frame leaves when somebody is there.
    w.othersOnBus = false;
    CHECK(canLink::send(f));
    w.now += 5000;
    CHECK(now() == State::PASSIVE && !canLink::transmitStuck(now()));
    fake::deliver(0x281);   // frames arrive, so ours would be acknowledged: this one is lost
    CHECK(canLink::transmitStuck(now()));
    CHECK(canLink::begin(1000000) == Result::OK);
    w.othersOnBus = true;

    // INT wire missing: the frame leaves but is never reported. Not a wedge: a restart lets the next one out.
    w.intWired = false;
    CHECK(canLink::send(f) && !canLink::send(f));
    CHECK(!canLink::transmitStuck(now()));
    w.now += 500;
    CHECK(canLink::transmitStuck(now()));
    CHECK(canLink::begin(1000000) == Result::OK && canLink::send(f));
    w.intWired = true;
    CHECK(canLink::begin(1000000) == Result::OK);

    // Bus held dominant: no normal mode. Reported in time, and the next try works.
    w.busStuckDominant = true;
    t0 = w.now;
    CHECK(canLink::begin(1000000) == Result::START_FAILED);
    CHECK(w.now - t0 < 50);
    w.busStuckDominant = false;
    CHECK(canLink::begin(1000000) == Result::OK && canLink::send(f));

    // Receive: order kept, a full queue counted, stale frames dropped by a restart.
    for (uint32_t i = 0; i < 40; i++) fake::deliver(i);
    w.overruns = 3;
    CHECK(canLink::takeRxLost() == 8 + 3);
    CHECK(canLink::takeRxLost() == 0);
    CanFrame r;
    CHECK(canLink::receive(r) && r.id == 0 && canLink::receive(r) && r.id == 1);
    CHECK(canLink::begin(1000000) == Result::OK && !canLink::receive(r));
    CHECK(canLink::takeRxLost() == 0);

    // The bitrates of "canscan" with a 16 MHz crystal, and one it cannot make.
    canLink::Timing t;
    for (uint32_t br : {1000000u, 800000u, 500000u, 250000u, 125000u, 100000u})
        CHECK(canLink::timingFor(br, t) && 8000000u / t.prescaler / t.tq == br && t.sjw >= 2);
    CHECK(!canLink::timingFor(666000, t));
    CHECK(canLink::begin(666000) == Result::BAD_BITRATE);

    // The loopback self-test and listen-only modes start, and normal mode comes back.
    CHECK(canLink::begin(1000000, canLink::Mode::LOOPBACK) == Result::OK && canLink::responding());
    CHECK(canLink::begin(1000000, canLink::Mode::LISTEN_ONLY) == Result::OK && canLink::responding());
    CHECK(canLink::begin(1000000) == Result::OK && canLink::responding());

    printf(failures ? "%d check(s) failed\n" : "all can_link checks passed\n", failures);
    return failures != 0;
}

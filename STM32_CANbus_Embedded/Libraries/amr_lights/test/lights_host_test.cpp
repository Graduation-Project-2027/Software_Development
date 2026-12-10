// Host test of the lights logic: bus decoding, scene choice, system bar, effects, output and SPI encoding.
// From Libraries/amr_lights:
//   g++ -std=c++17 -Isrc test/lights_host_test.cpp src/lights_model.cpp src/lights_render.cpp src/lights_output.cpp -o lights_test && ./lights_test
// (any host compiler: g++, clang++, or "python -m ziglang c++" after "pip install ziglang")
#include <cstdio>
#include <cstring>
#include <initializer_list>

#include "lights_model.h"
#include "lights_output.h"
#include "lights_render.h"

using namespace lights;

static int failures = 0;
#define CHECK(cond)                                                       \
    do {                                                                  \
        if (!(cond)) {                                                    \
            std::printf("  FAIL line %d: %s\n", __LINE__, #cond);         \
            failures++;                                                   \
        }                                                                 \
    } while (0)

static const Director::Config CFG = {500, 1000, 500, 300, 500, 500, 5000, 1500, 1500, 3, 8, 4, 400, 4, 600, 120, 20, 10};
static const uint8_t NODE = 1;

// A small robot bus: every helper sends one frame the way the real nodes do.
struct Bus {
    BusView view{{NODE}};
    Director dir{CFG};
    CanHealth can;
    uint32_t now = 0;
    bool sendLift = true;   // off in tests that send their own LIFT_STATUS

    Bus() {
        can.ready = true;
        dir.begin(0);
    }
    void frame(uint16_t id, std::initializer_list<uint8_t> bytes) {
        uint8_t d[8] = {};
        uint8_t n = 0;
        for (uint8_t b : bytes) d[n++] = b;
        view.onFrame(id, d, n, now, true);
    }
    void safety(bool active, bool power, uint8_t cause = 0) {
        frame(bus::ID_SAFETY_STATUS, {(uint8_t)((active ? 1 : 0) | (power ? 2 : 0) | (cause << 4)), 0});
    }
    void pi(uint8_t mode, uint8_t phase, uint8_t flags = 0, uint8_t health = HEALTH_VALID | HEALTH_ALL) {
        frame(bus::ID_BODY_CMD, {mode, 0, phase, flags, health});
    }
    void piOld(uint8_t mode) { frame(bus::ID_BODY_CMD, {mode, 0}); }
    void wheels(int16_t l, int16_t r) {
        frame(bus::ID_HB_MOTION_BASE + NODE,
              {(uint8_t)l, (uint8_t)(l >> 8), (uint8_t)r, (uint8_t)(r >> 8), 0, 0, 0, 0});
    }
    void board(uint8_t percent, uint8_t err = 0, uint8_t flags = 0x01) {
        frame(bus::ID_HB_STATUS_BASE + NODE, {0x10, 0x0E, percent, 30, err, flags, 0, 0});
    }
    void lift(uint8_t state, int16_t pos) {
        frame(bus::ID_LIFT_STATUS, {state, 1, (uint8_t)pos, (uint8_t)(pos >> 8), 0, 0, 0, 0});
    }
    void imu(uint8_t status) { frame(bus::ID_IMU_ACCEL, {0, 0, 0, 0, 0, 0, status, 0}); }
    // Healthy robot: everything reports, standing still, Pi idle.
    void healthy() {
        safety(false, true);
        pi(MODE_IDLE, PHASE_IDLE);
        wheels(0, 0);
        board(80);
        imu(IMU_OK | IMU_GYRO_CAL);
        if (sendLift) lift(LIFT_IDLE, 0);
    }
    // Advance time in 20 ms frames, keeping the given traffic going.
    template <typename F>
    void run(uint32_t ms, F traffic) {
        for (uint32_t t = 0; t < ms; t += 20) {
            now += 20;
            traffic();
            dir.update(now, view, can);
        }
    }
    void run(uint32_t ms) {
        run(ms, [this] { healthy(); });
    }
    Scene scene() const { return dir.look().scene; }
};

// ---------------------------------------------------------------- scenes

static void testBootThenIdle() {
    Bus b;
    b.dir.update(0, b.view, b.can);
    CHECK(b.scene() == SCENE_BOOT);
    b.run(1400);
    CHECK(b.scene() == SCENE_BOOT);
    b.run(200);
    CHECK(b.scene() == SCENE_IDLE);
}

static void testSafetyLostOnlyAfterGrace() {
    Bus b;
    b.run(3000, [&] { b.pi(MODE_IDLE, PHASE_IDLE); });   // no SAFETY_STATUS at all
    CHECK(b.scene() == SCENE_IDLE);                    // still booting: not an alarm yet
    CHECK(b.dir.slot(SLOT_SAFETY).color == C_WHITE);   // "waiting"
    b.run(2100, [&] { b.pi(MODE_IDLE, PHASE_IDLE); });
    CHECK(b.scene() == SCENE_SAFETY_LOST);
    CHECK(b.dir.slot(SLOT_SAFETY).color == C_RED && b.dir.slot(SLOT_SAFETY).pattern == PAT_BLINK_FAST);
}

static void testEstopAndRelease() {
    Bus b;
    b.run(2000);
    b.run(200, [&] {
        b.healthy();
        b.safety(true, false, CAUSE_BUTTON);
    });
    CHECK(b.scene() == SCENE_ESTOP);
    CHECK(b.dir.look().cause == CAUSE_BUTTON);
    CHECK(b.dir.slot(SLOT_SAFETY).color == C_RED && b.dir.slot(SLOT_SAFETY).pattern == PAT_STEADY);
    // Released: a short green sweep, then back to idle.
    b.run(1000);
    CHECK(b.scene() == SCENE_RELEASED);
    b.run(600);
    CHECK(b.scene() == SCENE_IDLE);
}

static void testEstopBeatsEverything() {
    Bus b;
    b.run(2000);
    b.run(200, [&] {
        b.healthy();
        b.pi(MODE_FAULT, PHASE_ERROR);
        b.lift(LIFT_MOVING, 100);
        b.wheels(50, 50);
        b.safety(true, true, CAUSE_HOST_TIMEOUT);
    });
    CHECK(b.scene() == SCENE_ESTOP);
    CHECK(b.dir.slot(SLOT_SAFETY).pattern == PAT_BLINK_SLOW);   // host timeout blinks
}

static void testHoverboardEstopFlag() {
    Bus b;
    b.run(2000);
    b.run(100, [&] {
        b.healthy();
        b.board(80, 0, HB_ESTOP);
    });
    CHECK(b.scene() == SCENE_ESTOP);
}

static void testFaults() {
    Bus b;
    b.run(2000);
    b.run(100, [&] {
        b.healthy();
        b.board(80, 0x02);   // left motor error
    });
    CHECK(b.scene() == SCENE_FAULT);
    CHECK(b.dir.slot(SLOT_DRIVE).color == C_RED);
    b.run(100, [&] {
        b.healthy();
        b.lift(LIFT_FAULT, 0);
    });
    CHECK(b.scene() == SCENE_FAULT);
    b.run(100, [&] {
        b.healthy();
        b.pi(MODE_FAULT, PHASE_ERROR);
    });
    CHECK(b.scene() == SCENE_FAULT);
}

static void testLiftDirection() {
    Bus b;
    b.run(2000);
    b.sendLift = false;
    int16_t pos = 0;
    b.run(300, [&] {
        b.healthy();
        pos += 5;
        b.lift(LIFT_MOVING, pos);
    });
    CHECK(b.scene() == SCENE_LIFTING);
    b.run(300, [&] {
        b.healthy();
        pos -= 5;
        b.lift(LIFT_MOVING, pos);
    });
    CHECK(b.scene() == SCENE_LOWERING);
    b.run(100, [&] {
        b.healthy();
        b.lift(LIFT_HOMING, pos);
    });
    CHECK(b.scene() == SCENE_LOWERING);
    // The mission's phase wins over the measured direction.
    b.run(100, [&] {
        b.healthy();
        b.pi(MODE_MOVING, PHASE_LIFTING, FLAG_CARRYING);
    });
    CHECK(b.scene() == SCENE_LIFTING);
    CHECK(b.dir.look().tag == TAG_CARRYING);
}

static void testDrivingDirectionTurnAndBrake() {
    Bus b;
    b.run(2000);
    b.run(500, [&] {
        b.healthy();
        b.pi(MODE_MOVING, PHASE_DRIVING);
        b.wheels(60, 60);
    });
    CHECK(b.scene() == SCENE_DRIVING);
    CHECK(b.dir.look().direction == 1);
    CHECK(b.dir.look().turn == 0);
    CHECK(!b.dir.look().brake);
    CHECK(b.dir.look().speed == 60 * 255 / 120);
    CHECK(b.dir.slot(SLOT_DRIVE).color == C_CYAN);

    // Left turn: right wheel faster.
    b.run(200, [&] {
        b.healthy();
        b.pi(MODE_MOVING, PHASE_DRIVING);
        b.wheels(40, 70);
    });
    CHECK(b.dir.look().turn == 1);
    // Straight again: the signal stays a little, then ends.
    b.run(200, [&] {
        b.healthy();
        b.pi(MODE_MOVING, PHASE_DRIVING);
        b.wheels(60, 60);
    });
    CHECK(b.dir.look().turn == 1);
    b.run(400, [&] {
        b.healthy();
        b.pi(MODE_MOVING, PHASE_DRIVING);
        b.wheels(60, 60);
    });
    CHECK(b.dir.look().turn == 0);

    // Slowing down hard lights the brake.
    int16_t v = 60;
    b.run(200, [&] {
        b.healthy();
        b.pi(MODE_MOVING, PHASE_DRIVING);
        v = v > 10 ? v - 6 : v;
        b.wheels(v, v);
    });
    CHECK(b.dir.look().brake);

    // Reverse: the rear leads.
    b.run(300, [&] {
        b.healthy();
        b.pi(MODE_MOVING, PHASE_DRIVING);
        b.wheels(-40, -40);
    });
    CHECK(b.dir.look().direction == -1);

    // Mission still driving but the wheels stopped (waiting at a corner): driving scene, brake on.
    b.run(300, [&] {
        b.healthy();
        b.pi(MODE_MOVING, PHASE_DRIVING);
    });
    CHECK(b.scene() == SCENE_DRIVING);
    CHECK(b.dir.look().brake);
}

static void testManualTeleopWithoutMission() {
    Bus b;
    b.run(2000);
    b.run(300, [&] {
        b.healthy();
        b.wheels(-20, 20);   // spinning on the spot, Pi idle
    });
    CHECK(b.scene() == SCENE_DRIVING);
    CHECK(b.dir.look().turn == 1);
}

static void testPausedAndFleetHold() {
    Bus b;
    b.run(2000);
    b.run(100, [&] {
        b.healthy();
        b.pi(MODE_PAUSED, PHASE_PAUSED);
    });
    CHECK(b.scene() == SCENE_PAUSED);
    b.run(100, [&] {
        b.healthy();
        b.pi(MODE_PAUSED, PHASE_DRIVING, FLAG_FLEET_HOLD);
    });
    CHECK(b.scene() == SCENE_PAUSED);
    CHECK(b.dir.look().tag == TAG_HOLD);
}

static void testDockingAndDone() {
    Bus b;
    b.run(2000);
    b.run(100, [&] {
        b.healthy();
        b.pi(MODE_MOVING, PHASE_DOCKING);
        b.wheels(10, 10);
    });
    CHECK(b.scene() == SCENE_DOCKING);
    b.run(100, [&] {
        b.healthy();
        b.pi(MODE_IDLE, PHASE_DONE);
    });
    CHECK(b.scene() == SCENE_DONE);
}

static void testOlderPiSoftware() {
    Bus b;
    b.run(2000);
    b.run(100, [&] {
        b.healthy();
        b.piOld(MODE_MOVING);
    });
    CHECK(!b.view.pi.extended);
    CHECK(b.scene() == SCENE_DRIVING);
    CHECK(b.dir.slot(SLOT_PI).color == C_GREEN);
    b.run(100, [&] {
        b.healthy();
        b.piOld(MODE_PAUSED);
    });
    CHECK(b.scene() == SCENE_PAUSED);
}

static void testNoPi() {
    Bus b;
    auto noPi = [&] {
        b.safety(false, true);
        b.wheels(0, 0);
        b.board(80);
    };
    b.run(2000, noPi);
    CHECK(b.scene() == SCENE_NO_PI);
    CHECK(b.dir.slot(SLOT_PI).color == C_WHITE);   // waiting during the grace time
    b.run(4000, noPi);
    CHECK(b.dir.slot(SLOT_PI).color == C_BLUE);    // never seen: still waiting
    b.run(200);
    CHECK(b.scene() == SCENE_IDLE);
    b.run(1200, noPi);
    CHECK(b.scene() == SCENE_NO_PI);
    CHECK(b.dir.slot(SLOT_PI).color == C_RED);     // seen, then lost
}

static void testBatteryTags() {
    Bus b;
    b.run(2000);
    b.run(100, [&] {
        b.healthy();
        b.board(15);
    });
    CHECK(b.dir.look().tag == TAG_BATTERY_LOW);
    CHECK(b.dir.slot(SLOT_BATTERY).color == C_RED && b.dir.slot(SLOT_BATTERY).pattern == PAT_BLINK_SLOW);
    b.run(100, [&] {
        b.healthy();
        b.board(8);
        b.pi(MODE_IDLE, PHASE_IDLE, FLAG_CARRYING);
    });
    CHECK(b.dir.look().tag == TAG_BATTERY_CRITICAL);   // beats carrying
    b.run(100, [&] {
        b.healthy();
        b.board(40);
    });
    CHECK(b.dir.slot(SLOT_BATTERY).color == C_YELLOW);
}

static void testSystemSlots() {
    Bus b;
    b.run(2000);
    CHECK(b.dir.slot(SLOT_CAN).color == C_GREEN && b.dir.slot(SLOT_CAN).pattern == PAT_STEADY);
    CHECK(b.dir.slot(SLOT_PI).color == C_GREEN);
    CHECK(b.dir.slot(SLOT_SAFETY).color == C_GREEN);
    CHECK(b.dir.slot(SLOT_DRIVE).color == C_GREEN);
    CHECK(b.dir.slot(SLOT_LIFT).color == C_GREEN);
    CHECK(b.dir.slot(SLOT_IMU).color == C_GREEN);

    b.can.passive = true;
    b.run(20);
    CHECK(b.dir.slot(SLOT_CAN).color == C_AMBER);
    b.can.busOff = true;
    b.run(20);
    CHECK(b.dir.slot(SLOT_CAN).color == C_RED && b.dir.slot(SLOT_CAN).pattern == PAT_BLINK_SLOW);
    b.can.ready = false;
    b.run(20);
    CHECK(b.dir.slot(SLOT_CAN).pattern == PAT_BLINK_FAST);
    b.can = CanHealth();
    b.can.ready = true;

    // Pi health: lidars missing -> amber; mission manager missing -> blue.
    b.run(100, [&] {
        b.healthy();
        b.pi(MODE_IDLE, PHASE_IDLE, 0, HEALTH_VALID | HEALTH_MISSION | HEALTH_LOCALISED | HEALTH_ODOM);
    });
    CHECK(b.dir.slot(SLOT_PI).color == C_AMBER);
    b.run(100, [&] {
        b.healthy();
        b.pi(MODE_IDLE, PHASE_IDLE, 0, HEALTH_VALID);
    });
    CHECK(b.dir.slot(SLOT_PI).color == C_BLUE);

    // Hoverboard silent because the relay is open on purpose: amber, not an alarm.
    b.run(1000, [&] {
        b.safety(true, false, CAUSE_HOST_REQUEST);
        b.pi(MODE_IDLE, PHASE_IDLE);
    });
    CHECK(b.dir.slot(SLOT_DRIVE).color == C_AMBER);
    CHECK(b.dir.slot(SLOT_SAFETY).color == C_MAGENTA);
    CHECK(b.dir.slot(SLOT_BATTERY).pattern == PAT_OFF);

    // IMU calibrating, lift raised, lift silent.
    b.run(100, [&] {
        b.healthy();
        b.imu(IMU_OK);
        b.lift(LIFT_IDLE, 300);
    });
    CHECK(b.dir.slot(SLOT_IMU).color == C_AMBER);
    CHECK(b.dir.slot(SLOT_LIFT).color == C_CYAN);
}

static void testLiftSlotDarkUntilSeen() {
    Bus b;
    b.run(6000, [&] {
        b.safety(false, true);
        b.pi(MODE_IDLE, PHASE_IDLE);
    });
    CHECK(b.dir.slot(SLOT_LIFT).pattern == PAT_OFF);   // no lift built yet: no alarm
    CHECK(b.dir.slot(SLOT_IMU).color == C_RED);        // the IMU is expected
}

static void testForcedScene() {
    Bus b;
    b.run(2000);
    b.dir.force(SCENE_TEST, b.now, 1000);
    b.run(500);
    CHECK(b.scene() == SCENE_TEST);
    CHECK(b.dir.slot(SLOT_NODE).color == C_WHITE);
    b.run(600);
    CHECK(b.scene() == SCENE_IDLE);
}

static void testSceneNames() {
    for (uint8_t i = 0; i < SCENE_COUNT; i++) {
        Scene s;
        CHECK(sceneFromName(sceneName(i), s) && s == i);
    }
    Scene s;
    CHECK(!sceneFromName("disco", s));
}

// ---------------------------------------------------------------- effects

static Canvas draw(const Look &look, uint32_t now) {
    Canvas c;
    c.n = 8;
    c.clear();
    renderBody(look, now, c);
    return c;
}

static void testRingCoversEveryPixelOnce() {
    for (uint8_t n : {4, 8, 12}) {
        int hits[BAR_COUNT][MAX_BAR_PIXELS] = {};
        for (uint16_t k = 0; k < 4 * n; k++) {
            uint8_t bar, px;
            ringPixel(n, k, bar, px);
            CHECK(bar < SYSTEM && px < n);
            hits[bar][px]++;
        }
        for (uint8_t bar = 0; bar < SYSTEM; bar++)
            for (uint8_t p = 0; p < n; p++) CHECK(hits[bar][p] == 1);
    }
    // Clockwise from the front-left corner: the first pixels walk the front bar towards the centre.
    uint8_t bar, px;
    ringPixel(8, 0, bar, px);
    CHECK(bar == FRONT_LEFT && px == 7);
    ringPixel(8, 8, bar, px);
    CHECK(bar == FRONT_RIGHT && px == 0);
}

static void testIdleLooks() {
    Look l;
    l.scene = SCENE_IDLE;
    l.tag = TAG_READY;
    const Canvas c = draw(l, 10000);
    CHECK(c.px[FRONT_LEFT][5].r > 0 && c.px[FRONT_LEFT][5].b > 0);   // white-ish at the front
    CHECK(c.px[REAR_RIGHT][5].r > 0 && c.px[REAR_RIGHT][5].g == 0);  // red at the back
    CHECK(c.px[FRONT_LEFT][0].g > c.px[FRONT_LEFT][0].r);            // green "ready" inner pixel
}

static void testEstopLooks() {
    Look l;
    l.scene = SCENE_ESTOP;
    l.since = 0;
    Canvas c = draw(l, 20);   // strobe, on phase
    for (uint8_t bar = 0; bar < SYSTEM; bar++) CHECK(c.px[bar][3] == color::RED);
    c = draw(l, 70);          // strobe, off phase
    CHECK(c.px[FRONT_LEFT][3] == color::BLACK);
    c = draw(l, 5030);        // double flash: left side lit, right side dim
    CHECK(c.px[FRONT_LEFT][3] == color::RED && c.px[REAR_LEFT][3] == color::RED);
    CHECK(c.px[FRONT_RIGHT][3] != color::RED && c.px[FRONT_RIGHT][3].r > 0);
    // Never fully dark after the first second: the robot is always visible.
    for (uint32_t t = 1000; t < 3000; t += 10) {
        c = draw(l, t);
        for (uint8_t bar = 0; bar < SYSTEM; bar++) CHECK(c.px[bar][0].r > 0);
    }
}

static void testDrivingLooks() {
    Look l;
    l.scene = SCENE_DRIVING;
    l.direction = 1;
    l.brake = false;
    Canvas c = draw(l, 10000);
    CHECK(c.px[FRONT_RIGHT][4].b > 100);                     // headlights
    CHECK(c.px[REAR_RIGHT][4].r < 255 && c.px[REAR_RIGHT][4].b == 0);
    l.brake = true;
    c = draw(l, 10000);
    CHECK(c.px[REAR_RIGHT][4] == color::RED);                // brake: full red
    l.direction = -1;
    c = draw(l, 10000);
    CHECK(c.px[REAR_RIGHT][4].b > 100);                      // reversing: the rear leads in white
    CHECK(c.px[FRONT_RIGHT][4] == color::RED);
    // Left turn signal: outer half of the left bars, filling outwards.
    l.direction = 1;
    l.brake = false;
    l.turn = 1;
    c = draw(l, 16000 + 450);
    CHECK(c.px[FRONT_LEFT][7] == color::AMBER && c.px[REAR_LEFT][4] == color::AMBER);
    CHECK(c.px[FRONT_RIGHT][7] != color::AMBER);
    CHECK(c.px[FRONT_LEFT][3] != color::AMBER);              // inner half stays a headlight
    c = draw(l, 16000 + 600);
    CHECK(c.px[FRONT_LEFT][7] == color::BLACK);              // dark part of the blink
    // Carrying a rack: blue inner pixels.
    l.turn = 0;
    l.tag = TAG_CARRYING;
    c = draw(l, 10000);
    CHECK(c.px[FRONT_LEFT][0] == color::BLUE && c.px[REAR_RIGHT][0] == color::BLUE);
}

static void testLiftBeaconMovesBothWays() {
    Look l;
    l.scene = SCENE_LIFTING;
    auto brightest = [](const Canvas &c) {
        int best = -1, bestK = -1;
        for (uint16_t k = 0; k < 32; k++) {
            uint8_t bar, px;
            ringPixel(8, k, bar, px);
            if (c.px[bar][px].r > best) {
                best = c.px[bar][px].r;
                bestK = k;
            }
        }
        return bestK;
    };
    const int a = brightest(draw(l, 1200 * 10 + 100)), b = brightest(draw(l, 1200 * 10 + 200));
    CHECK(((b - a + 32) % 32) > 0 && ((b - a + 32) % 32) < 8);   // clockwise
    l.scene = SCENE_LOWERING;
    const int c = brightest(draw(l, 1200 * 10 + 100)), d = brightest(draw(l, 1200 * 10 + 200));
    CHECK(((c - d + 32) % 32) > 0 && ((c - d + 32) % 32) < 8);   // anticlockwise
}

static void testSystemBar() {
    Slot slots[SLOT_COUNT];
    slots[SLOT_CAN] = {C_GREEN, PAT_STEADY};
    slots[SLOT_SAFETY] = {C_RED, PAT_BLINK_FAST};
    Canvas c;
    c.clear();
    renderSystem(slots, 10, c);
    CHECK(c.px[SYSTEM][SLOT_CAN] == color::GREEN);
    CHECK(c.px[SYSTEM][SLOT_SAFETY] == color::RED);
    CHECK(c.px[SYSTEM][SLOT_IMU] == color::BLACK);
    renderSystem(slots, 200, c);
    CHECK(c.px[SYSTEM][SLOT_SAFETY] == color::BLACK);   // blink off phase
}

static void testEveryScenePaints() {
    // Every scene draws something on the body bars at some point (OFF excepted), and nothing writes past n.
    for (uint8_t s = SCENE_BOOT; s < SCENE_COUNT; s++) {
        Look l;
        l.scene = (Scene)s;
        l.tag = TAG_READY;
        bool lit = false;
        for (uint32_t t = 0; t < 3000; t += 37) {
            Canvas c;
            c.n = 6;
            c.clear();
            renderBody(l, t, c);
            for (uint8_t bar = 0; bar < SYSTEM; bar++) {
                for (uint8_t p = 0; p < c.n; p++) lit = lit || c.px[bar][p] != color::BLACK;
                for (uint8_t p = c.n; p < MAX_BAR_PIXELS; p++) CHECK(c.px[bar][p] == color::BLACK);
            }
        }
        if (!lit) std::printf("  scene %s never lit\n", sceneName(s));
        CHECK(lit);
    }
}

static void testWave() {
    CHECK(wave(0, 1000) == 0);
    CHECK(wave(500, 1000) >= 254);
    CHECK(wave(999, 1000) < 5);
    for (uint32_t t = 0; t < 500; t += 10) CHECK(wave(t + 10, 1000) >= wave(t, 1000));
}

// ---------------------------------------------------------------- output

static void testGamma() {
    CHECK(gamma8(0) == 0);
    CHECK(gamma8(255) == 255);
    CHECK(gamma8(1) == 1);
    for (int v = 1; v < 255; v++) CHECK(gamma8((uint8_t)(v + 1)) >= gamma8((uint8_t)v));
    CHECK(gamma8(128) > 40 && gamma8(128) < 70);   // about gamma 2.2: 56
}

static void testComposeOrderFlipAndLevels() {
    Canvas c;
    c.n = 8;
    c.clear();
    for (uint8_t p = 0; p < 8; p++) {
        c.px[FRONT_LEFT][p] = {(uint8_t)(10 + p), 0, 0};
        c.px[SYSTEM][p] = {0, 255, 0};
    }
    Layout layout = {};
    layout.count = 2;
    layout.bars[0] = SYSTEM;
    layout.bars[1] = FRONT_LEFT;
    layout.outerFirstMask = 1 << FRONT_LEFT;
    layout.pixelsPerBar = 8;
    Rgb out[16];
    const Levels full = {255, 255, 0};
    CHECK(compose(c, layout, full, out, 16, nullptr) == 16);
    CHECK(out[0].g == 255);                      // system bar first
    CHECK(out[8].r == gamma8(17));               // front-left flipped: outer pixel (7) first
    CHECK(out[15].r == gamma8(10));
    const Levels dim = {255, 128, 0};
    compose(c, layout, dim, out, 16, nullptr);
    CHECK(out[0].g == gamma8(128));
}

static void testCurrentCap() {
    Canvas c;
    c.n = 8;
    c.clear();
    for (uint8_t b = 0; b < BAR_COUNT; b++) c.fill(b, color::WHITE);
    Layout layout = {5, {SYSTEM, FRONT_LEFT, FRONT_RIGHT, REAR_RIGHT, REAR_LEFT}, 0, 8, ORDER_GRB};
    Rgb out[40];
    uint16_t ma = 0;
    compose(c, layout, {255, 255, 0}, out, 40, &ma);
    CHECK(ma == 40 * 60 + 40);                   // 40 pixels at full white
    compose(c, layout, {255, 255, 1000}, out, 40, &ma);
    CHECK(ma <= 1000 && ma > 900);
    CHECK(out[0].r == out[0].g && out[0].g == out[0].b);   // still white
}

static void testTiming() {
    SpiTiming t;
    CHECK(chooseTiming(72000000, t));   // Bluepill APB2
    CHECK(t.spiHz == 2250000 && t.prescalerBits == 4 && t.subBits == 3 && t.high0 == 1 && t.high1 == 2);
    CHECK(chooseTiming(96000000, t));   // Blackpill at 96 MHz
    CHECK(t.spiHz == 3000000 && t.subBits == 3);
    CHECK(chooseTiming(100000000, t));  // Blackpill at 100 MHz
    CHECK(t.spiHz == 3125000);
    CHECK(chooseTiming(84000000, t));
    for (uint32_t pclk : {36000000u, 48000000u, 64000000u, 72000000u, 84000000u, 96000000u, 100000000u}) {
        CHECK(chooseTiming(pclk, t));
        CHECK(t.t0hNs >= 200 && t.t0hNs <= 500 && t.t1hNs >= 580 && t.t1hNs <= 1000);
        CHECK(t.bitNs >= 900 && t.bitNs <= 1700);
        CHECK((uint64_t)t.resetBytes * 8 * 1000000 / t.spiHz >= 300);
    }
    CHECK(!chooseTiming(2000000, t));   // far too slow
}

// Reads the SPI stream back into colour bytes, checking each bit's high time.
static bool decode(const uint8_t *buf, size_t pixels, const SpiTiming &t, uint8_t *bytes) {
    size_t bit = 8;
    auto get = [&](size_t i) { return (buf[i >> 3] >> (7 - (i & 7))) & 1; };
    if (buf[0] != 0) return false;
    for (size_t k = 0; k < pixels * 3; k++) {
        uint8_t v = 0;
        for (int b = 0; b < 8; b++) {
            uint8_t high = 0;
            bool ended = false;
            for (uint8_t s = 0; s < t.subBits; s++, bit++) {
                if (get(bit)) {
                    if (ended) return false;   // high after low inside one bit
                    high++;
                } else {
                    ended = true;
                }
            }
            if (high == t.high1) v = (uint8_t)(v << 1 | 1);
            else if (high == t.high0) v = (uint8_t)(v << 1);
            else return false;
        }
        bytes[k] = v;
    }
    return true;
}

static void testEncodeRoundTrip() {
    const Rgb px[3] = {{0x12, 0x34, 0x56}, {0xFF, 0x00, 0x80}, {0x01, 0xFE, 0x7F}};
    for (uint32_t pclk : {72000000u, 96000000u, 100000000u, 16000000u}) {
        SpiTiming t;
        CHECK(chooseTiming(pclk, t));
        uint8_t buf[200];
        const size_t len = encode(px, 3, ORDER_GRB, t, buf, sizeof buf);
        CHECK(len == encodedSize(3, t));
        uint8_t bytes[9];
        CHECK(decode(buf, 3, t, bytes));
        CHECK(bytes[0] == 0x34 && bytes[1] == 0x12 && bytes[2] == 0x56);   // GRB
        CHECK(bytes[3] == 0x00 && bytes[4] == 0xFF && bytes[5] == 0x80);
        CHECK(bytes[6] == 0xFE && bytes[7] == 0x01 && bytes[8] == 0x7F);
        for (size_t i = len - t.resetBytes; i < len; i++) CHECK(buf[i] == 0);   // reset: line low
        encode(px, 1, ORDER_RGB, t, buf, sizeof buf);
        CHECK(decode(buf, 1, t, bytes) && bytes[0] == 0x12 && bytes[1] == 0x34);
    }
    SpiTiming t;
    chooseTiming(72000000, t);
    uint8_t small[10];
    CHECK(encode(px, 3, ORDER_GRB, t, small, sizeof small) == 0);   // does not overrun
}

int main() {
    testBootThenIdle();
    testSafetyLostOnlyAfterGrace();
    testEstopAndRelease();
    testEstopBeatsEverything();
    testHoverboardEstopFlag();
    testFaults();
    testLiftDirection();
    testDrivingDirectionTurnAndBrake();
    testManualTeleopWithoutMission();
    testPausedAndFleetHold();
    testDockingAndDone();
    testOlderPiSoftware();
    testNoPi();
    testBatteryTags();
    testSystemSlots();
    testLiftSlotDarkUntilSeen();
    testForcedScene();
    testSceneNames();
    testRingCoversEveryPixelOnce();
    testIdleLooks();
    testEstopLooks();
    testDrivingLooks();
    testLiftBeaconMovesBothWays();
    testSystemBar();
    testEveryScenePaints();
    testWave();
    testGamma();
    testComposeOrderFlipAndLevels();
    testCurrentCap();
    testTiming();
    testEncodeRoundTrip();
    if (failures) {
        std::printf("lights: %d check(s) failed\n", failures);
        return 1;
    }
    std::printf("lights: all checks passed\n");
    return 0;
}

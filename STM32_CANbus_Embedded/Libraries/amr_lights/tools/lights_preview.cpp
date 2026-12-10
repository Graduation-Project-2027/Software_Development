// Renders every light scene with the firmware's own effect code and writes them as JSON for
// tools/preview.html, so the effects can be seen without the strips. From Libraries/amr_lights:
//   python tools/make_preview.py            (compiles this, writes lights_preview.html)
#include <cstdio>
#include <cstring>

#include "lights_model.h"
#include "lights_render.h"

using namespace lights;

namespace {

constexpr uint32_t FRAME_MS = 40;   // 25 frames per second
constexpr uint32_t LENGTH_MS = 4800;

struct Demo {
    const char *name, *title, *text;
    Look look;
    void (*system)(Slot *s);
};

void healthy(Slot *s) {
    for (uint8_t i = 0; i < SLOT_COUNT; i++) s[i] = {C_GREEN, PAT_STEADY};
    s[SLOT_NODE] = {C_TEAL, PAT_FLASH};
}
void estop(Slot *s) {
    healthy(s);
    s[SLOT_SAFETY] = {C_RED, PAT_STEADY};
    s[SLOT_DRIVE] = {C_AMBER, PAT_STEADY};
    s[SLOT_BATTERY] = {C_OFF, PAT_OFF};
}
void safetyLost(Slot *s) {
    healthy(s);
    s[SLOT_SAFETY] = {C_RED, PAT_BLINK_FAST};
}
void fault(Slot *s) {
    healthy(s);
    s[SLOT_DRIVE] = {C_RED, PAT_STEADY};
}
void lifting(Slot *s) {
    healthy(s);
    s[SLOT_LIFT] = {C_BLUE, PAT_BREATHE};
}
void driving(Slot *s) {
    healthy(s);
    s[SLOT_DRIVE] = {C_CYAN, PAT_STEADY};
}
void noPi(Slot *s) {
    healthy(s);
    s[SLOT_PI] = {C_RED, PAT_BLINK_SLOW};
}
void degraded(Slot *s) {
    healthy(s);
    s[SLOT_PI] = {C_AMBER, PAT_STEADY};
    s[SLOT_IMU] = {C_AMBER, PAT_BLINK_FAST};
    s[SLOT_BATTERY] = {C_YELLOW, PAT_STEADY};
}
void batteryLow(Slot *s) {
    healthy(s);
    s[SLOT_BATTERY] = {C_RED, PAT_BLINK_SLOW};
}
void forced(Slot *s) {
    healthy(s);
    s[SLOT_NODE] = {C_WHITE, PAT_STEADY};
}

Look look(Scene scene, TagColor tag = TAG_READY, int8_t direction = 1, int8_t turn = 0, bool brake = false,
          uint8_t speed = 120) {
    Look l;
    l.scene = scene;
    l.since = 0;
    l.tag = tag;
    l.direction = direction;
    l.turn = turn;
    l.brake = brake;
    l.speed = speed;
    return l;
}

const Demo DEMOS[] = {
    {"idle", "Idle, ready", "Dim white at the front and dim red at the back, so you can always tell the ends apart. The inner pixel of each bar breathes green: ready for a mission.", look(SCENE_IDLE), healthy},
    {"boot", "Power-up", "A white sweep from the centre outwards for 1.5 s while the node starts. The system bar does the same.", look(SCENE_BOOT), healthy},
    {"no_pi", "Waiting for the Pi", "No BODY_CMD from the Pi: parking lights with a slow blue breath on the inner pixels. The Pi pixel of the system bar blinks red once the Pi was seen and then lost.", look(SCENE_NO_PI), noPi},
    {"driving", "Driving forward", "White headlights at the end that leads, tail lights at the other. The headlights get brighter with speed.", look(SCENE_DRIVING, TAG_NONE, 1, 0, false, 200), driving},
    {"turn_left", "Turning left", "Amber sequential turn signal on the outer half of both left bars, filling outwards. It comes from the measured wheel speeds, so it also shows when spinning on the spot.", look(SCENE_DRIVING, TAG_NONE, 1, 1, false, 120), driving},
    {"brake", "Braking or stopped on the way", "Speed dropping fast, or the mission waits with the wheels stopped: full red tail lights.", look(SCENE_DRIVING, TAG_NONE, 1, 0, true, 0), driving},
    {"reverse", "Reversing", "Driving backwards swaps the ends: the rear bars turn white and lead, the front bars show red.", look(SCENE_DRIVING, TAG_NONE, -1, 0, false, 80), driving},
    {"carrying", "Driving with a rack on board", "The inner pixel of every bar turns blue while a rack is on the lift.", look(SCENE_DRIVING, TAG_CARRYING, 1, 0, false, 100), driving},
    {"docking", "Docking under a rack", "Slow, precise moves: dim white with a cyan scanner at the leading end.", look(SCENE_DOCKING, TAG_NONE, 1, 0, false, 30), driving},
    {"lifting", "Lifting", "An amber beacon runs clockwise round the robot while the lift goes up (buzzer beeps fast).", look(SCENE_LIFTING, TAG_CARRYING), lifting},
    {"lowering", "Lowering", "The same beacon runs anticlockwise while the lift goes down.", look(SCENE_LOWERING, TAG_CARRYING), lifting},
    {"paused", "Paused or held by fleet traffic", "Amber breathing on all bars. Held by another robot: the inner pixel blinks white.", look(SCENE_PAUSED, TAG_HOLD), healthy},
    {"done", "Mission finished", "Green chase outwards for a few seconds, then back to idle.", look(SCENE_DONE), healthy},
    {"estop", "E-stop", "First second: 10 Hz red strobe. Then a double flash, left and right taking turns, over dim red that never goes fully dark. The safety pixel shows the cause: steady red for the button, slow blink for the host watchdog, magenta for a stop from the Pi.", look(SCENE_ESTOP), estop},
    {"released", "E-stop released", "A green sweep outwards, then normal lights.", look(SCENE_RELEASED), healthy},
    {"fault", "Fault", "Slow red breathing: mission error, motor error from the hoverboard board, or a lift fault.", look(SCENE_FAULT), fault},
    {"safety_lost", "E-stop controller silent", "No SAFETY_STATUS frames, so nobody can say whether the e-stop works: red and amber swapping sides. Only on a node other than BODY.", look(SCENE_SAFETY_LOST), safetyLost},
    {"battery_low", "Battery low", "Idle with the inner pixels blinking amber (below 20 %); below 10 % they blink red fast in every scene.", look(SCENE_IDLE, TAG_BATTERY_LOW), batteryLow},
    {"degraded", "Pi running, something missing", "System bar: Pi pixel amber (a lidar, localisation or odometry missing), IMU blinking amber while it measures the gyro bias, battery yellow below 50 %.", look(SCENE_IDLE), degraded},
    {"test", "lights test", "Console command: red, green, blue and white on every pixel, then a rainbow. A pixel that misses a colour is bad, or its joint is.", look(SCENE_TEST), forced},
    {"identify", "lights id", "Console command: one colour per bar, pixel 0 blinking white. Shows the chain order and which end of each bar is wired as inner.", look(SCENE_IDENTIFY), forced},
};

}  // namespace

int main() {
    std::printf("{\"frameMs\":%u,\"n\":8,\"slots\":[", (unsigned)FRAME_MS);
    for (uint8_t i = 0; i < SLOT_COUNT; i++) std::printf("%s\"%s\"", i ? "," : "", slotName(i));
    std::printf("],\"scenes\":[\n");
    bool first = true;
    for (const Demo &d : DEMOS) {
        std::printf("%s{\"name\":\"%s\",\"title\":\"%s\",\"text\":\"%s\",\"frames\":[", first ? "" : ",\n", d.name,
                    d.title, d.text);
        first = false;
        Slot slots[SLOT_COUNT];
        d.system(slots);
        for (uint32_t t = 0; t < LENGTH_MS; t += FRAME_MS) {
            Canvas c;
            c.n = 8;
            c.clear();
            renderSystem(slots, t, c);
            renderBody(d.look, t, c);
            std::printf("%s\"", t ? "," : "");
            for (uint8_t b = 0; b < BAR_COUNT; b++)
                for (uint8_t i = 0; i < c.n; i++) std::printf("%02x%02x%02x", c.px[b][i].r, c.px[b][i].g, c.px[b][i].b);
            std::printf("\"");
        }
        std::printf("]}");
    }
    std::printf("\n]}\n");
    return 0;
}

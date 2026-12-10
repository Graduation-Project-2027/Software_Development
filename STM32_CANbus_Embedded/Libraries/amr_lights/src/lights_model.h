/*
 * What the lights know about the robot, and which scene they show (no hardware access; time in ms).
 *
 * BusView decodes the CAN frames the node sees, including the ones it sends itself, so the same code
 * works on whichever node the NeoPixels end up on. Director turns that into a scene for the four body
 * bars (Look) and one status per pixel of the system bar (Slot).
 *
 * Body scenes, highest priority first:
 *   TEST / IDENTIFY   started from the console ("lights test", "lights id")
 *   BOOT              first 1.5 s after power-up
 *   ESTOP             e-stop latched (SAFETY_STATUS, or the hoverboard reports it)
 *   SAFETY_LOST       no SAFETY_STATUS: nobody can tell whether the e-stop works
 *   FAULT             mission error, drive fault or lift fault
 *   LIFTING/LOWERING  lift moving or the mission is lifting / putting a rack down
 *   RELEASED          1.5 s after the e-stop is released
 *   PAUSED            mission paused, or held by fleet traffic control
 *   DOCKING           driving under a rack
 *   DRIVING           wheels turning, or a mission is driving (brake lights while it waits)
 *   DONE              mission finished
 *   NO_PI             no BODY_CMD from the Pi
 *   IDLE              ready
 */
#pragma once

#include <stdint.h>

namespace lights {

// ---------------------------------------------------------------- CAN frames (Hoverboard_Firmware/docs/hoverboard_can.dbc)
namespace bus {
constexpr uint16_t ID_ESTOP          = 0x010;
constexpr uint16_t ID_SAFETY_STATUS  = 0x011;
constexpr uint16_t ID_BODY_CMD       = 0x020;
constexpr uint16_t ID_LIFT_STATUS    = 0x022;
constexpr uint16_t ID_IMU_ACCEL      = 0x2A2;
constexpr uint16_t ID_HB_MOTION_BASE = 0x280;
constexpr uint16_t ID_HB_STATUS_BASE = 0x380;
}  // namespace bus

// BODY_CMD byte 0 (stack light mode), the only robot state older Pi software sends.
enum LightMode : uint8_t { MODE_IDLE = 0, MODE_MOVING = 1, MODE_PAUSED = 2, MODE_FAULT = 3 };

// BODY_CMD byte 2: what the mission is doing. 0 = not sent (older Pi software): derived from byte 0.
enum Phase : uint8_t {
    PHASE_UNKNOWN  = 0,
    PHASE_IDLE     = 1,
    PHASE_DRIVING  = 2,   // driving to a rack, a drop zone or the dock
    PHASE_DOCKING  = 3,   // centring under a rack, or pushing a rack into its slot
    PHASE_LIFTING  = 4,
    PHASE_LOWERING = 5,   // putting a rack down
    PHASE_PAUSED   = 6,
    PHASE_ERROR    = 7,
    PHASE_DONE     = 8,   // mission finished (sent for a few seconds)
    PHASE_MANUAL   = 9,   // driven from the GUI joystick
    PHASE_COUNT
};

// BODY_CMD byte 3.
constexpr uint8_t FLAG_CARRYING   = 0x01;   // a rack is on the lift
constexpr uint8_t FLAG_FLEET_HOLD = 0x02;   // waiting for another robot

// BODY_CMD byte 4: health of the Pi software. Bit 7 says the other bits are filled in.
constexpr uint8_t HEALTH_MISSION   = 0x01;  // mission manager running (set by the CAN bridge)
constexpr uint8_t HEALTH_LIDARS    = 0x02;  // every lidar publishing
constexpr uint8_t HEALTH_LOCALISED = 0x04;  // map -> robot transform available
constexpr uint8_t HEALTH_ODOM      = 0x08;  // fused odometry publishing
constexpr uint8_t HEALTH_VALID     = 0x80;
constexpr uint8_t HEALTH_ALL       = HEALTH_MISSION | HEALTH_LIDARS | HEALTH_LOCALISED | HEALTH_ODOM;

// LIFT_STATUS byte 0.
enum LiftState : uint8_t { LIFT_UNHOMED = 0, LIFT_HOMING = 1, LIFT_IDLE = 2, LIFT_MOVING = 3, LIFT_FAULT = 4 };

// SAFETY_STATUS cause (byte 0 bits 4-6).
enum Cause : uint8_t { CAUSE_NONE = 0, CAUSE_HOST_REQUEST = 1, CAUSE_BUTTON = 2, CAUSE_HOST_TIMEOUT = 3 };

// IMU_ACCEL byte 6.
constexpr uint8_t IMU_OK = 0x01, IMU_GYRO_CAL = 0x02;

// HB_STATUS byte 5.
constexpr uint8_t HB_ESTOP = 0x08, HB_BATTERY_LOW = 0x20, HB_TEMP_WARNING = 0x40;

const char *phaseName(uint8_t p);

struct Seen {
    bool seen = false;
    uint32_t at = 0;
    void mark(uint32_t now) {
        seen = true;
        at = now;
    }
    bool fresh(uint32_t now, uint32_t timeoutMs) const { return seen && now - at <= timeoutMs; }
};

// ---------------------------------------------------------------- decoded bus state
class BusView {
public:
    struct Config {
        uint8_t hoverboardNode;   // CAN_NODE_ID of the hoverboard board
    };

    explicit BusView(const Config &cfg) : cfg_(cfg) {}

    // Every frame the node receives (received = true) or sends itself (false; does not count as bus
    // traffic). Frames the lights do not use are ignored. The BODY node also passes its own
    // SAFETY_STATUS every loop, so the e-stop shows even while its CAN controller is down.
    void onFrame(uint16_t id, const uint8_t *data, uint8_t len, uint32_t now, bool received);

    struct Safety {
        Seen rx;
        bool active = false, power = false, button = false;
        uint8_t cause = 0;
    } safety;
    struct Pi {
        Seen rx;
        uint8_t mode = 0, buzzer = 0, phase = PHASE_UNKNOWN, flags = 0, health = 0;
        bool extended = false;   // sent the phase, flags and health bytes
        uint8_t effectivePhase() const;
    } pi;
    struct Motion {
        Seen rx;
        int16_t rpmLeft = 0, rpmRight = 0;
    } motion;
    struct Drive {
        Seen rx;
        uint16_t batteryCentiV = 0;
        uint8_t batteryPercent = 0, errLeft = 0, errRight = 0, flags = 0;
    } drive;
    struct Lift {
        Seen rx;
        uint8_t state = 0, flags = 0, fault = 0;
        int16_t position = 0;     // [0.1 mm] above home
        int8_t direction = 0;     // +1 going up, -1 going down, 0 still (from the position)
        int16_t lastPosition = 0;
    } lift;
    struct Imu {
        Seen rx;
        uint8_t status = 0;
    } imu;
    Seen anyFrame;
    uint32_t frames = 0;

private:
    Config cfg_;
};

// ---------------------------------------------------------------- what the node's own CAN controller says
struct CanHealth {
    bool ready = false;     // controller initialised and in normal mode
    bool passive = false;   // error-passive or warning level reached
    bool busOff = false;
};

// ---------------------------------------------------------------- scenes
enum Scene : uint8_t {
    SCENE_OFF,
    SCENE_BOOT,
    SCENE_TEST,
    SCENE_IDENTIFY,
    SCENE_ESTOP,
    SCENE_SAFETY_LOST,
    SCENE_FAULT,
    SCENE_LIFTING,
    SCENE_LOWERING,
    SCENE_RELEASED,
    SCENE_PAUSED,
    SCENE_DOCKING,
    SCENE_DRIVING,
    SCENE_DONE,
    SCENE_NO_PI,
    SCENE_IDLE,
    SCENE_COUNT
};

const char *sceneName(uint8_t s);
bool sceneFromName(const char *name, Scene &out);

enum TagColor : uint8_t { TAG_NONE, TAG_READY, TAG_CARRYING, TAG_MANUAL, TAG_HOLD, TAG_BATTERY_LOW, TAG_BATTERY_CRITICAL };

// Everything the body renderer needs.
struct Look {
    Scene scene = SCENE_BOOT;
    uint32_t since = 0;        // when this scene started
    int8_t direction = 1;      // +1: front bars lead (driving forward), -1: rear bars lead
    int8_t turn = 0;           // +1 turning left (anticlockwise), -1 right, 0 straight
    bool brake = false;
    uint8_t speed = 0;         // 0..255 share of the fast speed
    TagColor tag = TAG_NONE;   // inner pixels of each bar
    uint8_t cause = 0;         // e-stop cause, for ESTOP
};

// System bar: one pixel per subsystem.
enum SlotIndex : uint8_t { SLOT_NODE, SLOT_CAN, SLOT_PI, SLOT_SAFETY, SLOT_DRIVE, SLOT_BATTERY, SLOT_LIFT, SLOT_IMU, SLOT_COUNT };
enum Pattern : uint8_t { PAT_OFF, PAT_STEADY, PAT_BLINK_SLOW, PAT_BLINK_FAST, PAT_BREATHE, PAT_FLASH };
enum SlotColor : uint8_t { C_OFF, C_GREEN, C_AMBER, C_RED, C_BLUE, C_CYAN, C_MAGENTA, C_WHITE, C_TEAL, C_YELLOW };

struct Slot {
    SlotColor color = C_OFF;
    Pattern pattern = PAT_OFF;
    bool operator==(const Slot &o) const { return color == o.color && pattern == o.pattern; }
};

const char *slotName(uint8_t i);
const char *slotColorName(uint8_t c);
const char *patternName(uint8_t p);

class Director {
public:
    struct Config {
        uint32_t safetyTimeoutMs;   // SAFETY_STATUS older than this: SAFETY_LOST
        uint32_t piTimeoutMs;       // BODY_CMD older than this: NO_PI
        uint32_t driveTimeoutMs;    // HB_STATUS
        uint32_t motionTimeoutMs;   // HB_MOTION
        uint32_t liftTimeoutMs;     // LIFT_STATUS
        uint32_t imuTimeoutMs;      // IMU_ACCEL
        uint32_t graceMs;           // after power-up, missing sources are "waiting", not "lost"
        uint32_t bootMs;            // boot animation
        uint32_t releasedMs;        // "e-stop released" animation
        int16_t stillRpm;           // wheels at or below this count as still
        int16_t turnOnRpm;          // half the wheel speed difference that shows a turn signal...
        int16_t turnOffRpm;         // ...and the one that ends it
        uint32_t turnHoldMs;        // keep the turn signal this long after the turn
        int16_t brakeDropRpm;       // speed falling by this much within 100 ms shows the brake light...
        uint32_t brakeHoldMs;       // ...for this long
        int16_t fastRpm;            // wheel speed shown as full speed
        uint8_t batteryLowPercent;
        uint8_t batteryCriticalPercent;
    };

    explicit Director(const Config &cfg) : cfg_(cfg) {}

    void begin(uint32_t now);
    void update(uint32_t now, const BusView &v, const CanHealth &can);

    // Console: show a scene for a while (TEST, IDENTIFY or any other, for a demo).
    void force(Scene s, uint32_t now, uint32_t durationMs);
    void release() { forced_ = false; }
    bool forced() const { return forced_; }

    const Look &look() const { return look_; }
    const Slot &slot(uint8_t i) const { return slots_[i]; }
    const char *reason() const { return reason_; }   // why this scene, for the console

private:
    void setScene(Scene s, uint32_t now, const char *why);
    void trackMotion(uint32_t now, const BusView &v);
    void updateSlots(uint32_t now, const BusView &v, const CanHealth &can);

    Config cfg_;
    Look look_;
    Slot slots_[SLOT_COUNT];
    const char *reason_ = "";
    uint32_t bootAt_ = 0;
    bool forced_ = false;
    Scene forcedScene_ = SCENE_TEST;
    uint32_t forcedUntil_ = 0;
    bool wasEstop_ = false;
    uint32_t releasedAt_ = 0;
    bool releasedPending_ = false;
    // motion tracking
    int16_t lastSpeed_ = 0;
    uint32_t lastSpeedAt_ = 0;
    uint32_t turnUntil_ = 0, brakeUntil_ = 0;
    bool piEverSeen_ = false;
};

}  // namespace lights

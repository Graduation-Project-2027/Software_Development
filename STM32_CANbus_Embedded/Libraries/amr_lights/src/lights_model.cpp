#include "lights_model.h"

#include <string.h>

namespace lights {

namespace {

int16_t le16(const uint8_t *p) { return (int16_t)(p[0] | (p[1] << 8)); }

int16_t absI(int v) { return (int16_t)(v < 0 ? -v : v); }

bool before(uint32_t now, uint32_t until) { return (int32_t)(now - until) < 0; }

const char *const SCENE_NAMES[SCENE_COUNT] = {
    "off",   "boot",     "test",   "identify", "estop",   "safety_lost", "fault", "lifting",
    "lowering", "released", "paused", "docking", "driving", "done",        "no_pi", "idle",
};

const char *const PHASE_NAMES[PHASE_COUNT] = {
    "unknown", "idle", "driving", "docking", "lifting", "lowering", "paused", "error", "done", "manual",
};

}  // namespace

const char *phaseName(uint8_t p) { return p < PHASE_COUNT ? PHASE_NAMES[p] : "?"; }

const char *sceneName(uint8_t s) { return s < SCENE_COUNT ? SCENE_NAMES[s] : "?"; }

bool sceneFromName(const char *name, Scene &out) {
    for (uint8_t i = 0; i < SCENE_COUNT; i++) {
        if (!strcmp(name, SCENE_NAMES[i])) {
            out = (Scene)i;
            return true;
        }
    }
    return false;
}

const char *slotName(uint8_t i) {
    static const char *const names[SLOT_COUNT] = {"node", "can", "pi", "safety", "drive", "battery", "lift", "imu"};
    return i < SLOT_COUNT ? names[i] : "?";
}

const char *slotColorName(uint8_t c) {
    static const char *const names[] = {"off", "green", "amber", "red", "blue", "cyan", "magenta", "white", "teal", "yellow"};
    return c < sizeof names / sizeof names[0] ? names[c] : "?";
}

const char *patternName(uint8_t p) {
    static const char *const names[] = {"off", "steady", "slow blink", "fast blink", "breathing", "heartbeat"};
    return p < sizeof names / sizeof names[0] ? names[p] : "?";
}

// ---------------------------------------------------------------- BusView

uint8_t BusView::Pi::effectivePhase() const {
    if (extended && phase != PHASE_UNKNOWN) return phase;
    switch (mode) {
        case MODE_MOVING: return PHASE_DRIVING;
        case MODE_PAUSED: return PHASE_PAUSED;
        case MODE_FAULT:  return PHASE_ERROR;
        default:          return PHASE_IDLE;
    }
}

void BusView::onFrame(uint16_t id, const uint8_t *d, uint8_t len, uint32_t now, bool received) {
    if (received) {
        anyFrame.mark(now);
        frames++;
    }
    if (id == bus::ID_SAFETY_STATUS) {
        if (len < 1) return;
        safety.active = d[0] & 0x01;
        safety.power = d[0] & 0x02;
        safety.button = d[0] & 0x04;
        safety.cause = (d[0] >> 4) & 0x07;
        safety.rx.mark(now);
    } else if (id == bus::ID_BODY_CMD) {
        if (len < 2) return;
        pi.mode = d[0];
        pi.buzzer = d[1];
        pi.extended = len >= 5;
        pi.phase = pi.extended && d[2] < PHASE_COUNT ? d[2] : (uint8_t)PHASE_UNKNOWN;
        pi.flags = pi.extended ? d[3] : 0;
        pi.health = pi.extended ? d[4] : 0;
        pi.rx.mark(now);
    } else if (id == bus::ID_LIFT_STATUS) {
        if (len < 7) return;
        const int16_t pos = le16(&d[2]);
        lift.state = d[0];
        lift.flags = d[1];
        lift.fault = d[6];
        if (lift.state == LIFT_HOMING) {
            lift.direction = -1;
        } else if (lift.state != LIFT_MOVING) {
            lift.direction = 0;
        } else if (lift.rx.seen) {
            const int delta = pos - lift.lastPosition;
            if (delta >= 2) lift.direction = 1;
            else if (delta <= -2) lift.direction = -1;
        }
        lift.position = pos;
        lift.lastPosition = pos;
        lift.rx.mark(now);
    } else if (id == bus::ID_IMU_ACCEL) {
        if (len < 7) return;
        imu.status = d[6];
        imu.rx.mark(now);
    } else if (id == bus::ID_HB_MOTION_BASE + cfg_.hoverboardNode) {
        if (len < 4) return;
        motion.rpmLeft = le16(&d[0]);
        motion.rpmRight = le16(&d[2]);
        motion.rx.mark(now);
    } else if (id == bus::ID_HB_STATUS_BASE + cfg_.hoverboardNode) {
        if (len < 6) return;
        drive.batteryCentiV = (uint16_t)(d[0] | (d[1] << 8));
        drive.batteryPercent = d[2];
        drive.errLeft = d[4] & 0x0F;
        drive.errRight = d[4] >> 4;
        drive.flags = d[5];
        drive.rx.mark(now);
    }
}

// ---------------------------------------------------------------- Director

void Director::begin(uint32_t now) {
    bootAt_ = now;
    look_ = Look();
    look_.since = now;
    forced_ = false;
    wasEstop_ = releasedPending_ = false;
    turnUntil_ = brakeUntil_ = 0;
    lastSpeed_ = 0;
    lastSpeedAt_ = now;
    piEverSeen_ = false;
    for (Slot &s : slots_) s = Slot();
}

void Director::force(Scene s, uint32_t now, uint32_t durationMs) {
    forced_ = true;
    forcedScene_ = s;
    forcedUntil_ = now + durationMs;
}

void Director::setScene(Scene s, uint32_t now, const char *why) {
    if (s != look_.scene) {
        look_.scene = s;
        look_.since = now;
    }
    reason_ = why;
}

void Director::trackMotion(uint32_t now, const BusView &v) {
    if (!v.motion.rx.fresh(now, cfg_.motionTimeoutMs)) {
        look_.speed = 0;
        look_.turn = 0;
        look_.brake = true;
        lastSpeed_ = 0;
        lastSpeedAt_ = now;
        return;
    }
    const int left = v.motion.rpmLeft, right = v.motion.rpmRight;
    const int speed = (left + right) / 2;   // forward, rpm
    const int turn = (right - left) / 2;    // positive: anticlockwise (left)
    if (absI(speed) > cfg_.stillRpm) look_.direction = speed > 0 ? 1 : -1;

    const int share = absI(speed) * 255 / (cfg_.fastRpm > 0 ? cfg_.fastRpm : 1);
    look_.speed = (uint8_t)(share > 255 ? 255 : share);

    if (turn >= cfg_.turnOnRpm) {
        look_.turn = 1;
        turnUntil_ = now + cfg_.turnHoldMs;
    } else if (turn <= -cfg_.turnOnRpm) {
        look_.turn = -1;
        turnUntil_ = now + cfg_.turnHoldMs;
    } else if (look_.turn != 0 && turn * look_.turn >= cfg_.turnOffRpm) {
        turnUntil_ = now + cfg_.turnHoldMs;   // still turning the same way, just less
    }
    if (look_.turn != 0 && !before(now, turnUntil_)) look_.turn = 0;

    if (now - lastSpeedAt_ >= 100) {
        if (absI(lastSpeed_) - absI(speed) >= cfg_.brakeDropRpm) brakeUntil_ = now + cfg_.brakeHoldMs;
        lastSpeed_ = (int16_t)speed;
        lastSpeedAt_ = now;
    }
    const bool still = absI(left) <= cfg_.stillRpm && absI(right) <= cfg_.stillRpm;
    look_.brake = still || before(now, brakeUntil_);
}

void Director::update(uint32_t now, const BusView &v, const CanHealth &can) {
    trackMotion(now, v);
    updateSlots(now, v, can);

    const bool safetyFresh = v.safety.rx.fresh(now, cfg_.safetyTimeoutMs);
    const bool driveFresh = v.drive.rx.fresh(now, cfg_.driveTimeoutMs);
    const bool piFresh = v.pi.rx.fresh(now, cfg_.piTimeoutMs);
    const bool liftFresh = v.lift.rx.fresh(now, cfg_.liftTimeoutMs);
    const bool motionFresh = v.motion.rx.fresh(now, cfg_.motionTimeoutMs);
    const bool pastGrace = now - bootAt_ >= cfg_.graceMs;
    if (piFresh) piEverSeen_ = true;

    const bool estopBody = safetyFresh && v.safety.active;
    const bool estop = estopBody || (driveFresh && (v.drive.flags & HB_ESTOP));
    if (estop) {
        wasEstop_ = true;
        releasedPending_ = false;
    } else if (wasEstop_) {
        wasEstop_ = false;
        releasedPending_ = true;
        releasedAt_ = now;
    }
    if (releasedPending_ && now - releasedAt_ >= cfg_.releasedMs) releasedPending_ = false;
    look_.cause = estopBody ? v.safety.cause : (uint8_t)CAUSE_NONE;

    const uint8_t phase = piFresh ? v.pi.effectivePhase() : (uint8_t)PHASE_UNKNOWN;
    const uint8_t flags = piFresh ? v.pi.flags : 0;

    // Inner pixels of every bar.
    if (driveFresh && v.drive.batteryPercent <= cfg_.batteryCriticalPercent) look_.tag = TAG_BATTERY_CRITICAL;
    else if (flags & FLAG_CARRYING) look_.tag = TAG_CARRYING;
    else if (phase == PHASE_MANUAL) look_.tag = TAG_MANUAL;
    else if (flags & FLAG_FLEET_HOLD) look_.tag = TAG_HOLD;
    else if (driveFresh && (v.drive.batteryPercent <= cfg_.batteryLowPercent || (v.drive.flags & HB_BATTERY_LOW)))
        look_.tag = TAG_BATTERY_LOW;
    else look_.tag = TAG_READY;

    if (forced_) {
        if (before(now, forcedUntil_)) {
            setScene(forcedScene_, now, "chosen from the console");
            return;
        }
        forced_ = false;
    }
    if (now - bootAt_ < cfg_.bootMs) return setScene(SCENE_BOOT, now, "starting up");
    if (estop)
        return setScene(SCENE_ESTOP, now, estopBody ? "e-stop latched" : "the hoverboard board reports its e-stop");
    if (!safetyFresh && pastGrace)
        return setScene(SCENE_SAFETY_LOST, now, "no SAFETY_STATUS (0x011) from the e-stop controller");

    if (piFresh && (phase == PHASE_ERROR || v.pi.mode == MODE_FAULT))
        return setScene(SCENE_FAULT, now, "the Pi reports a fault");
    if (driveFresh && (v.drive.errLeft || v.drive.errRight))
        return setScene(SCENE_FAULT, now, "hoverboard motor error");
    if (liftFresh && v.lift.state == LIFT_FAULT) return setScene(SCENE_FAULT, now, "lift fault");

    if (phase == PHASE_LIFTING) return setScene(SCENE_LIFTING, now, "mission is lifting a rack");
    if (phase == PHASE_LOWERING) return setScene(SCENE_LOWERING, now, "mission is putting a rack down");
    if (liftFresh && (v.lift.state == LIFT_MOVING || v.lift.state == LIFT_HOMING)) {
        if (v.lift.direction < 0) return setScene(SCENE_LOWERING, now, "lift going down");
        return setScene(SCENE_LIFTING, now, "lift moving");
    }

    if (releasedPending_) return setScene(SCENE_RELEASED, now, "e-stop released");

    if (phase == PHASE_PAUSED) return setScene(SCENE_PAUSED, now, "mission paused");
    if (flags & FLAG_FLEET_HOLD) return setScene(SCENE_PAUSED, now, "held by fleet traffic control");

    const bool moving = motionFresh && (absI(v.motion.rpmLeft) > cfg_.stillRpm || absI(v.motion.rpmRight) > cfg_.stillRpm);
    if (phase == PHASE_DOCKING) return setScene(SCENE_DOCKING, now, "docking");
    if (moving) return setScene(SCENE_DRIVING, now, phase == PHASE_MANUAL ? "driven from the GUI" : "wheels turning");
    if (phase == PHASE_DRIVING || phase == PHASE_MANUAL)
        return setScene(SCENE_DRIVING, now, "mission driving, wheels stopped");
    if (phase == PHASE_DONE) return setScene(SCENE_DONE, now, "mission finished");
    if (!piFresh)
        return setScene(SCENE_NO_PI, now, piEverSeen_ ? "BODY_CMD (0x020) stopped: Pi or CAN bridge down"
                                                      : "waiting for the Pi (no BODY_CMD yet)");
    setScene(SCENE_IDLE, now, "ready");
}

void Director::updateSlots(uint32_t now, const BusView &v, const CanHealth &can) {
    const bool pastGrace = now - bootAt_ >= cfg_.graceMs;
    const Slot waiting = {C_WHITE, PAT_BREATHE};
    auto set = [this](uint8_t i, SlotColor c, Pattern p) {
        slots_[i].color = c;
        slots_[i].pattern = p;
    };

    // This node.
    if (forced_) set(SLOT_NODE, C_WHITE, PAT_STEADY);
    else set(SLOT_NODE, C_TEAL, PAT_FLASH);

    // Its CAN controller.
    if (!can.ready) set(SLOT_CAN, C_RED, PAT_BLINK_FAST);
    else if (can.busOff) set(SLOT_CAN, C_RED, PAT_BLINK_SLOW);
    else if (can.passive) set(SLOT_CAN, C_AMBER, PAT_STEADY);
    else if (v.anyFrame.fresh(now, 500)) set(SLOT_CAN, C_GREEN, PAT_STEADY);
    else set(SLOT_CAN, C_GREEN, PAT_BREATHE);   // controller fine, nobody else talking

    // Pi software.
    if (v.pi.rx.fresh(now, cfg_.piTimeoutMs)) {
        const uint8_t h = v.pi.health;
        if (!v.pi.extended || !(h & HEALTH_VALID)) set(SLOT_PI, C_GREEN, PAT_STEADY);   // older Pi software
        else if (!(h & HEALTH_MISSION)) set(SLOT_PI, C_BLUE, PAT_STEADY);              // bridge only
        else if ((h & HEALTH_ALL) != HEALTH_ALL) set(SLOT_PI, C_AMBER, PAT_STEADY);
        else set(SLOT_PI, C_GREEN, PAT_STEADY);
    } else if (v.pi.rx.seen) {
        set(SLOT_PI, C_RED, PAT_BLINK_SLOW);
    } else {
        slots_[SLOT_PI] = pastGrace ? Slot{C_BLUE, PAT_BREATHE} : waiting;
    }

    // E-stop controller.
    const bool safetyFresh = v.safety.rx.fresh(now, cfg_.safetyTimeoutMs);
    if (!safetyFresh) {
        slots_[SLOT_SAFETY] = pastGrace || v.safety.rx.seen ? Slot{C_RED, PAT_BLINK_FAST} : waiting;
    } else if (v.safety.active) {
        if (v.safety.cause == CAUSE_HOST_TIMEOUT) set(SLOT_SAFETY, C_RED, PAT_BLINK_SLOW);
        else if (v.safety.cause == CAUSE_HOST_REQUEST) set(SLOT_SAFETY, C_MAGENTA, PAT_STEADY);
        else set(SLOT_SAFETY, C_RED, PAT_STEADY);   // button
    } else {
        set(SLOT_SAFETY, v.safety.power ? C_GREEN : C_AMBER, v.safety.power ? PAT_STEADY : PAT_BLINK_SLOW);
    }

    // Hoverboard board.
    const bool driveFresh = v.drive.rx.fresh(now, cfg_.driveTimeoutMs);
    const bool poweredOff = safetyFresh && (v.safety.active || !v.safety.power);
    if (!driveFresh) {
        if (poweredOff) set(SLOT_DRIVE, C_AMBER, PAT_STEADY);   // relay open on purpose
        else slots_[SLOT_DRIVE] = pastGrace || v.drive.rx.seen ? Slot{C_RED, PAT_BLINK_SLOW} : waiting;
    } else if (v.drive.errLeft || v.drive.errRight) {
        set(SLOT_DRIVE, C_RED, PAT_STEADY);
    } else if (v.drive.flags & HB_TEMP_WARNING) {
        set(SLOT_DRIVE, C_AMBER, PAT_BLINK_SLOW);
    } else if (v.motion.rx.fresh(now, cfg_.motionTimeoutMs) &&
               (absI(v.motion.rpmLeft) > cfg_.stillRpm || absI(v.motion.rpmRight) > cfg_.stillRpm)) {
        set(SLOT_DRIVE, C_CYAN, PAT_STEADY);
    } else {
        set(SLOT_DRIVE, C_GREEN, PAT_STEADY);
    }

    // Battery (measured by the hoverboard board).
    if (!driveFresh) set(SLOT_BATTERY, C_OFF, PAT_OFF);
    else if (v.drive.batteryPercent <= cfg_.batteryCriticalPercent) set(SLOT_BATTERY, C_RED, PAT_BLINK_FAST);
    else if (v.drive.batteryPercent <= cfg_.batteryLowPercent || (v.drive.flags & HB_BATTERY_LOW))
        set(SLOT_BATTERY, C_RED, PAT_BLINK_SLOW);
    else if (v.drive.batteryPercent <= 50) set(SLOT_BATTERY, C_YELLOW, PAT_STEADY);
    else set(SLOT_BATTERY, C_GREEN, PAT_STEADY);

    // Lift (optional: dark until it reports once).
    if (!v.lift.rx.seen) set(SLOT_LIFT, C_OFF, PAT_OFF);
    else if (!v.lift.rx.fresh(now, cfg_.liftTimeoutMs)) set(SLOT_LIFT, C_RED, PAT_BLINK_SLOW);
    else {
        switch (v.lift.state) {
            case LIFT_FAULT:   set(SLOT_LIFT, C_RED, PAT_STEADY); break;
            case LIFT_UNHOMED: set(SLOT_LIFT, C_AMBER, PAT_STEADY); break;
            case LIFT_HOMING:  set(SLOT_LIFT, C_AMBER, PAT_BLINK_FAST); break;
            case LIFT_MOVING:  set(SLOT_LIFT, C_BLUE, PAT_BREATHE); break;
            default:           set(SLOT_LIFT, v.lift.position > 20 ? C_CYAN : C_GREEN, PAT_STEADY); break;
        }
    }

    // IMU (whichever node reads it).
    if (!v.imu.rx.fresh(now, cfg_.imuTimeoutMs)) {
        slots_[SLOT_IMU] = pastGrace || v.imu.rx.seen ? Slot{C_RED, PAT_BLINK_SLOW} : waiting;
    } else if (!(v.imu.status & IMU_OK)) {
        set(SLOT_IMU, C_RED, PAT_STEADY);
    } else if (!(v.imu.status & IMU_GYRO_CAL)) {
        set(SLOT_IMU, C_AMBER, PAT_BLINK_FAST);   // measuring the gyro bias: keep the robot still
    } else {
        set(SLOT_IMU, C_GREEN, PAT_STEADY);
    }
}

}  // namespace lights

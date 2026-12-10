"""What the robot's lights show for a mission state (no ROS imports, so it can be tested anywhere).

The values match amr_interfaces/msg/Indicator.msg and BODY_CMD in
Hoverboard_Firmware/docs/hoverboard_can.dbc. The NeoPixel firmware turns them into scenes
(STM32_CANbus_Embedded/Libraries/amr_lights).
"""

LIGHT_IDLE, LIGHT_MOVING, LIGHT_PAUSED, LIGHT_FAULT = 0, 1, 2, 3
BUZZER_OFF, BUZZER_SLOW, BUZZER_FAST = 0, 1, 2

PHASE_IDLE = 1
PHASE_DRIVING = 2
PHASE_DOCKING = 3
PHASE_LIFTING = 4
PHASE_LOWERING = 5
PHASE_PAUSED = 6
PHASE_ERROR = 7
PHASE_DONE = 8
PHASE_MANUAL = 9

FLAG_CARRYING = 0x01
FLAG_FLEET_HOLD = 0x02

HEALTH_LIDARS = 0x02
HEALTH_LOCALISED = 0x04
HEALTH_ODOM = 0x08

DONE_SHOW_S = 4.0       # how long "mission finished" shows
MANUAL_HOLD_S = 1.0     # joystick input this recent counts as manual driving
FRESH_S = 1.0           # a lidar / odometry message older than this counts as missing
POSE_FRESH_S = 2.0      # map -> base_footprint lookup

# Mission steps spent centring under a rack or pushing one into its slot.
DOCKING_STEPS = ("centering", "inserting")


def indication(state, step="", fleet_held=False, carrying=False,
               since_done=float("inf"), since_teleop=float("inf")):
    """(light, buzzer, phase, flags) for a mission state name (MissionState value)."""
    flags = (FLAG_CARRYING if carrying else 0) | (FLAG_FLEET_HOLD if fleet_held else 0)
    if state == "ERROR":
        return LIGHT_FAULT, BUZZER_OFF, PHASE_ERROR, flags
    if state == "PAUSED" or fleet_held:
        return LIGHT_PAUSED, BUZZER_OFF, PHASE_PAUSED, flags
    if state == "LIFTING":
        return LIGHT_MOVING, BUZZER_FAST, PHASE_LIFTING, flags
    if state == "DROPPING":
        return LIGHT_MOVING, BUZZER_FAST, PHASE_LOWERING, flags
    if state in ("RUNNING", "NAVIGATING", "RETURNING"):
        phase = PHASE_DOCKING if step in DOCKING_STEPS else PHASE_DRIVING
        return LIGHT_MOVING, BUZZER_OFF, phase, flags
    if state == "COMPLETED" or since_done < DONE_SHOW_S:
        return LIGHT_IDLE, BUZZER_OFF, PHASE_DONE, flags
    if since_teleop < MANUAL_HOLD_S:
        return LIGHT_IDLE, BUZZER_OFF, PHASE_MANUAL, flags
    return LIGHT_IDLE, BUZZER_OFF, PHASE_IDLE, flags


def health(scan_ages, odom_age, pose_age):
    """Pi health bits for the system light bar. scan_ages: seconds since each lidar's last scan
    (None = never), one entry per configured lidar."""
    h = 0
    if scan_ages and all(a is not None and a < FRESH_S for a in scan_ages):
        h |= HEALTH_LIDARS
    if pose_age is not None and pose_age < POSE_FRESH_S:
        h |= HEALTH_LOCALISED
    if odom_age is not None and odom_age < FRESH_S:
        h |= HEALTH_ODOM
    return h

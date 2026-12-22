"""AMR CAN protocol (hoverboard VARIANT_CAN, e-stop controller, IMU) and diff-drive kinematics.

Pure Python (no ROS imports) so it can be unit-tested off the robot.
The frame layout mirrors Hoverboard_Firmware/docs/hoverboard_can.dbc:
standard 11-bit IDs, little-endian payloads, n = CAN_NODE_ID of the board.
Every wheel value uses the firmware sign convention: positive = robot forward.
"""

import math
import struct
from dataclasses import dataclass

ESTOP_ID = 0x010
SAFETY_STATUS_ID = 0x011             # sent by the STM32F411 e-stop controller
BODY_CMD_ID = 0x020                  # stack light, buzzer and lights request (BODY and the NeoPixel node)
LIFT_CMD_ID = 0x021                  # lift command for the STM32F411
LIFT_STATUS_ID = 0x022               # lift state from the STM32F411
CMD_BASE = 0x200
ODOM_BASE = 0x180
MOTION_BASE = 0x280
STATUS_BASE = 0x380

_CMD = struct.Struct("<hh")          # rpm_left, rpm_right
_ODOM = struct.Struct("<ii")         # ticks_left, ticks_right
_MOTION = struct.Struct("<hhhh")     # rpm_left, rpm_right, current_left*100, current_right*100
_STATUS = struct.Struct("<HBbBBBB")  # batV*100, bat%, temp, err, flags, can_err, heartbeat
_SAFETY = struct.Struct("<BB")       # flags (bits 0-2) + cause (bits 4-6), heartbeat
_LIFT_CMD = struct.Struct("<BH")     # command, target [0.1 mm]
_LIFT_STATUS = struct.Struct("<BBhhBB")  # state, flags, position [0.1 mm], skew [0.1 mm], fault, heartbeat

# IMU (MPU9250). Sent by the Bluepill IMU node, or by the body controller while the IMU is wired to it;
# same frames and the same firmware code either way.
# Robot axes: x forward, y left, z up. 100 Hz, the magnetometer 20 Hz.
IMU_QUAT_ID = 0x2A0                  # w, x, y, z  [1/16384]
IMU_GYRO_ID = 0x2A1                  # x, y, z [mrad/s], u16 sample counter
IMU_ACCEL_ID = 0x2A2                 # x, y, z [mm/s^2], status, counter low byte
IMU_MAG_ID = 0x2A3                   # x, y, z [0.1 uT], counter low byte
IMU_IDS = (IMU_QUAT_ID, IMU_GYRO_ID, IMU_ACCEL_ID, IMU_MAG_ID)
IMU_CMD_ID = 0x2A8                   # Pi -> IMU: command, argument
IMU_CMD_GYRO_CAL = 1                 # measure the gyro bias again (robot still ~1 s)
IMU_CMD_MAG_CAL = 2                  # magnetometer calibration for `argument` seconds (0 = 30 s)
_IMU_VEC = struct.Struct("<hhh")
_IMU_QUAT = struct.Struct("<hhhh")

IMU_STATUS_OK = 0x01                 # sensor answering
IMU_STATUS_GYRO_CAL = 0x02           # gyro bias measured: orientation and rates usable
IMU_STATUS_MAG_OK = 0x04
IMU_STATUS_MAG_CAL = 0x08            # magnetometer offsets set in the firmware
IMU_STATUS_ACCEL_REF = 0x10          # sample used to correct tilt (acceleration near 1 g)

LIFT_STOP = 0
LIFT_GOTO = 1
LIFT_HOME = 2

LIFT_UNHOMED = 0
LIFT_HOMING = 1
LIFT_IDLE = 2
LIFT_MOVING = 3
LIFT_FAULT = 4

CAUSE_NONE = 0
CAUSE_HOST_REQUEST = 1
CAUSE_BUTTON = 2
CAUSE_HOST_TIMEOUT = 3

# BODY_CMD byte 0 (stack light) and byte 1 (buzzer)
LIGHT_IDLE = 0                       # green
LIGHT_MOVING = 1                     # green + blinking amber
LIGHT_PAUSED = 2                     # amber
LIGHT_FAULT = 3                      # red
BUZZER_OFF = 0
BUZZER_SLOW = 1                      # one short beep per second (travel alarm)
BUZZER_FAST = 2                      # 5 Hz beeping (lifting, warning)

# BODY_CMD byte 2: mission phase for the NeoPixel lights (STM32_CANbus_Embedded/Libraries/amr_lights)
PHASE_UNKNOWN = 0                    # not known: the lights use byte 0
PHASE_IDLE = 1
PHASE_DRIVING = 2
PHASE_DOCKING = 3                    # centring under a rack, pushing one into its slot
PHASE_LIFTING = 4
PHASE_LOWERING = 5
PHASE_PAUSED = 6
PHASE_ERROR = 7
PHASE_DONE = 8                       # mission finished (a few seconds)
PHASE_MANUAL = 9                     # GUI joystick
# BODY_CMD byte 3
FLAG_CARRYING = 0x01
FLAG_FLEET_HOLD = 0x02
# BODY_CMD byte 4: Pi software health, one pixel of the system light bar
HEALTH_MISSION = 0x01                # mission manager publishing /indicator (set by the bridge)
HEALTH_LIDARS = 0x02
HEALTH_LOCALISED = 0x04
HEALTH_ODOM = 0x08
HEALTH_VALID = 0x80

INT16_MIN = -32768
INT16_MAX = 32767


def cmd_id(node_id):
    return CMD_BASE + node_id


def odom_id(node_id):
    return ODOM_BASE + node_id


def motion_id(node_id):
    return MOTION_BASE + node_id


def status_id(node_id):
    return STATUS_BASE + node_id


@dataclass
class Status:
    battery_voltage: float
    battery_percent: int
    board_temperature: int
    error_left: int
    error_right: int
    motors_enabled: bool
    cmd_timeout: bool
    safe_state: bool
    estop_active: bool
    aux_input: bool
    battery_low: bool
    temp_warning: bool
    can_error_counter: int
    heartbeat: int


@dataclass
class SafetyStatus:
    estop_active: bool
    hoverboard_power: bool
    button_pressed: bool
    cause: int
    heartbeat: int
    relay_fault: bool = False


@dataclass
class LiftStatus:
    state: int
    homed: bool
    at_target: bool
    limit_a: bool
    limit_b: bool
    position: float      # [m] above home
    skew: float          # [m] left minus right
    fault: int
    heartbeat: int


def encode_lift_cmd(command, height_m=0.0):
    """LIFT_CMD payload. height_m is the target above the home switches (LIFT_GOTO only)."""
    tenth_mm = max(0, min(0xFFFF, int(round(height_m * 10000.0))))
    return _LIFT_CMD.pack(command, tenth_mm)


def decode_lift_status(data):
    state, flags, position, skew, fault, heartbeat = _LIFT_STATUS.unpack_from(data)
    return LiftStatus(
        state=state,
        homed=bool(flags & 0x01),
        at_target=bool(flags & 0x02),
        limit_a=bool(flags & 0x04),
        limit_b=bool(flags & 0x08),
        position=position / 10000.0,
        skew=skew / 10000.0,
        fault=fault,
        heartbeat=heartbeat,
    )


def encode_cmd(rpm_left, rpm_right):
    """HB_CMD payload. Values are rpm in the firmware's SPD_MODE. A value that is not a finite
    number (NaN, inf) is sent as 0: stop, rather than raise inside the control loop."""
    def clamp(v):
        return max(INT16_MIN, min(INT16_MAX, int(round(v)))) if math.isfinite(v) else 0
    return _CMD.pack(clamp(rpm_left), clamp(rpm_right))


def encode_estop(active):
    """ESTOP payload: 1 = stop (latched on every node), 0 = release."""
    return bytes([1 if active else 0])


def encode_imu_cmd(command, seconds=0):
    """IMU_CMD payload for the node that reads the IMU."""
    return bytes([command & 0xFF, max(0, min(255, int(seconds)))])


def encode_body_cmd(light_mode, buzzer=BUZZER_OFF, phase=PHASE_UNKNOWN, flags=0, health=0):
    """BODY_CMD payload: stack light and buzzer (bytes 0-1, read by every BODY firmware), then the
    mission phase, flags and Pi health for the NeoPixel lights (bytes 2-4)."""
    if not LIGHT_IDLE <= light_mode <= LIGHT_FAULT:
        light_mode = LIGHT_IDLE
    if not BUZZER_OFF <= buzzer <= BUZZER_FAST:
        buzzer = BUZZER_OFF
    if not PHASE_UNKNOWN <= phase <= PHASE_MANUAL:
        phase = PHASE_UNKNOWN
    return bytes([light_mode, buzzer, phase, flags & 0xFF, health & 0xFF])


def body_health(reported, mission_running):
    """BODY_CMD byte 4: what the mission manager reported, plus whether it is running at all."""
    health = HEALTH_VALID
    if mission_running:
        health |= HEALTH_MISSION | (reported & (HEALTH_LIDARS | HEALTH_LOCALISED | HEALTH_ODOM))
    return health


def decode_odom(data):
    """HB_ODOM -> (ticks_left, ticks_right)."""
    return _ODOM.unpack_from(data)


def decode_motion(data):
    """HB_MOTION -> (rpm_left, rpm_right, current_left [A], current_right [A])."""
    rpm_l, rpm_r, cur_l, cur_r = _MOTION.unpack_from(data)
    return rpm_l, rpm_r, cur_l / 100.0, cur_r / 100.0


def decode_status(data):
    bat_v, bat_pct, temp, err, flags, can_err, heartbeat = _STATUS.unpack_from(data)
    return Status(
        battery_voltage=bat_v / 100.0,
        battery_percent=bat_pct,
        board_temperature=temp,
        error_left=err & 0x0F,
        error_right=(err >> 4) & 0x0F,
        motors_enabled=bool(flags & 0x01),
        cmd_timeout=bool(flags & 0x02),
        safe_state=bool(flags & 0x04),
        estop_active=bool(flags & 0x08),
        aux_input=bool(flags & 0x10),
        battery_low=bool(flags & 0x20),
        temp_warning=bool(flags & 0x40),
        can_error_counter=can_err,
        heartbeat=heartbeat,
    )


def decode_safety_status(data):
    """SAFETY_STATUS of the e-stop controller (relay that powers the hoverboard board)."""
    flags, heartbeat = _SAFETY.unpack_from(data)
    return SafetyStatus(
        estop_active=bool(flags & 0x01),
        hoverboard_power=bool(flags & 0x02),
        button_pressed=bool(flags & 0x04),
        cause=(flags >> 4) & 0x07,
        heartbeat=heartbeat,
        relay_fault=bool(flags & 0x08),
    )


def wheels_blocked(online, estop_active, requested, required=True):
    """True when the wheels must get 0 rpm: an e-stop is active or requested, or the e-stop controller
    is silent. Without it the button and the relay are out of action, so nothing could stop the robot."""
    return bool(requested or (estop_active if online else required))


@dataclass
class ImuSample:
    orientation: tuple       # (w, x, y, z)
    angular_velocity: tuple  # (x, y, z) [rad/s]
    acceleration: tuple      # (x, y, z) [m/s^2]
    status: int
    counter: int             # sample counter of the sender (wraps at 65536)
    stamp: float             # arrival time of the last frame of the set

    @property
    def calibrated(self):
        return bool(self.status & IMU_STATUS_GYRO_CAL)


@dataclass
class MagSample:
    field: tuple             # (x, y, z) [T]
    stamp: float


def decode_imu_quat(data):
    w, x, y, z = (v / 16384.0 for v in _IMU_QUAT.unpack_from(data))
    n = math.sqrt(w * w + x * x + y * y + z * z)
    return (w / n, x / n, y / n, z / n) if n > 0 else (1.0, 0.0, 0.0, 0.0)


def decode_imu_gyro(data):
    x, y, z = _IMU_VEC.unpack_from(data)
    counter = data[6] | (data[7] << 8)
    return (x / 1000.0, y / 1000.0, z / 1000.0), counter


def decode_imu_accel(data):
    x, y, z = _IMU_VEC.unpack_from(data)
    return (x / 1000.0, y / 1000.0, z / 1000.0), data[6], data[7]


def decode_imu_mag(data):
    x, y, z = _IMU_VEC.unpack_from(data)
    return (x * 1e-7, y * 1e-7, z * 1e-7)   # 0.1 uT -> T


class ImuAssembler:
    """Joins the orientation, gyro and accel frames of one sample.

    The sender queues them in that order with the same counter in the gyro and accel frames.
    A set is complete when the accel frame arrives, its counter matches the gyro frame's and an
    orientation frame came in since the last set. Anything else (a lost frame) skips that sample.
    """

    def __init__(self, send_divider=2):
        self.send_divider = send_divider   # IMU_SEND_DIVIDER in the sender's config.h
        self._quat = None
        self._gyro = None
        self._last_counter = None
        self.samples = 0
        self.skipped = 0     # sets that could not be completed
        self.gaps = 0        # samples the sender produced that never arrived

    def feed(self, arbitration_id, data, stamp):
        """Returns an ImuSample or a MagSample when one is complete, otherwise None."""
        if arbitration_id == IMU_QUAT_ID:
            self._quat = decode_imu_quat(data)
        elif arbitration_id == IMU_GYRO_ID:
            self._gyro = decode_imu_gyro(data)
        elif arbitration_id == IMU_ACCEL_ID:
            accel, status, counter_low = decode_imu_accel(data)
            quat, gyro = self._quat, self._gyro
            self._quat = self._gyro = None
            if quat is None or gyro is None or (gyro[1] & 0xFF) != counter_low:
                self.skipped += 1
                return None
            counter = gyro[1]
            if self._last_counter is not None:
                step = (counter - self._last_counter) & 0xFFFF
                # The sender sends every send_divider-th sample; a larger step means lost sets.
                if step > self.send_divider:
                    self.gaps += 1
            self._last_counter = counter
            self.samples += 1
            return ImuSample(quat, gyro[0], accel, status, counter, stamp)
        elif arbitration_id == IMU_MAG_ID:
            return MagSample(decode_imu_mag(data), stamp)
        return None


def require_positive(name, value):
    """Return value if it is a finite number above 0, otherwise raise ValueError naming the parameter.

    Guards the node parameters: a zero wheel radius divides by zero in the control loop, and a
    negative wheel speed limit would scale every command through a negative factor (wheels reversed).
    """
    try:
        ok = math.isfinite(value) and value > 0
    except TypeError:
        ok = False
    if not ok:
        raise ValueError(f"parameter {name} must be a finite number above 0, got {value!r}")
    return value


def tick_delta(new, old):
    """Difference of two int32 hall counters, robust to wrap-around."""
    d = (new - old) & 0xFFFFFFFF
    return d - (1 << 32) if d >= (1 << 31) else d


def rpm_to_rad_s(rpm):
    return rpm * 2.0 * math.pi / 60.0


def rad_s_to_rpm(w):
    return w * 60.0 / (2.0 * math.pi)


class DiffDriveKinematics:
    """Two driven wheels on one axle through the robot centre (casters elsewhere).

    Wheel speeds are angular [rad/s], positive when the wheel rolls forward.
    """

    def __init__(self, wheel_radius, wheel_separation):
        self.r = require_positive("wheel_radius", wheel_radius)
        self.half_track = require_positive("wheel_separation", wheel_separation) / 2.0

    def inverse(self, v, wz):
        """Body twist -> (left, right) wheel angular speeds."""
        return (
            (v - wz * self.half_track) / self.r,
            (v + wz * self.half_track) / self.r,
        )

    def forward(self, left, right):
        """Wheel speeds (or angle increments) -> (v, wz) (or (distance, heading change))."""
        return (
            self.r * (left + right) / 2.0,
            self.r * (right - left) / (2.0 * self.half_track),
        )


class WheelOdometry:
    """Dead reckoning from the hall-tick counters of the two drive wheels.

    The counters restart at 0 whenever the board is powered again (e-stop relay,
    brown-out). A step that disagrees with the measured wheel speed is dropped and
    the next sample becomes the new baseline, so a restart never moves the pose.
    """

    def __init__(self, kinematics, ticks_per_rev):
        self.kin = kinematics
        self.ticks_per_rev = require_positive("ticks_per_revolution", ticks_per_rev)
        self.x = self.y = self.yaw = 0.0
        self.wheel_angle = [0.0, 0.0]
        self._last_ticks = None
        self._last_time = None

    def reset_baseline(self):
        """Forget the last counters (board offline): the next sample only sets the baseline."""
        self._last_ticks = None

    def update(self, ticks, rpm, now):
        """Integrate one (ticks_left, ticks_right) sample taken at time `now` [s].

        `rpm` is the measured (left, right) wheel speed, used to recognise counter
        restarts. Returns False when the sample was dropped as a counter jump.
        """
        if self._last_ticks is None:
            self._last_ticks, self._last_time = ticks, now
            return True
        dt = now - self._last_time
        deltas = [tick_delta(new, old) for new, old in zip(ticks, self._last_ticks)]
        self._last_ticks, self._last_time = ticks, now
        for delta, wheel_rpm in zip(deltas, rpm):
            expected = wheel_rpm * self.ticks_per_rev / 60.0 * dt
            if abs(delta - expected) > 0.5 * self.ticks_per_rev + abs(expected):
                return False

        angles = [d * 2.0 * math.pi / self.ticks_per_rev for d in deltas]
        distance, dyaw = self.kin.forward(*angles)
        heading = self.yaw + dyaw / 2.0
        self.x += distance * math.cos(heading)
        self.y += distance * math.sin(heading)
        self.yaw = math.atan2(math.sin(self.yaw + dyaw), math.cos(self.yaw + dyaw))
        for i, a in enumerate(angles):
            self.wheel_angle[i] += a
        return True


def choose_indication(requested_light, requested_buzzer, moving, fault, travel_buzzer=False):
    """Stack light and buzzer for BODY_CMD.

    A drive fault shows red; wheels being commanded shows "moving" whatever the
    mission layer asked for (teleop, docking moves); otherwise the request stands.
    """
    light, buzzer = requested_light, requested_buzzer
    if fault:
        light = LIGHT_FAULT
    elif moving and light in (LIGHT_IDLE, LIGHT_PAUSED):
        light = LIGHT_MOVING
    if travel_buzzer and light == LIGHT_MOVING and buzzer == BUZZER_OFF:
        buzzer = BUZZER_SLOW
    return light, buzzer

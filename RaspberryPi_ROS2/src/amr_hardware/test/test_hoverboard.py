"""Protocol, kinematics and odometry tests (pure Python, no ROS or CAN needed).

    cd RaspberryPi_ROS2/src/amr_hardware && python3 -m pytest test
"""

import math
import os
import struct
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from amr_hardware import hoverboard as hb  # noqa: E402


def test_frame_ids_follow_the_node_id():
    assert hb.cmd_id(1) == 0x201
    assert hb.odom_id(1) == 0x181
    assert hb.motion_id(1) == 0x281
    assert hb.status_id(1) == 0x381
    assert hb.status_id(5) == 0x385


def test_cmd_is_little_endian_rounded_and_clamped():
    assert hb.encode_cmd(100, -100) == struct.pack("<hh", 100, -100)
    assert hb.encode_cmd(1.6, -1.6) == struct.pack("<hh", 2, -2)
    assert hb.encode_cmd(1e9, -1e9) == struct.pack("<hh", 32767, -32768)


def test_estop_payload():
    assert hb.encode_estop(True) == b"\x01"
    assert hb.encode_estop(False) == b"\x00"


def test_wheel_command_never_raises_on_bad_numbers():
    # A NaN or inf used to raise inside the bridge's control timer and kill the node.
    assert hb.encode_cmd(float("nan"), 10) == struct.pack("<hh", 0, 10)
    assert hb.encode_cmd(float("inf"), float("-inf")) == struct.pack("<hh", 0, 0)
    assert hb.encode_cmd(1e9, -1e9) == struct.pack("<hh", hb.INT16_MAX, hb.INT16_MIN)


def test_body_cmd_payload_rejects_unknown_values():
    # Bytes 0-1 stay what older BODY firmware reads (it ignores the rest of the frame).
    assert hb.encode_body_cmd(hb.LIGHT_MOVING, hb.BUZZER_SLOW)[:2] == b"\x01\x01"
    assert hb.encode_body_cmd(hb.LIGHT_FAULT) == b"\x03\x00\x00\x00\x00"
    assert hb.encode_body_cmd(99, 99, 99) == b"\x00\x00\x00\x00\x00"
    assert hb.encode_body_cmd(hb.LIGHT_MOVING, hb.BUZZER_FAST, hb.PHASE_LIFTING, hb.FLAG_CARRYING,
                              hb.HEALTH_VALID | hb.HEALTH_MISSION) == bytes([1, 2, 4, 1, 0x81])


def test_body_health():
    everything = hb.HEALTH_LIDARS | hb.HEALTH_LOCALISED | hb.HEALTH_ODOM
    assert hb.body_health(everything, True) == hb.HEALTH_VALID | hb.HEALTH_MISSION | everything
    # Mission manager gone: its last report means nothing any more.
    assert hb.body_health(everything, False) == hb.HEALTH_VALID
    # The mission manager cannot claim the bridge's bit or the valid bit for itself.
    assert hb.body_health(0xFF, True) == hb.HEALTH_VALID | hb.HEALTH_MISSION | everything
    assert hb.body_health(hb.HEALTH_ODOM, True) == hb.HEALTH_VALID | hb.HEALTH_MISSION | hb.HEALTH_ODOM


def test_decode_motion_and_odom():
    assert hb.decode_odom(struct.pack("<ii", -5, 123456)) == (-5, 123456)
    rpm_l, rpm_r, cur_l, cur_r = hb.decode_motion(struct.pack("<hhhh", 60, -60, 250, -125))
    assert (rpm_l, rpm_r) == (60, -60)
    assert cur_l == pytest.approx(2.5)
    assert cur_r == pytest.approx(-1.25)


def test_decode_status_fields_and_flags():
    data = struct.pack("<HBbBBBB", 3912, 76, -3, 0x41, 0b0110_1001, 7, 200)
    s = hb.decode_status(data)
    assert s.battery_voltage == pytest.approx(39.12)
    assert s.battery_percent == 76
    assert s.board_temperature == -3
    assert (s.error_left, s.error_right) == (1, 4)
    assert s.motors_enabled and s.estop_active and s.battery_low and s.temp_warning
    assert not (s.cmd_timeout or s.safe_state or s.aux_input)
    assert (s.can_error_counter, s.heartbeat) == (7, 200)


def test_decode_safety_status_matches_the_firmware_layout():
    # bit0 active, bit1 power, bit2 button, bits 4-6 cause (protocol.h statusByte0)
    s = hb.decode_safety_status(bytes([0x01 | 0x04 | (hb.CAUSE_BUTTON << 4), 42]))
    assert s.estop_active and s.button_pressed and not s.hoverboard_power
    assert s.cause == hb.CAUSE_BUTTON and s.heartbeat == 42
    s = hb.decode_safety_status(bytes([0x02, 0]))
    assert s.hoverboard_power and not s.estop_active and s.cause == hb.CAUSE_NONE


def test_relay_fault_is_bit_3_and_does_not_disturb_the_cause():
    s = hb.decode_safety_status(bytes([0x01 | 0x08 | (hb.CAUSE_HOST_TIMEOUT << 4), 1]))
    assert s.relay_fault and s.estop_active and s.cause == hb.CAUSE_HOST_TIMEOUT
    assert not hb.decode_safety_status(bytes([0x77, 1])).relay_fault


@pytest.mark.parametrize("online,active,requested,required,blocked", [
    (True, False, False, True, False),    # normal driving
    (True, True, False, True, True),      # e-stop latched
    (True, False, True, True, True),      # e-stop requested, not confirmed yet
    (False, False, False, True, True),    # controller silent or never seen
    (False, False, False, False, False),  # bench setting
    (False, False, True, False, True),    # bench setting still honours an e-stop request
])
def test_wheels_blocked(online, active, requested, required, blocked):
    assert hb.wheels_blocked(online, active, requested, required) is blocked


def test_short_frames_raise_struct_error():
    with pytest.raises(struct.error):
        hb.decode_status(b"\x00\x01")
    with pytest.raises(struct.error):
        hb.decode_safety_status(b"\x00")


def test_tick_delta_wraps_like_int32():
    assert hb.tick_delta(10, 4) == 6
    assert hb.tick_delta(-2147483648, 2147483647) == 1
    assert hb.tick_delta(2147483647, -2147483648) == -1


def test_kinematics_round_trip():
    kin = hb.DiffDriveKinematics(0.08, 0.5)
    left, right = kin.inverse(0.4, 0.6)
    v, wz = kin.forward(left, right)
    assert v == pytest.approx(0.4)
    assert wz == pytest.approx(0.6)
    # Turning left on the spot: left wheel backwards, right wheel forwards.
    left, right = kin.inverse(0.0, 1.0)
    assert left < 0 < right


def _drive(odo, ticks_per_step, steps, start=(0, 0), dt=0.02):
    left, right = start
    rpm = [t / odo.ticks_per_rev * 60.0 / dt for t in ticks_per_step]
    for i in range(steps + 1):
        assert odo.update((left, right), rpm, i * dt)
        left += ticks_per_step[0]
        right += ticks_per_step[1]


def test_odometry_straight_line():
    odo = hb.WheelOdometry(hb.DiffDriveKinematics(0.08, 0.5), 90.0)
    _drive(odo, (3, 3), 30)                       # one wheel revolution
    assert odo.x == pytest.approx(2 * math.pi * 0.08)
    assert odo.y == pytest.approx(0.0, abs=1e-9)
    assert odo.yaw == pytest.approx(0.0, abs=1e-9)
    assert odo.wheel_angle[0] == pytest.approx(2 * math.pi)


def test_odometry_turn_on_the_spot_is_counter_clockwise_for_right_forward():
    odo = hb.WheelOdometry(hb.DiffDriveKinematics(0.08, 0.5), 90.0)
    _drive(odo, (-1, 1), 45)
    assert odo.x == pytest.approx(0.0, abs=1e-9)
    assert odo.yaw == pytest.approx(math.pi * 0.08 / 0.25)   # wheel arc / half track
    assert odo.yaw > 0


def test_odometry_ignores_a_board_restart():
    odo = hb.WheelOdometry(hb.DiffDriveKinematics(0.08, 0.5), 90.0)
    _drive(odo, (3, 3), 100)
    x = odo.x
    # Board power-cycled: counters back at 0 while standing still.
    assert not odo.update((0, 0), (0, 0), 3.0)
    assert odo.update((0, 0), (0, 0), 3.02)
    assert odo.x == pytest.approx(x)


def test_odometry_baseline_reset_covers_small_counters():
    odo = hb.WheelOdometry(hb.DiffDriveKinematics(0.08, 0.5), 90.0)
    _drive(odo, (1, 1), 20)                       # only 20 ticks: below the jump threshold
    x = odo.x
    odo.reset_baseline()                          # the bridge does this while the board is silent
    assert odo.update((0, 0), (0, 0), 5.0)
    assert odo.update((2, 2), (0, 0), 5.02)
    assert odo.x == pytest.approx(x + 2 * 2 * math.pi * 0.08 / 90.0)


def test_indication_priorities():
    idle, moving, paused, fault = hb.LIGHT_IDLE, hb.LIGHT_MOVING, hb.LIGHT_PAUSED, hb.LIGHT_FAULT
    off, slow, fast = hb.BUZZER_OFF, hb.BUZZER_SLOW, hb.BUZZER_FAST
    assert hb.choose_indication(idle, off, moving=False, fault=False) == (idle, off)
    assert hb.choose_indication(idle, off, moving=True, fault=False) == (moving, off)
    assert hb.choose_indication(paused, off, moving=True, fault=False) == (moving, off)
    assert hb.choose_indication(paused, off, moving=False, fault=False) == (paused, off)
    assert hb.choose_indication(moving, fast, moving=True, fault=True) == (fault, fast)
    assert hb.choose_indication(fault, off, moving=True, fault=False) == (fault, off)
    assert hb.choose_indication(idle, off, True, False, travel_buzzer=True) == (moving, slow)
    assert hb.choose_indication(moving, fast, True, False, travel_buzzer=True) == (moving, fast)


def test_protocol_matches_the_dbc():
    cantools = pytest.importorskip("cantools")
    dbc = os.path.join(os.path.dirname(__file__), *[".."] * 4,
                       "Hoverboard_Firmware", "docs", "hoverboard_can.dbc")
    if not os.path.exists(dbc):
        pytest.skip("DBC file not found (package installed outside the repository)")
    db = cantools.database.load_file(dbc)

    assert db.get_message_by_name("ESTOP").frame_id == hb.ESTOP_ID
    assert db.get_message_by_name("SAFETY_STATUS").frame_id == hb.SAFETY_STATUS_ID
    assert db.get_message_by_name("BODY_CMD").frame_id == hb.BODY_CMD_ID
    assert db.get_message_by_name("HB_CMD").frame_id == hb.cmd_id(1)

    cmd = db.decode_message(hb.cmd_id(1), hb.encode_cmd(120, -45))
    assert (cmd["cmd_left"], cmd["cmd_right"]) == (120, -45)

    body = db.decode_message(hb.BODY_CMD_ID, hb.encode_body_cmd(
        hb.LIGHT_PAUSED, hb.BUZZER_FAST, hb.PHASE_DOCKING, hb.FLAG_FLEET_HOLD,
        hb.HEALTH_VALID | hb.HEALTH_LIDARS))
    assert (str(body["light_mode"]), str(body["buzzer"])) == ("paused", "fast")
    assert str(body["phase"]) == "docking"
    assert (body["fleet_hold"], body["carrying"]) == (1, 0)
    assert (body["health_valid"], body["health_lidars"], body["health_mission"]) == (1, 1, 0)

    raw = db.encode_message("HB_STATUS", {
        "battery_voltage": 38.5, "battery_percent": 64, "board_temp": 31, "err_left": 0,
        "err_right": 4, "motors_enabled": 1, "cmd_timeout": 0, "safe_state": 0, "estop_active": 1,
        "aux_input": 0, "battery_low": 0, "temp_warning": 0, "can_error_counter": 3, "heartbeat": 9})
    s = hb.decode_status(raw)
    assert s.battery_voltage == pytest.approx(38.5)
    assert (s.battery_percent, s.board_temperature, s.error_right) == (64, 31, 4)
    assert s.motors_enabled and s.estop_active and not s.battery_low

    raw = db.encode_message("SAFETY_STATUS", {
        "estop_active": 1, "hoverboard_power": 0, "button_pressed": 1,
        "relay_fault": 1, "estop_cause": "button", "heartbeat": 17})
    safety = hb.decode_safety_status(raw)
    assert safety.estop_active and safety.button_pressed and not safety.hoverboard_power
    assert safety.relay_fault and safety.cause == hb.CAUSE_BUTTON and safety.heartbeat == 17


def test_lift_cmd_payload():
    assert hb.encode_lift_cmd(hb.LIFT_GOTO, 0.05) == struct.pack("<BH", 1, 500)
    assert hb.encode_lift_cmd(hb.LIFT_HOME) == b"\x02\x00\x00"
    assert hb.encode_lift_cmd(hb.LIFT_GOTO, -1.0) == b"\x01\x00\x00"


def test_decode_lift_status():
    s = hb.decode_lift_status(struct.pack("<BBhhBB", hb.LIFT_IDLE, 0x01 | 0x02 | 0x08, 500, -12, 0, 9))
    assert s.state == hb.LIFT_IDLE and s.homed and s.at_target and s.limit_b and not s.limit_a
    assert s.position == pytest.approx(0.05)
    assert s.skew == pytest.approx(-0.0012)
    assert (s.fault, s.heartbeat) == (0, 9)


def test_lift_frames_match_the_dbc():
    cantools = pytest.importorskip("cantools")
    dbc = os.path.join(os.path.dirname(__file__), *[".."] * 4,
                       "Hoverboard_Firmware", "docs", "hoverboard_can.dbc")
    if not os.path.exists(dbc):
        pytest.skip("DBC file not found (package installed outside the repository)")
    db = cantools.database.load_file(dbc)
    cmd = db.decode_message(hb.LIFT_CMD_ID, hb.encode_lift_cmd(hb.LIFT_GOTO, 0.0375))
    assert str(cmd["command"]) == "goto" and cmd["target"] == pytest.approx(37.5)
    raw = db.encode_message("LIFT_STATUS", {
        "state": "moving", "homed": 1, "at_target": 0, "limit_a": 1, "limit_b": 0,
        "position": 21.4, "skew": -0.3, "fault": "none", "heartbeat": 5})
    assert db.get_message_by_name("LIFT_STATUS").frame_id == hb.LIFT_STATUS_ID
    s = hb.decode_lift_status(raw)
    assert s.state == hb.LIFT_MOVING and s.homed and s.limit_a and not s.at_target
    assert s.position == pytest.approx(0.0214) and s.skew == pytest.approx(-0.0003)


def _imu_set(counter, quat=(16384, 0, 0, 0), gyro=(0, 0, 500), accel=(0, 0, 9807),
             status=hb.IMU_STATUS_OK | hb.IMU_STATUS_GYRO_CAL):
    """The three frames the firmware queues for one sample, in its order."""
    return [
        (hb.IMU_QUAT_ID, struct.pack("<hhhh", *quat)),
        (hb.IMU_GYRO_ID, struct.pack("<hhhH", *gyro, counter)),
        (hb.IMU_ACCEL_ID, struct.pack("<hhhBB", *accel, status, counter & 0xFF)),
    ]


def test_imu_set_is_assembled_on_the_accel_frame():
    asm = hb.ImuAssembler()
    out = [asm.feed(i, d, 10.0 + n) for n, (i, d) in enumerate(_imu_set(1000))]
    assert out[:2] == [None, None]
    s = out[2]
    assert isinstance(s, hb.ImuSample) and s.calibrated
    assert s.orientation == pytest.approx((1.0, 0.0, 0.0, 0.0))
    assert s.angular_velocity == pytest.approx((0.0, 0.0, 0.5))
    assert s.acceleration == pytest.approx((0.0, 0.0, 9.807))
    assert (s.counter, s.stamp) == (1000, 12.0)


def test_imu_quaternion_is_normalised():
    q = hb.decode_imu_quat(struct.pack("<hhhh", 11585, 0, 0, 11586))   # 45 deg yaw, rounded
    assert math.sqrt(sum(v * v for v in q)) == pytest.approx(1.0)
    assert hb.decode_imu_quat(bytes(8)) == (1.0, 0.0, 0.0, 0.0)


def test_imu_lost_frame_skips_the_sample_and_counts_gaps():
    asm = hb.ImuAssembler(send_divider=2)
    frames = _imu_set(10)
    asm.feed(*frames[0], 0.0)              # gyro frame lost
    assert asm.feed(*frames[2], 0.0) is None
    assert asm.skipped == 1
    for i, d in _imu_set(12):
        s = asm.feed(i, d, 0.0)
    assert s.counter == 12
    for i, d in _imu_set(18):              # 14 and 16 never arrived
        s = asm.feed(i, d, 0.0)
    assert asm.gaps == 1 and asm.samples == 2


def test_imu_counter_mismatch_is_not_joined():
    asm = hb.ImuAssembler()
    a, b = _imu_set(300), _imu_set(302)
    asm.feed(*a[0], 0.0)
    asm.feed(*a[1], 0.0)
    assert asm.feed(*b[2], 0.0) is None    # accel from another sample


def test_imu_uncalibrated_and_magnetometer():
    asm = hb.ImuAssembler()
    for i, d in _imu_set(5, status=hb.IMU_STATUS_OK):
        s = asm.feed(i, d, 0.0)
    assert not s.calibrated
    m = asm.feed(hb.IMU_MAG_ID, struct.pack("<hhhBB", 250, -100, 400, 5, 0), 3.5)
    assert isinstance(m, hb.MagSample)
    assert m.field == pytest.approx((25e-6, -10e-6, 40e-6))
    assert m.stamp == 3.5


def test_imu_command_matches_the_dbc():
    cantools = pytest.importorskip("cantools")
    dbc = os.path.join(os.path.dirname(__file__), *[".."] * 4,
                       "Hoverboard_Firmware", "docs", "hoverboard_can.dbc")
    if not os.path.exists(dbc):
        pytest.skip("DBC file not found (package installed outside the repository)")
    msg = cantools.database.load_file(dbc).get_message_by_name("IMU_CMD")
    assert msg.frame_id == hb.IMU_CMD_ID
    assert hb.encode_imu_cmd(hb.IMU_CMD_GYRO_CAL) == msg.encode({"command": "gyro_cal", "argument": 0})
    assert hb.encode_imu_cmd(hb.IMU_CMD_MAG_CAL, 45) == msg.encode({"command": "mag_cal", "argument": 45})
    assert hb.encode_imu_cmd(hb.IMU_CMD_MAG_CAL, 1000)[1] == 255


def test_imu_frames_match_the_dbc():
    cantools = pytest.importorskip("cantools")
    dbc = os.path.join(os.path.dirname(__file__), *[".."] * 4,
                       "Hoverboard_Firmware", "docs", "hoverboard_can.dbc")
    if not os.path.exists(dbc):
        pytest.skip("DBC file not found (package installed outside the repository)")
    db = cantools.database.load_file(dbc)
    assert [db.get_message_by_name(n).frame_id for n in ("IMU_QUAT", "IMU_GYRO", "IMU_ACCEL", "IMU_MAG")] \
        == list(hb.IMU_IDS)

    asm = hb.ImuAssembler()
    asm.feed(hb.IMU_QUAT_ID, db.encode_message("IMU_QUAT", {"qw": 0.7071, "qx": 0, "qy": 0, "qz": 0.7071}), 0)
    asm.feed(hb.IMU_GYRO_ID, db.encode_message(
        "IMU_GYRO", {"gyro_x": 0.01, "gyro_y": -0.02, "gyro_z": 1.5, "counter": 4242}), 0)
    s = asm.feed(hb.IMU_ACCEL_ID, db.encode_message("IMU_ACCEL", {
        "accel_x": 0.5, "accel_y": 0, "accel_z": 9.81, "imu_ok": 1, "gyro_calibrated": 1, "mag_ok": 1,
        "mag_calibrated": 0, "accel_reference": 1, "counter_low": 4242 & 0xFF}), 0)
    assert s is not None and s.calibrated and s.counter == 4242
    assert s.status & hb.IMU_STATUS_MAG_OK and s.status & hb.IMU_STATUS_ACCEL_REF
    assert s.angular_velocity == pytest.approx((0.01, -0.02, 1.5))
    assert s.acceleration == pytest.approx((0.5, 0.0, 9.81))
    assert s.orientation == pytest.approx((0.7071, 0, 0, 0.7071), abs=1e-3)
    m = asm.feed(hb.IMU_MAG_ID, db.encode_message(
        "IMU_MAG", {"mag_x": 21.5, "mag_y": -3.2, "mag_z": -40.0, "counter_low": 9}), 0)
    assert m.field == pytest.approx((21.5e-6, -3.2e-6, -40e-6))


def test_require_positive_rejects_values_that_would_crash_or_reverse():
    assert hb.require_positive("rate", 50.0) == 50.0
    assert hb.require_positive("board_id", 1) == 1
    for bad in (0, 0.0, -150.0, math.nan, math.inf, None, "x"):
        with pytest.raises(ValueError, match="max_wheel_rpm"):
            hb.require_positive("max_wheel_rpm", bad)


def test_kinematics_and_odometry_refuse_bad_geometry():
    with pytest.raises(ValueError, match="wheel_radius"):
        hb.DiffDriveKinematics(0.0, 0.5)
    with pytest.raises(ValueError, match="wheel_separation"):
        hb.DiffDriveKinematics(0.08, -0.5)
    with pytest.raises(ValueError, match="ticks_per_revolution"):
        hb.WheelOdometry(hb.DiffDriveKinematics(0.08, 0.5), 0)


def test_odometry_same_frame_twice_and_a_skipped_frame():
    # The bridge passes the frame arrival time, so a timer step that sees the same frame again
    # adds nothing, and one that missed a frame integrates both steps over the right interval.
    odo = hb.WheelOdometry(hb.DiffDriveKinematics(0.08, 0.5), 90.0)
    rpm = (100.0, 100.0)                          # 150 ticks/s at 90 ticks per revolution
    assert odo.update((0, 0), rpm, 1.00)
    assert odo.update((3, 3), rpm, 1.02)
    assert odo.update((3, 3), rpm, 1.02)          # same frame again
    assert odo.update((9, 9), rpm, 1.06)          # one frame skipped
    assert odo.x == pytest.approx(9 * 2 * math.pi * 0.08 / 90.0)


def test_odometry_counts_through_the_int32_wrap():
    odo = hb.WheelOdometry(hb.DiffDriveKinematics(0.08, 0.5), 90.0)
    rpm = (100.0, 100.0)
    assert odo.update((2147483646, 2147483646), rpm, 0.0)
    assert odo.update((-2147483647, -2147483647), rpm, 0.02)   # +3 ticks across the wrap
    assert odo.x == pytest.approx(3 * 2 * math.pi * 0.08 / 90.0)


def test_rpm_conversions_round_trip():
    assert hb.rpm_to_rad_s(60.0) == pytest.approx(2 * math.pi)
    assert hb.rad_s_to_rpm(hb.rpm_to_rad_s(-123.4)) == pytest.approx(-123.4)


def test_lift_and_imu_commands_clamp_their_arguments():
    assert hb.encode_lift_cmd(hb.LIFT_GOTO, -0.1) == struct.pack("<BH", hb.LIFT_GOTO, 0)
    assert hb.encode_lift_cmd(hb.LIFT_GOTO, 10.0) == struct.pack("<BH", hb.LIFT_GOTO, 0xFFFF)
    assert hb.encode_imu_cmd(hb.IMU_CMD_MAG_CAL, -5) == bytes([hb.IMU_CMD_MAG_CAL, 0])


def test_imu_short_frames_raise_what_the_bridge_catches():
    asm = hb.ImuAssembler()
    with pytest.raises(struct.error):
        asm.feed(hb.IMU_QUAT_ID, bytes(6), 0.0)
    with pytest.raises((struct.error, IndexError)):
        asm.feed(hb.IMU_GYRO_ID, bytes(6), 0.0)      # counter bytes missing
    assert asm.feed(0x2A7, bytes(8), 0.0) is None    # not an IMU data frame

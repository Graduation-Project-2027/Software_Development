# Round 2 audit: hardware (amr_hardware, amr_interfaces)

Scope: `RaspberryPi_ROS2/src/amr_hardware/` (can_bridge.py, hoverboard.py, tests, launch, config, setup.py, package.xml) and `RaspberryPi_ROS2/src/amr_interfaces/`.
Checked against `Hoverboard_Firmware/docs/hoverboard_can.dbc`, `STM32_CANbus_Embedded/Libraries/amr_imu/src/imu_math.cpp`, `imu_hw.cpp`, `imu_protocol.h`, Blackpill `include/protocol.h` and `src/main.cpp`, the URDF and `amr_bringup/config/ekf.yaml`.

Line numbers refer to the files after the fixes.

## Findings

| Severity | File:line | What | Status |
|---|---|---|---|
| High | can_bridge.py:122-133, hoverboard.py:344, 380 | No parameter validation. A negative `max_wheel_rpm` made `peak > max_rpm` always true, so every command was scaled by a negative factor and the wheels turned the opposite way. A zero `wheel_radius`, `wheel_separation` or `ticks_per_revolution` raised ZeroDivisionError in the 50 Hz timer, which kills the node, and a zero `rate` crashed `create_timer`. Now `hb.require_positive` checks the geometry inside the kinematics and odometry classes, and the node checks the limits, timeouts and rates before it opens the bus. `main` logs a fatal "Bad configuration" message and exits 1. | FIXED R2-hardware-01-param-validation |
| Medium | can_bridge.py:69-74 | The IMU and magnetometer covariance lists held int zeros. In Jazzy, the generated setter for a float64[9] field asserts `all(isinstance(v, float) ...)` when field checks are on (`ROS_PYTHON_CHECK_FIELDS=1`, or a distro that checks by default). With checks on, every IMU sample would raise in the notifier thread and `/imu/data` would never be published. I confirmed this in the jazzy `rosidl_generator_py` `_msg.py.em` template. All elements are now floats. | FIXED R2-hardware-02-float-covariance |
| Low | can_bridge.py:386-414 | Odometry integrated hall ticks using the timer's `time.monotonic()` instead of the frame arrival time. The timer and the 50 Hz frames drift against each other, so the interval used in the counter-jump check was wrong whenever a step saw the same frame twice or missed one. The pose was not affected because tick deltas are absolute. It now passes `ticks_time`. Tests cover a repeated frame, a skipped frame and the int32 wrap. | FIXED R2-hardware-03-odom-frame-time |
| Low | can_bridge.py:507-516 | Startup auto-release of the host-timeout latch was tried only once: a failed CAN send was never retried. It also ignored an `/estop` request made before the first status arrived. It now retries on the next status if the send fails, and it skips the release while our own e-stop request is set. | FIXED R2-hardware-04-startup-release-retry |
| Low | package.xml | `can_bridge.py` imports `std_msgs` (Float64) and `builtin_interfaces` (Time), but the package did not declare them as exec_depend. | FIXED R2-hardware-05-docs-deps |
| Low | can_bridge.py:1-24, 285; hardware.yaml | The module docstring did not list the `imu/calibrate_gyro` service and still said a separate IMU node would come "later" (the Bluepill node exists now). The yaml `status_rate` comment left out lift/status. `ImuAssembler.skipped` and `gaps` were counted but never shown; the "IMU frames stopped" warning now prints them. | FIXED R2-hardware-05-docs-deps |
| Low | test_hoverboard.py | Test gaps: parameter validation, rpm conversions, lift and IMU command clamping, short IMU frames, unknown IMU ID. | FIXED R2-hardware-01, -03, -06 |
| Medium | amr_description lift.urdf.xacro:38 vs Blackpill config.h:86 | URDF `lift_range` is 0.0828 m, but the firmware's `LIFT_TRAVEL_MM` is 50 mm and the controller clamps the target to it. A `lift_joint/cmd_pos` above 0.05 m silently stops at 0.05 m. Anything that waits for `position` to reach the commanded height will wait forever. I don't own either file. Make the two agree, or clamp in the mission layer. | LEFT (not my files) |
| Info | can_bridge.py:474 | The lift target is re-sent at 5 Hz even when the lift reports UNHOMED. After the body controller restarts, the lift therefore homes and moves back to the last target without a new command. The code comment says this is deliberate ("a restarted controller is caught up"). Flagging it as a safety design choice to confirm. The target is dropped on any e-stop, so a release never starts the lift. | LEFT (design decision) |
| Info | can_bridge.py:241, 255 vs 404 | IMU and magnetometer stamps come from the SocketCAN kernel receive time (epoch), while odom and status use the ROS clock. Both read the Pi's system clock, so they agree on the robot. They would not agree under `use_sim_time`, which the hardware launch never sets. | LEFT (consistent on the robot) |
| Info | can_bridge.py:236-265 | The notifier thread publishes `imu/data` and `imu/mag` directly. rclpy allows publishing from another thread. Every other shared attribute is read under `_lock`, or is touched only from the single-threaded executor (`_moving`, `_safety_was_active`, `_lift_target`, `_startup_checked`). I found no race. | OK |
| Info | can_bridge.py:64-65 | The pose covariance is constant and does not grow with distance. ekf.yaml fuses only vx, vy and vyaw from `/odom`, so this has no effect today. | LEFT |
| Info | imu_hw.cpp packVec | Acceleration is sent in mm/s^2 in an int16, so it saturates at +-32.767 m/s^2 (3.3 g). Bumps clip, but this is fine for a ground robot. | LEFT (firmware, not mine) |
| Info | hardware.yaml | Float parameters must stay written as floats (for example 90.0, not 90). rclpy rejects an int override of a parameter declared with a float default. | LEFT (yaml is correct today) |
| OK | hoverboard.py | Every ID, byte layout, scale and sign matches the DBC and the senders: HB_CMD/ODOM/MOTION/STATUS, SAFETY_STATUS bits 0-2 plus cause bits 4-6, LIFT_CMD 0.1 mm u16, LIFT_STATUS i16 0.1 mm, IMU quat 1/16384 with w >= 0, gyro mrad/s, accel mm/s^2, mag 0.1 uT -> T, counter low byte in byte 7 of accel. Robot axes x forward, y left, z up (REP 103); accel is specific force (+9.81 on z), as REP 145 expects. Kinematics signs match the URDF wheel axes (+y, positive = forward). `tick_delta` handles the int32 wrap. The odometry quaternion from yaw is correct. Short or garbled frames raise struct.error or IndexError, and the bridge catches both. `destroy_node` stops the notifier, sends 0 rpm, then shuts the bus down. | OK |
| OK | amr_interfaces/msg | Every field of HoverboardStatus, SafetyStatus and LiftStatus is filled with a matching type. Indicator constants match `hb.PHASE_*`, `LIGHT_*` and `BUZZER_*` and the DBC. HEALTH_MISSION and HEALTH_VALID are left out of the message on purpose, because the bridge sets them. | OK |

## Checks run

- `python -m pytest -q RaspberryPi_ROS2/src/amr_hardware/test`: 40 passed (33 before).
- `python -m pytest -q RaspberryPi_ROS2/src/amr_hardware/test RaspberryPi_ROS2/src/amr_mission_control/test`: 108 passed.
- `python -m pyflakes` on `amr_hardware/*.py` and `test/*.py`: clean.
- `python -m py_compile can_bridge.py`: ok.
- package.xml parses as XML. hardware.yaml was not parsed, because PyYAML is not installed; the only change is a comment.
- Not run: the node itself. ROS 2 and a CAN interface are not available on this machine.

## Patches

`docs/audit_2026-12-16/patches/`: R2-hardware-01-param-validation, R2-hardware-02-float-covariance, R2-hardware-03-odom-frame-time, R2-hardware-04-startup-release-retry, R2-hardware-05-docs-deps, R2-hardware-06-more-tests.

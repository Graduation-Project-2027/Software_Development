# Audit report, 2026-12-16

Overnight audit of the whole repository: ROS 2 nodes and launch files, Nav2 and EKF config, the fleet
and launcher servers, the mission-control GUI, the hoverboard CAN firmware, and the two STM32 boards.
It started after the usage reset at 02:11 Cairo time.

A second, larger audit followed: see `AUDIT_SWARM_REPORT_2026-12-22.md` (and its PDF). It closes several items
listed below as open and replaces the commit suggestions here.

## Read this first

- **Nothing is committed.** The plan was small commits on a new branch. The branch
  `audit/2026-12-16` exists and is checked out, but the safety check on this machine refused
  `git commit`, so I did not try to get around it. Every change is in the working tree.
- **Each fix is a separate patch** in `docs/audit_2026-12-16/patches/`, numbered in the order
  below, so you can review and commit them one at a time (the commit message for each is in this
  report). `main` is untouched.
- **Also uncommitted, from before the audit:** the FreeRTOS port of both STM32 boards, the RTOS
  guide and its PDF, the Markdown to LaTeX converter, and the Zephyr decision. Suggested commits for
  those are in "Work from earlier tonight" below.
- Nothing ran on real hardware, nothing was pushed, nothing outside the repository was changed.

## Results at a glance

| | |
|---|---|
| Fixes made | 8 patch groups (2 high, 3 medium, 3 low) covering 16 separate issues |
| Found but left for you | 9, with the reason for each |
| Python tests | 58 passed (was 39 before tonight; 19 new) |
| Lint | pyflakes clean on every package CI checks |
| Firmware builds | blackpill, blackpill_dfu, bluepill, bluepill_clone, bluepill_128k, hoverboard VARIANT_CAN: all build |
| Firmware host tests | safety, lift, indicator, node, imu, lights: all pass |
| GUI | `npm run lint` clean, `npm run build` passes |
| Not run here | `amr_description` URDF/lift tests (need `xacro`, which would mean installing packages outside the repo; CI runs them) |

## Zephyr or FreeRTOS

Your other session asked to look at Zephyr first. The full comparison is in `RTOS_DECISION.md`
(and `RTOS_DECISION.pdf`). Short version: stay on FreeRTOS for now. Zephyr has good drivers and
MCUboot, but switching means rewriting every piece of hardware code with nothing to gain the robot
can feel. MCUboot (the main reason to switch) does not fit next to two copies of our firmware in the
Bluepill's 64 KB, and there is no CAN OTA work in the repository yet. Because of that verdict, no
Zephyr port was started.

## Fixes, highest severity first

Apply a patch with `git apply docs/audit_2026-12-16/patches/<name>.patch` (they are already applied
in the working tree; the files are for review and for committing one at a time).

### 01: a NaN or infinite speed command killed the CAN bridge (high)

`/cmd_vel` was never checked. A NaN or inf went into the wheel speed maths and then into `int()`,
which raises `ValueError` / `OverflowError` inside the bridge's 50 Hz control timer, so the bridge
node died. The wheels did stop (the hoverboard's own 200 ms timeout and the Blackpill's host
watchdog), but the robot was dead until someone restarted the stack.

In the same file, an e-stop **release** cleared the bridge's own "e-stop requested" flag before
checking whether the button was pressed or the CAN send worked, so a refused or failed release
still let the bridge send wheel commands again (the controller still held the e-stop, so this was
defence in depth, not a live hazard).

- `can_bridge.py`: a non-finite `cmd_vel` is logged and treated as a stop; the release clears the
  flag only after it was sent. A latch request still sets it at once.
- `hoverboard.py`: `encode_cmd` sends 0 for any non-finite value instead of raising.
- New test: `test_wheel_command_never_raises_on_bad_numbers`.

Commit message: `Stop on non-finite cmd_vel instead of crashing the CAN bridge`

### 02: one malformed GUI command crashed the mission manager, and NaN lifted the lift to the top (high)

- The command callback had no error handling. A command such as `{"action":"set_speed","speed":"fast"}`,
  a `null` value, or a JSON array instead of an object raised inside the ROS callback, which ends
  the mission manager.
- `min(lift_height, nan)` is `lift_height` in Python, so a lift command with a NaN height meant
  "all the way up". The bridge's NaN check could not catch it because it was a real number by then.
- Teleop was accepted during a running mission, so the joystick fought Nav2 for `/cmd_vel`, and its
  values were not bounded.
- `navigate_to` passed NaN coordinates straight into a Nav2 goal.

Fixes: a small new module `command_values.py` (`number()` rejects missing, non-numeric, NaN and
inf values and clamps the rest), used for teleop, speed, lift and navigate-to; the dispatcher logs
bad commands instead of crashing; teleop is ignored (with a log line) while the mission is driving
and clamped to plus or minus 1 (the GUI sends at most 0.4 and 0.8). New tests in
`test/test_command_values.py`.

Commit message: `Validate GUI command numbers and never crash on a malformed command`

### 03: map names accepted a trailing newline, and a small zip could unpack to gigabytes (medium)

`NAME_RE` ended in `$`, which in Python also matches before a final newline, so `"abc\n"` was a
valid map name (not exploitable: every path is quoted, but a newline in a file name breaks the live
map reload). Map bundles were limited by their compressed size only. Both regexes now use `\A` and
`\Z`, and the members we extract may not add up to more than 256 MB. The fleet server uses the same
regex, so it is fixed too. New tests in `test/test_map_bundle.py`.

Commit message: `Anchor map names at the real end and cap the unpacked bundle size`

### 04: after STOP, PAUSE or E-STOP the mission could be stuck in a driving state (medium)

Commands arrive on the ROS thread, the mission runs in its own thread. If STOP set the state to
IDLE just before the mission thread set its next step's state (NAVIGATING), the thread then noticed
the cancel and returned, leaving the robot in NAVIGATING with nothing running: START was refused
("not in IDLE"), and RESUME after a pause had the same problem. An unexpected exception in the
mission thread ended it silently with the state frozen. The thread now runs through `_run_mission`,
which sets the state from why it ended (e-stop: ERROR, pause: PAUSED, stop: IDLE) and, on an
exception, stops the wheels, cancels the Nav2 goal, logs the traceback and goes to ERROR.

Commit message: `Reconcile the mission state when the mission thread ends`

### 05: one malformed rosbridge message ended a robot's fleet link for good (medium)

The fleet server's per-robot link thread only catches network errors. A `/plan` pose without the
expected keys, or a non-object message, raised `KeyError` / `TypeError` and the thread ended, so that
robot was unmanaged until the fleet server restarted. A mission state that was not a JSON object
would also have been stored and crashed every traffic tick (which, by design, makes every robot
hold). Bad messages are now skipped, and only object states are stored.

Commit message: `Keep the fleet link alive through malformed rosbridge messages`

### 06: an odd-length payload mask crashed the payload filter (low)

`reshape(-1, 2)` raises on an odd number of values. This node produces the scans the costmaps use.
The mission manager always sends pairs, so this is defensive: an odd value is dropped with a
warning, and NaN legs are ignored.

Commit message: `Payload filter: tolerate an odd-length or NaN leg mask`

### 07: a Blackpill console reply could outwait the lift task's deadline (low)

A console command that runs inside another task (for example `lift`) could wait up to 60 ms for
room in the output buffer, but the lift task's watchdog deadline is 50 ms. Now such waits stop at
20 ms (the console task itself still waits 60 ms). This was an open item from the FreeRTOS review.

Commit message: `Blackpill: cap a console job's output wait below the lift deadline`

### 08: robot setup trusted its inputs inside root shell commands (low)

`provision.py` puts the hostname and user name into `sudo bash -c` commands and the new password
into `chpasswd` (which reads `user:password` lines). The fleet server already validates the
hostname and robot ID, so this was not exploitable from the GUI today, but a new password with a
line break would have set a second account's password, and `provision.py` itself checked nothing.
It now checks the user name, the hostname (regex anchored with `\Z`) and the password at the start
of the job, before touching the Pi. User names with capital letters are refused (Linux allows them,
Raspberry Pi images don't use them).

Commit message: `Check robot setup inputs before they reach root shell commands`

## Found but not changed

| Severity | Where | What | Why it is left |
|---|---|---|---|
| High | `amr_navigation/config/navigation.yaml` `collision_monitor` | Every polygon and both scan sources are `enabled: False`: nothing outside the planner stops the robot for a sudden obstacle. | Turning it on as-is would most likely stop docking under racks (its sources are `/scan_*_filtered`, which still contain the rack legs). Needs tuning in Gazebo. Proposal: a small "stop" polygon on `/scan_front_nav` and `/scan_rear_nav` (payload-filtered), toggled off during the docking servo. |
| Medium | `navigation.yaml` `velocity_smoother` | `max_accel` and `max_decel` are 2.5 m/s². That is a hard brake for a robot carrying a raised rack. | A tuning decision; suggest 0.5 to 0.8 m/s² while carrying. |
| Medium | mission manager docking and back-off moves, teleop | They publish `/cmd_vel` directly, so they skip the velocity smoother (no acceleration limit) and the collision monitor. The bridge only caps wheel speed (150 rpm). | Their own speeds are low by parameter; an acceleration limit in the bridge would cover all paths. Worth deciding together with the collision monitor. |
| Medium | `launcher_server.py`, `fleet_server.py`, rosbridge | HTTP APIs on `0.0.0.0` with `Access-Control-Allow-Origin: *` and no authentication: any device or web page on the same network can start or stop the stack, upload maps, or drive the robot through rosbridge. | Fine for a closed lab network; a token would need GUI changes. Decide before any demo on a shared network. |
| Low | `scan_merger.py` | Publishes 720 readings while claiming exactly -180 to +180 degrees; the LaserScan convention implies 721. Also, if one lidar stops, the merged scan stops completely. | Changing the scan metadata may not match maps saved with the old laser setup in slam_toolbox. Test on a fresh map first. |
| Low | `mission_manager_node.py` teleop | Angular teleop speed is scaled by the linear speed setting; `teleop_angular_scale` is never used. | Behaviour choice; harmless. |
| Low | `MissionState.COMPLETED` | Declared, never entered. | Documented in `STATE_MACHINES.md`. |
| Low | Nav2 result waits | Waiting for a Nav2 result has no overall timeout (stop and pause work). | Nav2's progress checker covers it. |
| Info | `can_bridge` `release_host_timeout_on_start` | Starting the stack releases an e-stop latched by the host watchdog (never one from the button or a request). Deliberate and documented, but it means starting the stack ends a latch someone near the robot might not expect. | Your call; wheels stay at 0 until a command comes. |

## Work from earlier tonight (also uncommitted)

These were done before the audit and are in the working tree too. Suggested commits:

1. `Run the Blackpill and Bluepill firmware on FreeRTOS`: `STM32_CANbus_Embedded/Blackpill_CAN_Software`,
   `STM32_CANbus_Embedded/Bluepill_IMU_Node`, `STM32_CANbus_Embedded/Libraries/amr_imu/src/imu_hw.cpp`,
   `STM32_CANbus_Embedded/RTOS_GUIDE.md`, `STM32_CANbus_Embedded/README.md`. Patch 07 above touches
   `Blackpill_CAN_Software/src/console.cpp` on top of it.
2. `Add the RTOS guide as a PDF, and a Markdown to LaTeX converter`: `docs/tools/md_to_latex.py`,
   `STM32_CANbus_Embedded/rtos_figures/`, `STM32_CANbus_Embedded/RTOS_GUIDE.tex`, `RTOS_GUIDE.pdf`.
3. `Decide between FreeRTOS and Zephyr`: `RTOS_DECISION.md`, `.tex`, `.pdf`.
4. Then patches 01 to 06 and 08 in order (07 goes with the FreeRTOS commit or right after it), then this report (`AUDIT_REPORT_2026-12-16.md`, its PDF and
   `docs/audit_2026-12-16/`).

## What was checked and found sound

- Hoverboard CAN firmware: command timeout brings the motors to 0 in a controlled way; an e-stop
  keeps active braking even when command frames stop (no coasting).
- Mission manager motion loops (docking servo, drive-to-point, straight moves): every loop checks
  stop and pause each pass, has a timeout, and sends a zero twist before leaving.
- Launcher: launch commands are built from validated names and `shlex.quote`; map bundles are
  renamed on extraction, so a zip cannot write outside the maps folder.
- Fleet traffic loop: exceptions are caught; heartbeats only go out from a successful tick, so a
  broken fleet server makes the robots hold, never drive blind.
- Terminal teleop: speed limits, hold-to-drive, stop on exit.
- Launch files: every referenced config, URDF, world and script exists and is installed.
- EKF and hardware config: consistent frames, 2D mode, sensible inputs.
- GUI hold-to-drive (`useDrive.js`): losing window focus or disabling driving clears the held keys,
  and a release sends one zero, so a lost key-up cannot leave the robot driving.
- `can-watchdog`: restarts can0 only on a real transmit stall, at most every 5 s, and its stall
  logic is tested.
- `setup_pi_hardware.sh`: strict bash mode, a one-time backup of `config.txt`, a marked block that
  is replaced on every run, and validated lidar serials and roles before they reach `sed`.

## Questions for Ahmed

1. The commit was blocked on this machine. Do you want to commit the patches yourself in the order
   above, or allow commits for future overnight runs?
2. Collision monitor: shall I prepare the "stop polygon on payload-filtered scans" change on a branch
   for you to test in Gazebo?
3. Acceleration: OK to lower the smoother's limits (and add one in the CAN bridge) while carrying?
4. Will the robot ever be demonstrated on a shared or public network? If yes, the launcher, fleet
   server and rosbridge need a token.
5. Scan merger metadata (720 vs 721 readings): OK to fix it and re-make the maps?
6. Zephyr: is OTA over CAN something you actually want this year? That is the one thing that would
   change the verdict, starting with the Blackpill.

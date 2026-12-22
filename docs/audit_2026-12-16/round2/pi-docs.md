# Round 2 audit: pi-docs (Pi setup scripts and ROS 2 docs)

Scope: `RaspberryPi_ROS2/scripts/`, `RaspberryPi_ROS2/docs/`, `RaspberryPi_ROS2/README.md` and `install_dependencies.sh`.
Docs were checked against the launch files, configs, messages, `can_bridge.py`, `mission_manager_node.py`, the launcher and fleet servers, `provision.py`, the DBC and the Blackpill and Bluepill `config.h`.
Overlay parameters, the mcp251x driver, slam_toolbox, `ros2 topic hz` and rplidar_ros were checked against their upstream sources (kernel rpi-6.8.y, slam_toolbox and ros2cli `jazzy` branches).

## Findings

| Severity | File:line | What | Status |
|---|---|---|---|
| High | amr_navigation/config/slam_toolbox_localization.yaml (`map_start_pose`), navigation.launch.py | `map_start_pose` is set to the `Hang1` spawn pose for every map. In slam_toolbox (jazzy) a non-empty `map_start_pose` turns `map_start_at_dock` off, so the launch file's `map_start_at_dock: True` does nothing. On a new site map the robot starts localizing at (-1.545, 1.621), not where it is parked. Suggested fix: remove it from the yaml and have the launch file pass it only for `Hang1`. | LEFT (navigation area). launch.md now says to set it per map (patch 05) |
| Medium | scripts/99-amr-lidar.rules | The earlier patch keeps `/dev/lidar_*` on udev "change" events. I checked it: `IMPORT{db}` restores both properties and the "add" path still asks the lidar. | FIXED R2-pi-docs-01-udev-change-keeps-lidar-links |
| Medium | scripts/setup_pi_hardware.sh, config.txt block | The block was appended without a section header. If config.txt ends inside a section such as `[cm4]`, the Pi 5 ignores CAN, the LED and the USB current setting. If the last line had no newline, the start marker was glued to it, which broke that setting, and the next run could not remove the old block. The block now starts with `[all]` and the last line is ended first. | FIXED R2-pi-docs-03-setup-script-config-tail |
| Low | scripts/setup_pi_hardware.sh, `--lidar` | It always printed that `/dev/lidar_<role>` exists, even when the lidar was unplugged or held by the driver. It now checks. A hand-edited `lidars.conf` without a final newline no longer gets two entries glued together. | FIXED R2-pi-docs-03-setup-script-config-tail |
| Low | scripts/can-watchdog, `blink_led` | A watchdog killed while the LED was on left it lit. After the restart it assumed the LED was off, so on a dead bus it stayed lit and looked like traffic. It now writes 0 first. | FIXED R2-pi-docs-02-can-led-off-at-start |
| Low | scripts/lidar-id | `termios.error` is not an `OSError`, so one failing port ended `lidar-id --show` with a traceback before the other lidar was listed. | FIXED R2-pi-docs-04-lidar-id-termios-error |
| Medium | docs/hardware.md, first-drive checklist | `ros2 topic hz` with five topics fails in Jazzy, which takes one topic. | FIXED R2-pi-docs-05-docs-match-the-code |
| Medium | docs/mission_control.md | Teleop scaling was wrong (`teleop_angular_scale` is not used). The lift steps described fixed waits, but the real lift is waited for on `/lift/status` up to `lift_timeout`. The payload mask is cleared after the retreat, not before it. After an `/estop` release the state goes to IDLE by itself. | FIXED R2-pi-docs-05-docs-match-the-code |
| Low | docs/fleet.md | The setup steps left out `setup_pi_hardware.sh` and the reboot it needs. Deploy does not run that script, so a changed watchdog or udev rule never reaches the Pi. The page now says so. | FIXED R2-pi-docs-05-docs-match-the-code |
| Low | docs/ros_interfaces.md, launch.md, troubleshooting.md, hardware.md, README.md | Missing `/lift/status` and `/api/restart`, wrong lidar executable name, wrong path in the `clean_map.py` command, an MPU9250 driver on the Pi that no longer exists, missing messages, and no mention of the yellow CAN LED. | FIXED R2-pi-docs-05-docs-match-the-code |
| Low | docs/AMR_Software_Documentation.tex | Four outdated facts: lift and lights "will" be driven, the MPU9250 driver, undirected lanes, and fleet coordination as future work. Text only, no PDF built. | FIXED R2-pi-docs-05-docs-match-the-code |
| Low | docs/fleet.md, Status | It cites 19 traffic scenarios and a 40-hour soak. I found no such tests in the repository. | LEFT (the user knows whether they exist elsewhere) |
| Low | .github/workflows/ci.yml | CI does not run the new `RaspberryPi_ROS2/scripts/test`. Add `python -m pytest RaspberryPi_ROS2/scripts/test -q`. | LEFT (not my file) |
| Info | scripts/can-watchdog | If can0 exists but is down (for example `can0.service` failed at boot), the watchdog leaves it alone. A test fixes this as intended, so an operator can take it down. | LEFT (design decision) |
| Info | scripts/can-watchdog | `systemctl stop can-watchdog` can still leave the LED lit until the service starts again. | LEFT |
| OK | scripts/setup_pi_hardware.sh | `gpio-led` (gpio, label, trigger) and `mcp2515-can0` (oscillator, interrupt) parameters exist and are spelled correctly. Defaults are 16 MHz and GPIO25. The bit timing equals the Blackpill's table. Every file the script copies exists. | OK |
| OK | scripts/can-watchdog | The LED thread has its own loop, survives a missing interface, and ends without stopping the watchdog if the LED disappears. Stall and rebind logic match the mcp251x driver (driver name, counters). | OK |

## Checks run

- `bash -n` on `setup_pi_hardware.sh` and `install_dependencies.sh`: ok.
- `pyflakes` on `can-watchdog`, `lidar-id` and the new test: clean.
- `pytest` on `scripts/test` (4 new) and `amr_hardware/test/test_can_watchdog.py` (5): 9 passed. The new LED test fails on the old code.
- The config.txt section ran against a fake file ending in `[cm4]` without a newline: 8 MHz, 16 MHz, 16 MHz again, then `--usb`. One block each time, and the repeat run changed nothing.
- Bit timing run for five crystal and bitrate pairs, and bad arguments were refused.
- Relative links and anchors in the README and docs checked by script.
- `git apply --check -R` passes for patches 01 to 05.

## Not checked

- Nothing ran on a Pi: no boot with the overlays, no systemd, udev, `ip`, `tc` or real LED or lidar.
- The .tex file was not compiled.
- GUI descriptions in mission_control.md (layers, shortcuts, preview) and the traffic rules in fleet.md were compared with the code only in part.

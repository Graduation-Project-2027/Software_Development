# Round 2 audit: nav (amr_navigation, amr_mapping, amr_bringup)

Scope: launch files, YAML configs, scripts, RViz configs, package.xml and CMakeLists of `RaspberryPi_ROS2/src/amr_navigation/`, `amr_mapping/` and `amr_bringup/`.
Checked against the URDF, `hardware.yaml`, `can_bridge.py`, the mission manager's topics and parameters, `docs/ros_interfaces.md`, and the Jazzy branches of Nav2, slam_toolbox, robot_localization, launch, rclpy and ament_cmake.
No earlier nav patches existed. Line numbers refer to the files after the fixes.

## Findings

| Severity | File:line | What | Status |
|---|---|---|---|
| High | slam_toolbox_localization.yaml:23, navigation.launch.py `_start_params` | The YAML set `map_start_pose` to the Hang1 spawn pose and the launch set `map_start_at_dock: True`. slam_toolbox (`shouldStartWithPoseGraph`, same code in release 2.8.5) turns the dock flag off as soon as a pose is set. So every map started at (-1.545, 1.621). A real-site map saved from the dock starts near (0, 0), so the robot was placed about 2.2 m off, and Nav2 would drive from that wrong pose. The launch now chooses per map: the bundled Hang1 pose graph, or an exact copy of it under any name, keeps the old pose. Every other map starts at its first pose. A new argument `map_start_pose:=x,y,yaw` overrides both. Hang1 needs its pose: its first stored scan is near (-0.48, 0.17), not at the spawn pose. | FIXED R2-nav-02-start-pose-per-map |
| High | amr_mapping/CMakeLists.txt:16 | `scan_merger.py` and `payload_filter.py` are mode 100644 in git. The READMEs build with `--symlink-install`, and the ament symlink keeps the mode of the source, so on a fresh Linux clone `ros2 launch` cannot find these executables and mapping and navigation do not start. The fleet deploy is not affected (it sets 755). The scripts in amr_bringup and amr_description are not affected either (`RENAME` makes CMake copy them). The two scripts are now copied with execute permission. After editing them, run `colcon build` again. | FIXED R2-nav-04-scan-scripts-executable |
| High | mission_manager.yaml `inflation_radius_carrying` 0.25, `inflation_radius_pickup` 0.25 | Both are smaller than the robot. While carrying, the footprint is 0.525 m from centre to side. Cells more than 0.25 m from an obstacle have cost 0, and MPPI's CostCritic skips the footprint check on cost 0 cells. NavFn plans for a point. So Nav2 accepts a path whose centre passes 0.3 m from a wall, although the rack is 0.475 m wide on each side. The larger footprint does not prevent this, contrary to the comment in the YAML. Nav2 logs an error about it. | LEFT (tuning decision, other area). At least 0.80 while carrying and 0.55 for pickup makes the check work, but narrow aisles may then become unreachable. Test in Gazebo. |
| Medium | navigation.launch.py:216, mapping.launch.py:69 | RViz never opened from these two launch files, not even with `rviz:=true`. An include sets its arguments in the parent's scope, so the `rviz: false` passed to the bringup also switched off the parent's own RViz, which came later in the list. RViz now comes first. | FIXED R2-nav-01-rviz-argument-overwritten |
| Medium | navigation.launch.py `_start_params` | A wrong `map_file` was only logged by slam_toolbox, which then built an empty map with the robot at the origin while Nav2 ran. The launch now stops with a clear error. | FIXED R2-nav-02-start-pose-per-map |
| Medium | rich_teleop_tui.py:299 | On Ctrl+C, rclpy's signal handler shut ROS down before the final stop command, so publishing it raised an error. If a drive key was held, Gazebo kept driving, because its drive plugin has no command timeout. The real robot stopped after 0.5 s (bridge timeout). Round 1 listed "stop on exit" as sound; it was not for Ctrl+C. | FIXED R2-nav-03-teleop-stop-on-ctrl-c |
| Medium | navigation.launch.py:72 | `async_slam_toolbox_node` is the mapping node and never reads `mode: localization`. It keeps adding scans to the loaded pose graph, so memory grows and moved objects enter `/map`. The planner uses `/map_static`, so it is mostly shielded. RViz "2D Pose Estimate" does nothing, because only the localization node listens to `/initialpose`. | LEFT (behaviour decision). `localization_slam_toolbox_node` fixes this but cannot start at the dock: every map would need a start pose. |
| Low | navigation.yaml `TrajectoryValidator` | This block came with Kilted. Jazzy's MPPI has no such plugin and ignores it, so the footprint check it promises does not run. | LEFT (harmless, remove or keep for Kilted) |
| Low | velocity_smoother, collision_monitor and mission manager | After a Nav2 goal ends, the smoother sends zeros at 20 Hz for up to 1 s (`velocity_timeout`). They mix with the mission manager's direct `/cmd_vel` if docking starts at once, so the first second can be jerky. | LEFT (read from source, not observed). A pause of about 1.2 s before the first direct move avoids it. |
| Low | scan_merger.py:86 | The two scans can be up to 0.1 s apart, but both are placed as if taken at the newer time. At 1.2 rad/s that is up to 7 degrees of error on one half. | LEFT (improvement, needs a real-robot test) |
| Low | rich_teleop_tui.py:217 | The lift step is added on every loop, not per key press, so one tap of U or I runs the full stroke. The first command also assumes the lift is down. | LEFT (behaviour choice) |
| Info | slam_toolbox YAMLs | `mode` and `min_laser_range` are not read by the Jazzy nodes used here. The scan's own `range_min` (0.15) applies. | LEFT (no effect) |
| Info | scan_merger.py:95 | Round 1 listed 720 readings instead of 721 as an open question. slam_toolbox's `makeLaser` treats exactly this case (span of 360 degrees, 720 readings) as a full-circle lidar. 721 would switch that off. Do not change it. | OK |

## Checked and found correct

- TF: only the EKF publishes `odom` to `base_footprint`, and only slam_toolbox publishes `map` to `odom`. The Gazebo TF is not bridged and the CAN bridge sends none.
- Command chain: `cmd_vel_nav`, `cmd_vel_smoothed`, `cmd_vel`, all plain `Twist` in Jazzy, ending at the CAN bridge or Gazebo.
- QoS: scans are best effort to best effort. `/map`, `/map_static` and the leg mask are transient local on both ends. `/rack_obstacles` is latched but read as volatile; it is sent again at 3 Hz, so nothing is lost.
- Costmap sources match the payload-filtered scans. The footprint (0.70 x 0.64 m) matches the URDF.
- EKF: 15-value input lists, a 15x15 process noise matrix and a diagonal initial covariance, which Jazzy accepts. Roll and pitch are also enabled but have no effect in 2D mode.
- `use_sim_time` reaches every node. Launch arguments are declared, and referenced files are installed.
- laser_filters parameter names match the filter source.
- Nav2 parameter names: every key was searched for in the Jazzy source. The only unused ones are `TrajectoryValidator`, its two settings, and `min_height`/`max_height` on the scan sources of the disabled collision monitor.

## Checks run

- `python -m pytest -q test` in amr_navigation: 5 passed (new `test_launch.py`, launch modules replaced by stand-ins). amr_hardware: 40 passed. amr_mission_control: 116 passed.
- `python -m pyflakes` on the three packages: clean.
- `git apply --check -R` on all five patches: ok. Reversing them in order gives back the old files.
- `scan_merger.py` and `payload_filter.py` run with stand-in messages on six known points: the merged points came back within 2 cm, and points inside the mask box were removed.

## Not checked

- Nothing ran under ROS 2, Gazebo or on the robot, and no package was built. The launch changes were not started for real.
- Context7 has Nav2 but not slam_toolbox or robot_localization, so those were read from their Jazzy source on GitHub. The branch heads were read, not the installed versions (except slam_toolbox 2.8.5).
- `test_launch.py` is not in `ci.yml` yet (not my file).

## Needed in other files

- `docs/launch.md`, "Map a new site": replace the text that tells the user to edit `map_start_pose` in `slam_toolbox_localization.yaml` for each map. That key is gone from the YAML and must not come back. New text: "Localization starts at the first pose of the map, the dock where mapping began. For `Hang1` and exact copies of it, it starts at the Gazebo spawn pose. To start elsewhere, add `map_start_pose:=x,y,yaw` (metres, radians)." Also add `map_start_pose` (default empty) to the argument table, and say that a `map_file` without a `.posegraph` stops the launch.
- `docs/troubleshooting.md`, "Spawn pose vs map start": the pose is now `HANG1_START_POSE` in `navigation.launch.py`.
- `.github/workflows/ci.yml`: add `python -m pytest test -q` for `RaspberryPi_ROS2/src/amr_navigation`.

## Patches

`docs/audit_2026-12-16/patches/`: R2-nav-01-rviz-argument-overwritten, R2-nav-02-start-pose-per-map, R2-nav-03-teleop-stop-on-ctrl-c, R2-nav-04-scan-scripts-executable, R2-nav-05-launch-tests.

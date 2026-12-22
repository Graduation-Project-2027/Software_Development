# Round 2 audit: description (amr_description)

Scope: `RaspberryPi_ROS2/src/amr_description/` (xacro files, Gazebo plugins, meshes, models, worlds, launch, lift_joint_states.py, tests, CMakeLists.txt, package.xml).
Checked against `amr_bringup` (bringup.launch.py, gz_bridge.yaml, ekf.yaml), `amr_hardware` (hardware.yaml, hardware.launch.py), the scan filters and merger, the Nav2 footprint and `mission_manager.yaml`.

Line numbers refer to the files after the fixes. "Sim" means Gazebo only.

## Findings

| Severity | File:line | What | Status |
|---|---|---|---|
| High (sim) | worlds/warehouse_v2.sdf, worlds/boxed_nav_test.sdf | Neither world loaded the Gazebo IMU system, so `imu/data` never published in simulation. The fix was already applied. The old patch rewrote every line because of line endings, so I regenerated it. It now holds only the added lines. | FIXED R2-description-01-gz-imu-system |
| High (sim) | lift.urdf.xacro:47, amr.gazebo:36, models/rack/model.sdf:5-9, mission_manager.yaml:54 | A rack cannot be lifted in Gazebo at the configured `lift_height` of 0.05 m. The lowered platform top is 0.303 m above the floor and the rack underside is at 0.350 m, so 0.05 m reaches only 0.353 m. The lift controller is almost purely proportional (10000 N/m). At first contact it can push with about 20 N, but the rack weighs 147 N. The rack stays on its legs, and the mission carries on because in simulation it only waits a fixed time. The comment in the rack model still gives the older lift geometry (0.320 m lowered, 0.370 m raised). See "Decision for the user". This is calculated, not simulated. | LEFT (dimensions and lift stroke) |
| Medium (sim) | worlds/boxed_nav_test.sdf:66, 108, 115 | The world kept (0, 3.5) clear, but bringup.launch.py spawns the robot at (-1.545, 1.621). That left 14 mm between the robot body and `inner_box_4`, and the Nav2 footprint overlapped the box by 3.5 mm. Turning in place would hit it. I moved that box 0.6 m away in y and moved the marker to the real spawn point. A map saved from the old layout will not match; the repo has none. | FIXED R2-description-02-boxed-world-spawn |
| Low | launch/display_urdf.launch.py:34 | The xacro path was not quoted, so the viewer failed when the workspace path contained a space. bringup.launch.py already quotes it. | FIXED R2-description-03-display-path-with-spaces |
| Low | test/ | Nothing tested the whole model or the worlds. New tests cover the link tree, plugin joint names, mesh and model names with exact case, wheel size against hardware.yaml, world systems, and room to turn at the spawn point. | FIXED R2-description-04-model-tests |
| Low (sim) | lift.urdf.xacro:61-159 | Several lift inertias look far too small. `lift_link` (1.0 kg, 0.39 m long) has iyy 0.000077; a uniform plate of that size gives about 0.013. The arms, carriage and base plate show the same pattern. The tensors are mathematically valid. The parts move on position controllers, so I expect little effect. | LEFT (mechanical team should export again) |
| Info (sim) | lidar.urdf.xacro, imu.urdf.xacro:72, robot.urdf.xacro | Simulated sensors are better or slower than the real ones: lidar range is 30 m (the A1M8 reaches about 12 m) and the IMU runs at 15 Hz. | LEFT (tuning choice) |
| Info (sim) | lidar.urdf.xacro:91, imu.urdf.xacro:65 | The `<material>` blocks with nested colours are ignored by the Harmonic URDF parser, which only logs a warning. The URDF colour is used, and it is the same. | LEFT (harmless) |
| Info | lift.urdf.xacro:38 | `lift_range` is 0.0828 m and the firmware travel is 50 mm. | LEFT (known user decision) |
| OK | urdf/ | One tree of 19 links and 18 joints with `base_footprint` as the root. No duplicate names, missing links or unknown plugin joints, with and without Gazebo. Total mass is 32.9 kg. All mesh names match in case. | OK |
| OK | drivetrain.urdf.xacro, amr.gazebo | Both wheel axes are +y, so positive is forward, as on the CAN bridge. Radius 0.0825 m and separation 0.55 m match hardware.yaml and the diff-drive plugin. Wheels and casters touch the floor. | OK |
| OK | robot.urdf.xacro | Front lidar yaw is 0 and rear is 180 degrees. Frame names match the drivers and scan merger. In the lidar plane no mesh blocks the simulated +-125 degree view. The IMU axes match `base_link`. | OK |
| OK | amr.gazebo, gz_bridge.yaml | Plugin names and filenames are the Harmonic ones. Message types, directions and topics match the plugins and the real robot. | OK |
| OK | worlds/, models/ | 40 racks, no duplicate names, no overlaps between racks, or between racks and the hangar at robot height. All model folders and files exist. The warehouse spawn point has at least 0.5 m clear around it. | OK |
| OK | CMakeLists.txt, package.xml, lift_joint_states.py | Everything used at run time is installed. The linkage stays closed over the whole stroke. | OK |

## Decision for the user

How should the lift reach the rack? Settle this together with the stroke (0.0828 m or 50 mm).

- With the present URDF dimensions, a 50 mm stroke raises a rack by at most 3 mm, even with perfect control. If the real robot and racks have these dimensions, the real lift has the same problem. `lift_mount_xyz` is marked as a placeholder, so measure the lowered platform height and the rack underside first.
- In simulation the controller also sinks about 16 mm under the rack. At 0.063 m the rack would barely leave the floor. At the full 0.0828 m it would rise about 20 mm.
- For simulation, correct the mount height, and raise `p_gain` in `amr.gazebo` after testing it in Gazebo.

## Checks run

- `python -m pytest test -q` in amr_description: 34 passed (27 before). The `xacro` package is not installed here, so these ran against a small stand-in I wrote in the temp folder. CI runs them with the real `xacro`.
- `python -m pyflakes` on the package: clean.
- Temp scripts for the link tree, inertia, mesh bounds, lidar view and world overlaps.
- Read the sdformat 14, gz-sim 8 and gz-sensors 8 sources for friction, materials, the position controller and `gz_frame_id`.
- `git apply --check -R` on all four patches: ok.

Not checked: nothing was run in ROS 2, Gazebo or RViz. The look of the meshes and the 85 MB hangar model was not inspected. Real dimensions and lidar mounting angles need measuring on the robot.

## Patches

`docs/audit_2026-12-16/patches/`: R2-description-01-gz-imu-system, R2-description-02-boxed-world-spawn, R2-description-03-display-path-with-spaces, R2-description-04-model-tests.

# ROS interfaces

Topic names are identical on the real robot and in Gazebo: only the publishers of the hardware
layer change.

## TF tree

```text
map ──(slam_toolbox)──> odom ──(EKF)──> base_footprint ──> base_link ─┬─> laser_frame       (front lidar)
                                                                      ├─> laser_rear_frame  (rear lidar, yaw 180°)
                                                                      ├─> imu_link
                                                                      ├─> {left,right}_wheel_link   (drive wheels)
                                                                      ├─> {front,back}_{left,right}_caster_link
                                                                      └─> lift_base_link ─┬─> lift_link  (platform, lift_joint)
                                                                                          ├─> lift_screw
                                                                                          └─> lift_arm_b ─> lift_arm_f ─> lift_carriage
                                                                                               └─> lift_slider_l ─> lift_slider_r
```

`robot_state_publisher` publishes everything below `base_footprint` from the URDF and
`/joint_states` (wheels: CAN bridge or Gazebo; `lift_joint`: Gazebo or the CAN bridge).

The scissor lift is a closed loop driven by one motor. Only `lift_joint` (platform height,
metres) is commanded and measured. `amr_description/lift_joint_states` reads it from
`/joint_states` and publishes the screw, arm, carriage and slider angles that go with it
(exact `asin`/`acos` relations, which URDF `<mimic>` cannot express). In simulation it also
sends them to Gazebo on `/lift_sim/<joint>/cmd_pos`, so the linkage moves there too.

## Topics

### Hardware layer (`amr_hardware` on the robot, Gazebo + `ros_gz_bridge` with `sim:=true`)

| Topic | Type | Publisher | Used by |
|---|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | front RPLidar / Gazebo | scan pipeline |
| `/scan_rear` | `sensor_msgs/LaserScan` | rear RPLidar / Gazebo | scan pipeline |
| `/imu/data` | `sensor_msgs/Imu` | `can_bridge` (IMU frames 0x2A0–0x2A2, filtered on a microcontroller) / Gazebo | EKF (yaw rate, forward acceleration) |
| `/imu/mag` | `sensor_msgs/MagneticField` | `can_bridge` (frame 0x2A3, real only) | monitoring; not fused |
| `/odom` | `nav_msgs/Odometry` | `can_bridge` / Gazebo diff-drive plugin | EKF, teleop TUI |
| `/joint_states` | `sensor_msgs/JointState` | `can_bridge` (wheels, and `lift_joint` once the lift reports) / Gazebo (wheels + lift) | `robot_state_publisher` |
| `/hoverboard/status` | `amr_interfaces/HoverboardStatus` | `can_bridge` (real only) | mission manager (battery warning), monitoring |
| `/estop/status` | `amr_interfaces/SafetyStatus` | `can_bridge` (real only) | mission manager (e-stop state), monitoring |
| `/lift/status` | `amr_interfaces/LiftStatus` | `can_bridge` (real only) | mission manager (waits for the lift to arrive), monitoring |
| `/cmd_vel` | `geometry_msgs/Twist` (`linear.x`, `angular.z`) | Nav2 collision monitor, mission manager, TUI | `can_bridge` / Gazebo |
| `/lift_joint/cmd_pos` | `std_msgs/Float64` | mission manager, TUI | Gazebo lift controller; CAN bridge on the real robot |
| `/indicator` | `amr_interfaces/Indicator` (light, buzzer, phase, flags, health) | mission manager, 5 Hz | `can_bridge` → BODY_CMD (0x020): stack light, buzzer and the NeoPixel bars |
| `/clock` | `rosgraph_msgs/Clock` | Gazebo (sim only) | all nodes when `sim:=true` |

### State estimation and scan pipeline

| Topic | Type | Publisher | Used by |
|---|---|---|---|
| `/robot_description` | `std_msgs/String` | `robot_state_publisher` | RViz, Gazebo spawn |
| `/odometry/filtered` | `nav_msgs/Odometry` | EKF (`ekf_filter_node`) | Nav2, mission manager |
| `/scan_front_filtered`, `/scan_rear_filtered` | `sensor_msgs/LaserScan` | `scan_filter_front/rear` (range + ±125° FOV) | payload filter, mission manager leg detection |
| `/scan_front_nav`, `/scan_rear_nav` | `sensor_msgs/LaserScan` | `payload_filter` | costmaps, scan merger |
| `/scan_merged` | `sensor_msgs/LaserScan` | `scan_merger` (360°, frame `laser_frame`) | slam_toolbox |
| `/payload/leg_mask` | `std_msgs/Float32MultiArray` (latched) | mission manager | payload filter |

### Mapping, localization, navigation

| Topic / action | Type | Publisher | Notes |
|---|---|---|---|
| `/map` | `nav_msgs/OccupancyGrid` | slam_toolbox | mapping or localization mode |
| `/map_static` | `nav_msgs/OccupancyGrid` (latched) | `map_server_static` | saved (GUI-editable) map image; global costmap static layer when `use_edited_map:=true` |
| `/rack_obstacles` | `sensor_msgs/PointCloud2` (latched) | mission manager | legs of occupied racks, both costmaps |
| `/plan` | `nav_msgs/Path` | Nav2 planner | drawn by the GUI |
| `/cmd_vel_nav` → `/cmd_vel_smoothed` → `/cmd_vel` | `geometry_msgs/Twist` | controller → velocity smoother → collision monitor | collision monitor is a pass-through |
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | Nav2 BT navigator | used by the mission manager |
| `/follow_path` | `nav2_msgs/action/FollowPath` | Nav2 controller server | mission manager: rounded lane routes in one goal |

### Mission control

| Topic | Type | Direction | Notes |
|---|---|---|---|
| `/mission_control/command` | `std_msgs/String` (JSON) | GUI → mission manager | see [mission_control.md](mission_control.md#gui-commands) |
| `/mission_control/state` | `std_msgs/String` (JSON) | mission manager → GUI | 5 Hz |
| `/mission_control/feedback` | `std_msgs/String` | mission manager → GUI | log lines |
| `/fleet/peers` | `sensor_msgs/PointCloud2` | fleet manager → robot (rosbridge) | other robots' footprints in this robot's `base_footprint`, plus far clearing points; marked by `fleet_layer` in both costmaps |

The state JSON carries a `fleet` object (`managed`, `held`, `by`, `reason`) while a fleet manager
controls the robot. Lanes may carry `"oneway": true` (driven only in point order).

The GUI talks to ROS through `rosbridge_websocket` on port 9090; the launcher service listens on
port 8088 and the GUI dev server on 5173. Besides the mission topics, the GUI subscribes (with CBOR,
only while the matching layer is on) to `/tf`, `/tf_static`, `/map`, `/map_static`,
`/global_costmap/costmap`, `/local_costmap/costmap`, `/scan_merged`, `/scan`, `/scan_rear`,
`/rack_obstacles` and `/local_costmap/published_footprint`.

### Launcher HTTP API (`launcher_server.py`, port 8088)

| Method and path | Effect |
|---|---|
| `GET /api/status` | running, target (`real`/`sim`), mode (`navigation`/`mapping`), map, RViz, default map |
| `GET /api/logs?after=SEQ` | `ros2 launch` output since SEQ |
| `POST /api/launch?target=&mode=&map=&rviz=` | start navigation (on a map) or mapping |
| `POST /api/stop`, `POST /api/restart`, `POST /api/rviz?on=1\|0` | stop everything; stop and launch again with the same settings; open/close RViz |
| `GET /api/maps` | saved maps with size, pose graph, edited flag, default, in use |
| `GET`/`PUT /api/maps/NAME/pgm` | read / replace the map image (first edit keeps `NAME.orig.pgm`) |
| `POST /api/maps/save?name=` | save the running SLAM session (pose graph + image) |
| `POST /api/maps/NAME/rename\|duplicate?to=`, `/default`, `/revert`, `/delete`; `POST /api/maps/restore?id=` | library management (delete moves to `~/.ros/amr_map_trash`) |
| `GET`/`PUT /api/maps/NAME/bundle[?overwrite=1]` | the whole map (yaml, image, pose graph) as a zip, for fleet map sync |
| `GET`/`POST /api/robot` | identity and settings (Robot ID, name, ROS domain, speed, priority, notes; `~/.ros/amr_robot.json`) |

Editing the image of the map the stack navigates on (`PUT .../pgm`) reloads it live through
`/map_server_static/load_map`. The launcher also broadcasts a UDP beacon on port 8089 once a second.

### Fleet manager HTTP API (`fleet_server.py`, port 8090, laptop)

| Method and path | Effect |
|---|---|
| `GET /api/fleet/state` | robots, traffic (conflicts, holds), warnings, events, layout revision |
| `POST /api/fleet/robots/add?host=`, `/robots/KEY/adopt\|release\|forget` | add robots by address, add to / remove from the fleet |
| `POST /api/fleet/robots/KEY/settings\|command\|launch\|stop\|deploy` | settings, mission commands, start/stop the stack, deploy code over SSH |
| `POST /api/fleet/command`, `POST /api/fleet/tasks` | a command for every robot; dispatch a task to the best free robot |
| `GET`/`PUT /api/fleet/layout`, `POST /api/fleet/layout/import?robot=` | the shared lanes, racks and zones |
| `GET /api/fleet/maps`, `POST /maps/pull\|push`, `PUT /maps/NAME/pgm`, `POST /maps/NAME/delete` | map library, sync and live edits |
| `POST /api/fleet/provision/connect\|run`, `GET /api/fleet/jobs/ID` | set up a Pi over SSH; follow a setup/deploy job |

## Services

| Service | Type | Server | Effect |
|---|---|---|---|
| `/estop` | `std_srvs/SetBool` | `can_bridge` | `true` latches the e-stop on every CAN node (hoverboard brakes, controller cuts its power), `false` requests the release |
| `/imu/calibrate_gyro` | `std_srvs/Trigger` | `can_bridge` | sends IMU_CMD (0x2A8): the IMU's microcontroller measures the gyro bias again. Keep the robot still about a second; `/imu/data` pauses meanwhile |
| `/lift/home` | `std_srvs/Trigger` | `can_bridge` | run the lift down to its limit switches and zero there |
| `/front_lidar/start_motor`, `/front_lidar/stop_motor` (and `/rear_lidar/...`) | `std_srvs/Empty` | `rplidar` (`rplidar_composition`) | lidar motor on/off |
| `/slam_toolbox/serialize_map` | `slam_toolbox/SerializePoseGraph` | slam_toolbox | save the map for localization |
| `/local_costmap/local_costmap/set_parameters`, `/global_costmap/global_costmap/set_parameters`, `/velocity_smoother/set_parameters` | `rcl_interfaces/SetParameters` | Nav2 | used by the mission manager (footprint, inflation, speed) |

## `amr_interfaces/msg/HoverboardStatus`

10 Hz, for the drive board (`name: drive`). Fields: `header`, `name`, `node_id`, `online`, `rpm_left/right`,
`current_left/right` [A], `ticks_left/right`, `battery_voltage` [V], `battery_percent`,
`board_temperature` [°C], `error_left/right` (bitmask `ERROR_HALL_DISCONNECTED`, `ERROR_HALL_SHORT`,
`ERROR_MOTOR_STALL`), `motors_enabled`, `cmd_timeout`, `safe_state`, `estop_active`, `aux_input`,
`battery_low`, `temp_warning`, `can_error_counter`, `heartbeat`.
See [HoverboardStatus.msg](../src/amr_interfaces/msg/HoverboardStatus.msg).

## `amr_interfaces/msg/SafetyStatus`

State of the STM32F411 e-stop controller at 10 Hz. Fields: `header`, `online` (status frames
received), `estop_active`, `hoverboard_power` (relay closed), `button_pressed`, `relay_fault`
(relay opened but the hoverboard still runs), `cause` (`CAUSE_NONE`, `CAUSE_HOST_REQUEST`, `CAUSE_BUTTON`, `CAUSE_HOST_TIMEOUT`), `heartbeat`.
See [SafetyStatus.msg](../src/amr_interfaces/msg/SafetyStatus.msg).

## Parameter files

| File | Configures |
|---|---|
| `amr_hardware/config/hardware.yaml` | lidar ports/frames, CAN bridge (board id, wheel geometry, limits, IMU frame) |
| `amr_bringup/config/ekf.yaml` | EKF: fuses `/odom` (vx, vy = 0 as the non-holonomic constraint, vyaw) and `/imu/data` (vyaw, ax; not the IMU's yaw, which drifts) |
| `amr_bringup/config/gz_bridge.yaml` | Gazebo ↔ ROS topic bridge (sim only) |
| `amr_mapping/config/laser_filters.yaml` | per-lidar range and field-of-view filters |
| `amr_mapping/config/slam_toolbox_mapping.yaml` | SLAM in mapping mode (`/scan_merged`) |
| `amr_navigation/config/slam_toolbox_localization.yaml` | SLAM in localization mode, map start pose |
| `amr_navigation/config/navigation.yaml` | Nav2: MPPI (DiffDrive), costmaps, smoother, collision monitor |
| `amr_mission_control/config/mission_manager.yaml` | mission manager (footprints, docking gains, timings) — overrides code defaults |

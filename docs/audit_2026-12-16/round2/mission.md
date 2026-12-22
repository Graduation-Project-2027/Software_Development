# Round 2 audit: mission (amr_mission_control)

Scope: `RaspberryPi_ROS2/src/amr_mission_control/amr_mission_control/` (mission_manager_node.py, command_values.py, indication.py), its tests and config. The GUI, fleet_server.py, launcher_server.py, map_bundle.py and provision.py belong to other areas.

Line numbers refer to mission_manager_node.py after the fixes.

## Findings

| Severity | File:line | What | Status |
|---|---|---|---|
| High | mission_manager_node.py (_handle_pause, _handle_teleop, _handle_lift, transport steps, closed-loop drives, main) | Unsafe motion in several places. Pause ignored the RETURNING state. Teleop was accepted while the e-stop was latched. A lift command could lower the rack mid-drive. Drop insert, retreat and extract failures were ignored, so the rack could be set down short of the slot or Nav2 got a lifted rack still in the slot. The closed-loop drives kept the last `/cmd_vel` when TF was lost. A Nav2 goal accepted after a send timeout drove with nobody watching. Back-off goals could not be cancelled by STOP. Fleet retreat paths accepted NaN. Shutdown left the last velocity in force. All now stop or refuse. | FIXED R2-mission-01-unsafe-motion |
| High | mission_manager_node.py:1790-1870 | Lane routing returned True ("fine") when no lane route existed. The next step is a straight closed-loop drive that avoids nothing, so the robot crossed the warehouse in a line. It now returns False and the task fails with a message. | FIXED R2-mission-02-lane-route-failure |
| High | mission_manager_node.py:2700-2760 | `_apply_params` and `_clear_costmaps` slept and polled futures inside ROS callbacks (set_speed, carrying mode). The executor is single-threaded, so this stalled e-stop and every other command, and the polled future could never finish. Blocking waits now happen only on the mission thread. Other callers get a done-callback or a background thread. | FIXED R2-mission-03-no-blocking-in-callbacks |
| Medium | mission_manager_node.py:1113-1120 | A finished task was removed from the queue only if it was still at index 0. `return_to_dock` and `navigate_to` insert at the front while a task runs, so the finished task stayed queued and ran again. It is now removed by identity. | FIXED R2-mission-04-finished-task-rerun |
| Medium | mission_manager_node.py:506-522 | The locations file was written in place. A power cut mid-write left a truncated file and lost all racks, zones and lanes. It now writes a temp file, fsyncs and replaces. | FIXED R2-mission-05-atomic-locations-file |
| Medium | command_values.py, mission_manager_node.py handlers | GUI location, task, lift, speed and teleop commands were not validated. NaN, null or strings became NaN wheel speeds or Nav2 goals, or raised in the callback. `number()` and `site()` reject them, and `_command_cb` rejects bad commands with a log line instead of crashing. | FIXED R2-mission-06-location-command-validation |
| Medium | mission_manager_node.py (timeouts, lease, lights) | Timeouts and staleness checks used `time.time()`. A clock step (NTP sync after boot) could fire or freeze them. They now use `time.monotonic()`. The state message timestamp stays wall clock on purpose. | FIXED R2-mission-07-monotonic-clock |
| Medium | mission_manager_node.py:668-679 | `reorder_tasks` rebuilt the queue from the GUI's id list only. Any task not in the list, including one added a moment earlier or the one currently running, was deleted. A non-list `order` was iterated as is. Unlisted tasks are now kept at the end, and a bad `order` is rejected. | FIXED R2-mission-08-reorder-keeps-tasks |
| Info | mission_manager_node.py:1093 | `_handle_lift` walks `_task_queue` without `_lock`. It only reads and flips a `phase` string, and only when no mission thread is running, so no real race. | LEFT (harmless) |
| Info | mission_manager_node.py:939-960 | `update_dock` and `update_lanes` replace `_locations` entries without `_loc_lock`. The save itself is locked and atomic. The mission thread only reads these, and a dict item assignment is atomic in CPython. | LEFT (harmless) |
| OK | mission_manager_node.py `_run_mission`, `_latch_estop`, `_safety_cb`, `_handle_start/pause/resume/stop/estop_release` | State transitions checked. After STOP, PAUSE or E-STOP the mission thread ends in the state that matches the reason. START and RESUME refuse while the old thread is still alive. E-STOP release follows `/estop/status` when a controller is online. The button-pressed release is refused. | OK |
| OK | mission_manager_node.py `_handle_fleet_heartbeat` | The ttl is clamped and NaN falls back to 10 s. Lease loss holds the robot in place and a bad retreat path is dropped without dropping the lease. | OK |
| OK | mission_manager_node.py `_set_location_state` | Rejects any state other than free or occupied, and saves under `_loc_lock`. | OK |

## Checks run

- `python -m pytest -q RaspberryPi_ROS2/src/amr_mission_control/test`: 69 passed.
- `python -m pyflakes RaspberryPi_ROS2/src/amr_mission_control/amr_mission_control/*.py`: clean.
- I re-read the patches 01 to 07 against the current file. Each change is present and complete. No half-finished edit was found.
- Not run: the node itself, and the reorder fix has no unit test because the node class needs ROS 2, which is not installed on this machine.

## Patches

`docs/audit_2026-12-16/patches/`: R2-mission-01-unsafe-motion, R2-mission-02-lane-route-failure, R2-mission-03-no-blocking-in-callbacks, R2-mission-04-finished-task-rerun, R2-mission-05-atomic-locations-file, R2-mission-06-location-command-validation, R2-mission-07-monotonic-clock, R2-mission-08-reorder-keeps-tasks.

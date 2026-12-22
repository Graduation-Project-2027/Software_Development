# Round 2 audit: fleet (fleet_server.py)

Scope: `RaspberryPi_ROS2/src/amr_mission_control/fleet_server.py` and a new `test/test_fleet.py` (there were no fleet tests). Read for context only: `docs/fleet.md`, the GUI fleet code, `gui/src/lib/traffic.js`, `launcher_server.py`, and the fleet parts of `mission_manager_node.py`.

Round 1 patch 05 is in place and complete. There were no earlier R2-fleet patches. Missing authentication is a known user decision and is not repeated here.

## Findings

| Severity | File:line | What | Status |
|---|---|---|---|
| High | mission_manager_node.py `_send_follow`, fleet_server.py `_claim` | **Robots on a lane curve claim no path.** The fleet reads the path from `/plan`. As far as I know only the Nav2 planner publishes that topic. With smooth lanes on, the mission manager sends the curve straight to the controller (FollowPath) and publishes nothing. After 2 s the claim is only the robot's own position, so crossing and head-on conflicts are seen only when the robots are already within about 1.1 to 1.6 m (centre to centre). Fix: publish the remaining curve on `/plan` once a second while the goal runs, and the same for back-off paths. Do this before any two-robot test. | FIXED in the second pass, R2-fleet-11 |
| High | fleet_server.py `_traffic_tick`, traffic.js | **Three robots close together in a ring hold forever.** Each stands in the next one's way, so the hold-loop rule finds nobody with a clear path and lets nobody go. The pair rule does not help, because all three are held. I ran the tick for 5 simulated minutes with spacings of 2.8, 2.9 and 3.0 m: all three stayed held and no deadlock was reported. Smallest fix: report it to the operator. Better: after a few seconds let the robot with the most free path go. | FIXED in the second pass, R2-fleet-12 |
| High | fleet_server.py `WebSocket`, `RosLink._send`, `/api/fleet/command` | Sends had no timeout. A robot that left the Wi-Fi kept its socket open. Once the send buffer was full, the send blocked the traffic loop, so every robot lost its heartbeat and held. The fleet E-stop was sent one robot at a time while holding the main lock, so one dead robot could keep it from the others. Sends now give up after 0.5 s and the link is dropped. A link that is silent for 8 s is reopened. E-stop goes to answering robots first, without the lock, and a silent robot is no longer counted as reached. | FIXED R2-fleet-01-dead-link-blocks-fleet |
| High | fleet_server.py `_driving` | A robot returning to its dock after a transport was treated as parked. The mission manager leaves `current_step` at "dropping" when it starts the return, and that is not a travel step. So the robot claimed no path and was never held. | FIXED R2-fleet-02-claims-of-held-and-dropped-robots |
| High | fleet_server.py `_claim` | A hold could lift by itself after about 3 s. A held robot's goal is cancelled, so its `/plan` goes stale after 2 s, its claim shrank to its own position, and the conflict looked solved while the other robot was still coming. A held robot now keeps its claim, as the browser preview already does. | FIXED R2-fleet-02 |
| High | fleet_server.py `_same_map` | Two robots on the same map were not compared until both map fingerprints had been read (after a server start, or while a launcher was slow). Both could drive the same lane. An unread fingerprint now counts as the same map. | FIXED R2-fleet-02 |
| Medium | fleet_server.py `_traffic_tick` | When a robot's link closed, its claim vanished at once and the waiting robot was released after 1 s. The dropped robot may drive for 2 s on its last heartbeat. Its claim now stays until 3 s after that heartbeat. | FIXED R2-fleet-02 |
| Medium | fleet_server.py release / forget | A heartbeat sent just after `fleet_detach` would make the robot managed again, and it would then hold forever. The detach is now always the last message. If it cannot be sent, an event says so. Forgetting the robot that another one was waiting for also stopped the heartbeats for about a second. | FIXED R2-fleet-01 |
| Medium | fleet_server.py `_clean_mission`, `_clean_info` | One odd value from one robot (a pose with null, a text priority, a number as ID) stopped the traffic tick for all robots, or broke the GUI's state request. A NaN pose switched off conflict checks for that robot. The fields are now checked on arrival. A robot with a bad pose gets no heartbeat, so it holds. | FIXED R2-fleet-03-odd-robot-data-cannot-stop-traffic |
| Medium | fleet_server.py `_seen` | A robot added by name (`amr-03.local`), set up over SSH by name, or on Ethernet and Wi-Fi at once, had its link dropped every second or two, because its address appeared to change. Names are now resolved, and a working address is kept until it has been silent for 4 s. | FIXED R2-fleet-05-robot-address-flapping |
| Medium | fleet_server.py `_dispatch` | Two racks could be sent to the same free slot by two robots. The robots check occupancy only when a task starts, so the second would drive its rack into the first. A site already in another rack move is now refused (409). The dispatch also reported success when the task was never sent. | FIXED R2-fleet-07-dispatch-double-booking-and-lost-tasks |
| Medium | fleet_server.py `_set_layout` | Reported by the GUI audit and confirmed. A save without all three lists erased the missing ones on every robot, and a save from a stale GUI wrote old occupancy back. A save must now contain lanes, racks and drop zones, and the server keeps its own occupancy for sites it knows. Importing from a robot still takes that robot's occupancy, and is refused if the robot has an empty layout. | FIXED R2-fleet-08-layout-save-complete-and-keeps-occupancy |
| Medium | fleet_server.py `event` | Reported by the GUI audit and confirmed. On Windows with output redirected, an arrow in an event raised an error in the middle of a traffic tick, or after a task was already sent. Such characters are now replaced in the console output. The GUI still gets the full text. | FIXED R2-fleet-09-event-print-on-windows-pipe |
| Medium | fleet_server.py `_layout_tick`, `_save_registry` | If a robot moved a rack while the fleet server was down, the server "corrected" the robot back to the old occupancy after the restart. The last reported occupancy is now saved. | FIXED R2-fleet-06-layout-and-occupancy-sync |
| Medium | fleet_server.py `_layout_tick` | A moved rack did not raise the layout revision, so the GUI was not told to reload the layout. It now does. | FIXED R2-fleet-06 |
| Low | fleet_server.py `_layout_tick`, `_set_layout`, `_save_json` | A layout that failed to send was marked as sent and not sent again. A bad corner radius was refused only after the rest of the layout had been applied. Two threads could write the same temporary file. | FIXED R2-fleet-06 |
| Low | fleet_server.py | All ages used the wall clock. A clock step on the laptop could keep dead links "alive" or make robots hold. They now use `time.monotonic()`. Times shown in the GUI stay wall clock. | FIXED R2-fleet-04-monotonic-clock |
| Medium | launcher_server.py settings, fleet_server.py | `max_speed` is described as a cap applied when the fleet manager connects. It is only sent when the setting is edited, so after a stack restart the robot drives at its default 0.4 m/s even if the operator set less. Fix: send `set_speed` once per new link. | FIXED in the second pass, R2-fleet-13 (user decision: yes) |
| Medium | fleet_server.py `_traffic_tick` | About 3 s after a robot drops off, it disappears from `/fleet/peers` and from conflict checks, although it is still standing there. Other robots then rely on their own lidar. Keeping it as an obstacle would be safer, but someone then has to clear it after the robot is carried away. | FIXED in the second pass, R2-fleet-14 (user decision: keep it as an obstacle) |
| Medium | fleet_server.py `_map_of` | A robot whose stack was started by hand, not by its launcher, has no known map. It is never compared with robots started by the launcher, and the GUI gives no warning. | LEFT (documented rule; start stacks from the launcher) |
| Medium | GUI, mission_manager_node.py | The robot's log tells the operator to detach it from the fleet when the fleet manager is gone. I found no such button in the GUI. Restarting the robot's stack frees it. | LEFT (GUI is not my file) |
| Low | docs/fleet.md:172 | The Status section claims 19 traffic scenarios and a 40-hour soak. No such tests are in the repository. See "What the traffic tests cover" for a correct claim. | FIXED in the second pass, R2-fleet-16 |
| Low | fleet_server.py, LanesPanel.jsx | The lane corner radius slider changes only the drawing. It is never sent to the robots, which use their own parameter. | LEFT (needs a new robot command) |
| Low | mission_manager_node.py `_robot_pose` | The pose is (0, 0) until the robot has localized. The fleet then sees a robot at the map origin. Fix: report no pose until the first transform. | LEFT (not my file) |
| Low | fleet_server.py `_edit_map` | While an edited map is being sent, robots can briefly have different fingerprints and are then not compared with each other. Edit maps with the robots stopped. | LEFT (short window) |
| OK | fleet_server.py heartbeat and state fields | The heartbeat fields match what the mission manager reads, and the state fields match what the GUI reads. | OK (by reading) |

## What the traffic tests cover after the first pass

Covered in `test_fleet.py`, each as a few ticks with fixed positions, not as a drive:

- Crossing paths: exactly one robot is held, and the heartbeat tells it.
- Priority decides a crossing.
- A leader goes before a follower with higher priority.
- A parked robot is passed, not waited for.
- A hold lasts while the held robot's plan is stale, and lifts 1 s after the way is clear.
- Head-on on a lane: one robot is sent a back-off path that leads away from the other.
- A hold loop of three robots where one has a clear path: that one goes.
- A robot with right of way that stands still for 4 s passes it on.
- Different map copies are not compared; an unread fingerprint is.
- A returning robot counts as traffic. A dropped robot keeps its claim until its lease has run out.
- A forgotten robot or odd data from one robot does not stop the others.

Not covered: rack bays, refuges, back-off up a spur, a back-off that does not help, the deadlock report and alternation, a robot stuck behind a parked one, carrying robots, the contents of `/fleet/peers`, and any long run.

## Checks run

- `python -m pytest test/test_fleet.py -q`: 43 passed.
- `python -m pytest test -q` in `amr_mission_control`: run four times, all passed.
- `python -m pyflakes fleet_server.py test/test_fleet.py`: clean.
- An earlier version of the test file was run against the old code, with only its clock calls changed to suit the tests: 20 of the 26 tests that need no socket failed there. The later tests and the 4 socket tests were run only on the new code.
- The two failures another auditor saw came from my file while I was still writing it. One was a test mistake. The other was real: on Windows a released link's thread did not end. Both are fixed.
- The server was started on spare ports with a fake beacon (before patches 08 and 09). Add, command, E-stop, layout, task, maps and forget answered as expected.
- Patches 01 to 10 apply in order to the old file and give the current one, and reverse in order, last first, back to the old file. Some early ones fail `git apply --check -R` alone, because later patches change the same lines.
- Full `amr_mission_control` test run: 129 passed in 1.73s.

## Not checked

- Real robots, real rosbridge, ROS 2 and real Wi-Fi loss. The socket tests use a small fake server.
- That Nav2 publishes no `/plan` during FollowPath comes from this repository's code and from knowledge of Nav2, not from a run. Check it with `ros2 topic hz /plan` while a robot follows a lane.
- Long runs with several robots on the Python traffic code.
- SSH setup and deploy (`provision.py`).

## Patches

`docs/audit_2026-12-16/patches/`: R2-fleet-01 to R2-fleet-10 (first pass), R2-fleet-11 to R2-fleet-16 (second pass).

# Second pass

## Findings

| Severity | File | What | Status |
|---|---|---|---|
| High | mission_manager_node.py `_leave_to_lane` | **A robot backs out of a rack slot blind.** The straight move out to the lane claims no path, does not wait for a hold and has no obstacle check. Traffic control sees the robot only when it is already close to the lane. In simulation, a robot leaving a slot while another passes 2 m away ends in contact. In the random runs with rack slots, all 24 runs of 10 minutes had contact. **Do not run two robots with rack tasks until this is changed.** I tried two simple versions in the simulation: claiming the way out before moving, and also obeying holds on the way. Both still had contact in some runs, so it needs a designed fix: claim, wait, obey holds on the way out, and teach the back-off rule about robots in a slot. A test marked as expected failure shows the case. | LEFT (motion design; outside what I may change in that file) |
| High | mission_manager_node.py, new lane_path.py | The rest of a lane curve is now on `/plan` once a second, including back-offs. It is cleared at once on stop, pause, E-stop, error and at the end. In a fleet hold it stays, because the robot still claims it. The planner's own `/plan` is never cleared. After a hold the robot continues from where it stands on the route. Before, after a back-off, it could cut across to the place where the hold began, and the path in between was not claimed. | FIXED R2-fleet-11-lane-curve-on-plan |
| High | fleet_server.py, traffic.js | Tight rings: after 4 s one robot moves up, chosen by most free room, then by rank. It goes only while the stretch ahead (at least 0.6 m, or 1.5 s of driving) stays outside the conflict distance of every robot. The robot behind it already claims the spot it stands on, so for waiting robots the rule is that it may not get closer to their claims than it is. If nobody has room, all stay held and the ring is reported. | FIXED R2-fleet-12-ring-holds-and-back-off |
| High | fleet_server.py, traffic.js | Found by the head-on scenario. The robot with right of way was released as soon as the other one began to back off, and drove at it while it was still on the lane. It now waits until its next metres are clear of the other robot and the rest of its back-off. | FIXED R2-fleet-12 |
| Medium | fleet_server.py, traffic.js | Found by the random run. A circle of holds in which one robot was backing off for a robot that was itself held never ended and was never reported. The back-off is now dropped after 8 s without movement. | FIXED R2-fleet-12 |
| Low | fleet_server.py | Found by the ring runs. For a moment after a hold lifted, the robot claimed nothing until its next plan arrived. It keeps its old claim for that time. | FIXED R2-fleet-12 |
| Medium | fleet_server.py `_speed_tick` | User decision: the max speed setting is sent on every new link. | FIXED R2-fleet-13-speed-cap-on-new-link |
| Medium | fleet_server.py `_track_lost`, RobotInspector.jsx | User decision: a robot that drops off stays an obstacle until it reports its position again or the operator clears it. The dialog names the robot. The obstacle survives a restart of the server. After a crash of the laptop, robots that were still linked are not remembered. A robot that is back but not localized reports exactly (0, 0, 0); that does not count as its position. | FIXED R2-fleet-14-dropped-robot-stays-obstacle |
| Medium | mission_manager_node.py `_route_via_lanes` | On an open one-way lane, a target further along the same segment is refused with "no lane connection", because the check runs before the same-segment case. Loops are not affected. Fix: move the same-segment check above it. | LEFT (outside what I may change in that file) |
| Info | fleet_server.py, traffic.js | On two-way lanes without a side lane, right of way alternates and the operator is told, but the robots are then kept apart only by their own costmaps. One-way loops avoid this. | LEFT (as documented) |

## Tests and runs

- `test/fleet_sim.py` drives simulated robots under the real `_traffic_tick`, the real lane routing and curves of the mission manager, and the real `/plan` code. Motion, delays and Nav2's stop in front of an obstacle are simulated.
- `test/test_fleet_scenarios.py`: rings of 3 and 4 (with and without room), head-on (side lane, refuge, no way out), crossing, priority, following, parked robot, robot dropping off mid-lane, neighbouring rack bays, leaving a bay, random one-way and two-way traffic with fixed seeds.
- Minimum distance: except where noted, robot centres never came closer than the sum of the turning circles (0.95 m empty, 1.48 m with racks). The parked, dropped-off, no-way-out and rack bay tests check the free space between the footprints instead.
- `gui/test` replays 4 recorded runs from the Python side against `traffic.js` tick by tick: same holds, reasons and conflicts. It also drives the four Preview robots for a simulated hour.
- Soak, one-way: 144 runs, 24.0 simulated hours, 4 robots, 109.2 km driven; closest centres 1.11 m, closest footprints 0.23 m; runs with contact 0, with an unreported standstill 0, with a reported deadlock 0; 269 s, seeds 0-143.
- Soak, two-way: 48 runs, 8.0 simulated hours, 4 robots, 17.2 km driven; closest centres 0.85 m, closest footprints 0.06 m; runs with contact 0, with an unreported standstill 0, with a reported deadlock 43; 499 s, seeds 0-47.
- Soak, rack slots: 24 runs, 4.0 simulated hours, 4 robots, 14.5 km driven; closest centres 0.00 m, closest footprints -1.26 m; runs with contact 24, with an unreported standstill 1, with a reported deadlock 20; 54 s, seeds 0-23. This is the open finding above.
- Soak, browser Preview: 100 simulated hours, 4 robots, 8519 racks moved; closest footprints 0.04 m, longest unreported standstill 4 s; 0 bad run(s); 206 s, seeds 100-199. The Preview's robots obey holds in a slot, which the real ones do not, so it does not show the open finding.
- Final run: `python -m pytest test -q` in `amr_mission_control`: 174 passed, 1 xfailed in 26.73s. `npm test`: 18 passed. `npm run lint`: clean. GUI build to a temporary folder: ok. pyflakes: clean.

## Not checked in the second pass

- Real robots, ROS 2 and Nav2. The mission manager code ran with stand-ins for the ROS packages. Check `/plan` with `ros2 topic echo` on the first lane drive, and that it goes empty after a stop.
- The new button and dialog in the robot inspector were linted and built, not looked at in a browser.
- Real braking distances and network delays. The simulation uses 0.15 s delay and 1.5 m/s^2 braking.

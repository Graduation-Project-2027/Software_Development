# Round 2 audit: gui-lib (GUI data layer)

Scope: `RaspberryPi_ROS2/src/amr_mission_control/gui/src/lib/`, `gui/src/hooks/` except `useDrive.js`, and the GUI build config. There were no GUI tests before.
Checked against `mission_manager_node.py`, `launcher_server.py`, `fleet_server.py`, `SafetyStatus.msg`, `LiftStatus.msg`, and the installed `roslib` 2.1.0 and `cbor2`.

An earlier auditor left fixes 01 to 03 in the tree with no patches or report. I reviewed them, found them complete, and saved the patches.

Paths are relative to `gui/src/` unless they start with `../`. Line numbers refer to the files after the fixes.

## Findings

| Severity | File:line | What | Status |
|---|---|---|---|
| High | hooks/useROS.js:20, 164-178 | A link that went silent still read "Connected". When the robot drives out of Wi-Fi range the browser can keep the socket open for minutes. The console kept showing the last pose and state, and commands went into the socket buffer to arrive late. The mission manager publishes at 5 Hz, so 5 s without a state message now counts as lost: the console goes offline, drops the old sensor data and reconnects. After such a loss it only reads "Connected" once a state message arrives. | FIXED R2-gui-lib-04-rosbridge-silent-link-and-cleanup |
| High | lib/fleetClient.js:35 | A layout save made before the layout had loaded sent only the changed field, for example `{sync: true}`. The server treats missing lists as empty, so the fleet's lanes, racks and zones would be erased and the empty layout sent to every robot. The client now refuses to save an incomplete layout. | FIXED R2-gui-lib-07-fleet-layout-fresh-and-complete |
| High | hooks/useFleet.js:55-71 | Rack occupancy in the fleet view went stale. The server changes occupancy without a new layout revision, and the GUI only read the layout on a new revision. The next lane or site edit then sent the old occupancy back, which could mark a filled slot as free. The layout is now read every 2 s as well. A read that started before a save is dropped. | FIXED R2-gui-lib-07 |
| Medium | hooks/useFleet.js:36 | Leaving Preview kept the simulated layout and maps until the real ones loaded. If the real read failed they stayed, and an edit would have saved the simulated racks to the real fleet. Both are now cleared on the switch. | FIXED R2-gui-lib-07 |
| Medium | lib/previewEngine.js:108, 154, 160; hooks/useMission.js:33 | Preview could write its simulated map into the live view. The simulated boot finishes on a timer, up to 1.4 s later. Leaving Preview in that time put the simulated map under the real robot. A simulated stop could also clear the real map. The closed engine now writes to a store of its own. Also, Stop during a simulated boot no longer gets undone by that boot. | FIXED R2-gui-lib-06-preview-writes-into-live |
| Medium | hooks/useROS.js:209 | The planned path stayed on the map for good if the link dropped while it was showing. The cleanup cancelled the timer that would have cleared it. | FIXED R2-gui-lib-04 |
| Low | hooks/useROS.js:148 | `roslib` opens its socket asynchronously, so closing a connection right after creating it did nothing. The socket opened later and stayed open. It is now closed when it opens. | FIXED R2-gui-lib-04 |
| Low | hooks/useStack.js:20, 25, 37, 44 | A slow answer from the previous launcher (or Preview) was shown as the current one, and the old map list stayed when the source changed. | FIXED R2-gui-lib-05-stack-late-answers-and-log-restart |
| Low | hooks/useStack.js:113 | The launcher output froze after a launcher restart (every deploy does one), because the line numbers start again at 1. | FIXED R2-gui-lib-05 |
| Low | lib/fleetPreview.js:84, 1048 | The Preview robot's output froze after about 60 lines, because lines were numbered by position in a list that keeps only the last ones. | FIXED R2-gui-lib-08-preview-log-numbering |
| Low | lib/grid.js | Scan data at an unaligned byte offset threw an error. Truncated and 16-bit PGM images were read as garbage. | FIXED R2-gui-lib-01-grid-input-checks (earlier auditor) |
| Low | lib/live.js | Dynamic obstacle check: the search window missed its +x and +y edges, so some wall hits showed as obstacles. | FIXED R2-gui-lib-02-dynamic-window (earlier auditor) |
| Low | lib/fleetPreview.js, lib/previewEngine.js | Stop in Preview released a latched e-stop. The robot does not do that. | FIXED R2-gui-lib-03-preview-stop-keeps-estop (earlier auditor) |
| Medium | ../launcher_server.py:631 | `map_saver_cli` runs without `--free`. Nav2's documented default is 0.25. Unknown cells are stored as grey 205, which reads as 0.196, below 0.25, so they load as free floor. The planner may then route through unexplored space, and "unknown" painted in the map editor also becomes free. Hang1.yaml is fine (0.196). Fix: add `--free 0.196` to the command, and check the yaml of any newer map. The grey value is from my knowledge of Nav2, not checked on the robot. | LEFT (launcher file) |
| Medium | ../fleet_server.py `_set_layout` | A save still replaces the whole layout, including occupancy. If a robot moves a rack in the 2 s before an operator saves an edit, that change is lost. Fix: keep the server's `state` for known sites unless the request changes it on purpose, and reject a body without all three lists. | LEFT (fleet file) |
| Low | ../fleet_server.py:127 | `event()` prints text containing an arrow character. On Windows with output redirected to a file, Python uses cp1252 and the print raises UnicodeEncodeError inside the traffic tick. I hit this while running the tick here. Fix: `sys.stdout.reconfigure(errors="replace")` at startup. | LEFT (fleet file) |
| Low | lib/lanes.js:269 | The single-robot Preview routes with `laneRoute`, which ignores one-way lanes. The robot and the fleet Preview respect them. Only Preview is affected. | LEFT (simulation only) |
| Low | lib/fleetPreview.js:1052 | "Start mapping" from a fleet robot's Preview console fails with "Map 'undefined' not found". | LEFT (simulation only) |
| Info | hooks/useROS.js:29 | `/tf_static` uses a queue of 1. If a second node ever publishes static transforms, one of them could be dropped on subscribe. Today only robot_state_publisher does. | LEFT (no effect today) |
| Info | hooks/useROS.js | A URL the browser refuses (a bad `?robot=` value, or `ws://` from an https page) leaves the console on "Connecting". `roslib` only logs the error. | LEFT |
| OK | lib/lanes.js, lib/traffic.js | Corner smoothing matches `smooth_polyline`. Approach feet, claims, retreat plans and single traffic ticks match `fleet_server.py` in every random case. | OK |
| OK | lib/tf.js, lib/grid.js, lib/mission.js | Yaw from quaternion, frame chaining, map origin, y flip and row order are correct. State names, e-stop causes and lift states match the Python side and the messages. CBOR grids and scans decode to the expected types. | OK |

## Checks run

- `npm test` (new, `node --test`): 13 passed. Against the sources as I found them, 5 pass and 8 fail. The 5 cover fixes 01 and 02, which were already in, and the frame maths.
- `npm run lint`: clean. `vite build` to a temp folder: passes. `gui/dist` was not rebuilt.
- JavaScript against Python on random input: 400 polylines, 2000 approach feet, 9000 claims, 3000 retreats and 3000 traffic ticks. No differences.
- `python -m pytest -q test` in `amr_mission_control`: 115 passed, 2 failed. Both failures are in `test_fleet.py`, which another agent was writing at the time. None of my files are Python.

## Not checked

- No real browser, rosbridge or robot. The hook tests use a small stand-in for React and a fake socket.
- Traffic parity covers one tick from a fresh start, not the holds and flips that build up over many ticks.
- The components were read only where they use these files.
- CI does not run the new tests. Adding `- run: npm test` after the lint step in `.github/workflows/ci.yml` would do it (not my file).

## Patches

`docs/audit_2026-12-16/patches/`: R2-gui-lib-01 to R2-gui-lib-09. Patch 09 adds `gui/test/` and the `test` script in `package.json`. Patches 03, 06 and 08 touch the same Preview files, so apply them in order.

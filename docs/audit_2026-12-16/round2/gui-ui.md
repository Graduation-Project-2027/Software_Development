# Round 2 audit: gui-ui (mission control screens)

Scope: `RaspberryPi_ROS2/src/amr_mission_control/gui/src/`: `components/`, `App.jsx`, `main.jsx`, `styles/`, `hooks/useDrive.js`.
Read for context: the other hooks, `lib/`, `mission_manager_node.py`, `fleet_server.py`, `can_bridge.py`.
Every command name the screens send exists in the mission manager and the fleet server.

Paths below are relative to `gui/src/`. The patch numbers are short for `R2-gui-ui-NN`.

## Findings

| Severity | File | What | Status |
|---|---|---|---|
| High | hooks/useDrive.js | The robot kept driving at 10 Hz with nobody asking for it. Cases reproduced: Cmd/Win or another modifier pressed while W is held and the keyup lost; the window loses focus and the held key auto-repeats when it returns; W still down when an e-stop is released or the link comes back. Modifiers now stop the drive, and auto-repeat never starts one. | FIXED 03 |
| High | components/RobotPanel.jsx | The on-screen drive pad could stay pressed for good: hold Space on a pad key and press Tab, or hold it with one finger and switch the tab with another. The pad now lets go when it loses focus or is removed. | FIXED 03 |
| High | hooks/useDrive.js, App.jsx | A held key kept sending drive commands during an e-stop, so the robot could start moving at the moment of release. An e-stop now drops all held keys. A failed task does not, because the robot may have to be driven clear. | FIXED 03 |
| High | components/map/MapView.jsx | Double-clicking the map while using "Pick on map" for a rack placed the rack and then sent the robot to that point. The same could follow the double-click that ends a lane. | FIXED 05 |
| High | components/fleet/FleetShell.jsx, App.jsx, PanelTabs.jsx | A crash in one panel replaced the whole screen, e-stop included. A browser without WebGL hit this on the default fleet view. The map, the 3D floor and each panel now fail on their own. | FIXED 04 |
| High | styles/hmi.css | The e-stop could not be clicked while a dialog, the stack sheet or the Pi setup sheet was open. It now sits above them at all three screen sizes, and sheets open below the top bar. | FIXED 03 |
| Medium | components/TopBar.jsx | An e-stop that never reached the robot gave no sign of it. If the robot does not report the e-stop within 1.5 s, a message now says to use the button on the robot. | FIXED 03 |
| Medium | components/fleet/FleetTopBar.jsx | "E-stop all" was disabled while state polling failed or no robot was reporting. It now stays enabled while the fleet has a robot, and counts running robots without a link as not reached. | FIXED 08 |
| Medium | components/fleet/RobotInspector.jsx | In any fault the e-stop button was replaced by "Release E-stop", although a robot with a failed task can still be driven. Both are shown now. A confirm dialog also applies only to the robot it was opened for. | FIXED 08 |
| Medium | components/LocationsPanel.jsx | Coordinates could not be typed: "-1.5" became "-15". Renaming a site also rewrote its heading, rounded to whole degrees, and put back an old occupied/free state. Text is now kept as typed, and only edited fields are sent. | FIXED 06 |
| Medium | components/TopBar.jsx, map/MapView.jsx | "Return to dock" and a map double-click were accepted in the ERROR state. The mission manager queues them, so the robot drove there at the next Start. | FIXED 03, 05 |
| Medium | components/TasksPanel.jsx | "Remove" on the running task only hid it. The robot went on driving it. It is disabled until the mission is paused or stopped. | FIXED 07 |
| Medium | hooks/useDrive.js | Leaving the console while driving sent no stop. The bridge's 0.5 s timeout stopped the wheels. A zero is now sent first. | FIXED 03 |
| Low | components/RobotPanel.jsx | Lift buttons were enabled while the mission drives or in an e-stop. The speed slider moved while offline and then showed a speed the robot never got. | FIXED 03 |
| Low | components/fleet/LanesPanel.jsx, FleetShell.jsx | Escape in a site name saved the edit. Tabbing through a name changed elsewhere put the old one back. Enter on the Cancel button saved the lane being drawn. | FIXED 08 |
| Low | RobotInspector, MapSyncPanel, ConnectionNotice | Negative traffic priority could not be typed. Failures of "Remove from fleet", "Remove from library" and stack launch were not reported. | FIXED 07, 08 |
| Info | FleetTopBar.jsx | The message "E-stop reached n of m robots" was already in the working tree with no patch. Saved as 02 unchanged. Patch 01 (hidden tab) is complete. | FIXED 01, 02 |
| Medium | TopBar.jsx, StatusBar.jsx with hooks/useROS.js | With rosbridge up but no mission manager, the screen shows "Idle", a green lamp and an enabled Start before any state arrives. `useROS` should say whether a state has been received, and the bar should show "No data" until then. | LEFT (needs a change in useROS, not my file) |
| Medium | mission_manager_node.py `_handle_return_to_dock`, `_handle_navigate_to` | Both queue a drive in the ERROR state. "Dock all" still reaches e-stopped robots this way. Refuse them in ERROR. | LEFT (not my file) |
| Low | fleet_server.py `Robot.public()` | `mission` has no `error` field, so the fleet view cannot tell a failed task from an e-stop. Add `"error": m.get("error")`. The inspector already uses it. | LEFT (not my file) |
| Decision | MapView.jsx | A double-click on the map sends the robot at once, with no confirmation. | LEFT (user decision) |
| Decision | SystemSheet.jsx | "Restart" cancels a running mission without asking. "Stop" asks. | LEFT (user decision) |
| Low | useDrive.js, TasksPanel.jsx | W A S D do nothing on an Arabic keyboard layout. The queue cannot be reordered from the keyboard. | LEFT (new features) |
| Low | TopBar.jsx | While a dialog is open the e-stop works by mouse and touch. From the keyboard, Escape has to close the dialog first. | LEFT (focus is held by the dialog) |

## Checks run

- `docs/audit_2026-12-16/round2/gui-ui-browser-test.py`: the built GUI in Chromium against a fake rosbridge and a fake fleet manager. Before the fixes 4 of 28 checks passed, after them 28 of 28. One of the 24 failures ("plain double-click still sends it") came from the test counting an earlier wrong command, not from a separate bug.
- Second run in Preview mode: priority, e-stop and release in the inspector, site rename, cancelling a lane. All as expected, no page errors.
- `npx eslint .`: clean. `npx vite build` to a temp folder: passes. `npm test` (the gui-lib tests): 13 passed.
- Patches 01 to 08 apply in order, and reverse in opposite order, on a copy of the tree.

To repeat the browser test (needs Python `playwright` and `websockets`): build the GUI, then run it with the build folder as the only argument.
It writes screenshots next to that folder.

## Not checked

- A real robot, real rosbridge, a phone or tablet. Touch was simulated.
- Firefox and Safari. The phone layout fix uses the CSS `:has()` selector.
- A screen reader.
- `gui/dist` was not rebuilt. If the Pi serves an old build, run `npm run build` to get these fixes.
- Fixes checked by reading only: the running-task remove button, the failure messages, the launch error message, and the confirm dialog tied to one robot.

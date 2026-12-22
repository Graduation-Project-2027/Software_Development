# Swarm audit report, 2026-12-22

What the Claude agents audited, what they found, what was fixed and what is still open. This follows
the first audit in `AUDIT_REPORT_2026-12-16.md`, which was done by one session without a swarm.

## Read this first

- 24 audit agents ran in two batches. The first 13 were stopped early to save usage; two of them had
  finished. The other 11 finished the job.
- Every high-severity software bug they found is fixed except one (item 1 below).
- **Nothing here has run on hardware.** The firmware was built and tested on a PC, the robot code ran
  without ROS 2, and the GUI ran against fake servers. No agent committed, pushed or flashed anything.

Three high-severity items are still open:

1. **Do not run two robots with rack tasks.** A robot backs out of a rack slot without looking. In
   simulation, every run with rack slots ended in contact.
2. **The e-stop line is not protected against a short to 12 V.** RJ45 pin 3 touching pin 5 holds the
   relay closed. It needs a 125 mA fuse and a TVS diode on the relay board.
3. **The lift may not lift a rack.** With the dimensions in the model, a 50 mm stroke raises a rack by
   3 mm at most. Measure the real robot and rack.

## The agents

"Coordinator" is the main session that briefed the agents, checked their most serious claims and made
the last fixes. The model names are the ones recorded in the session files.

| Batch | Agents | Model | Tool calls | Output tokens | Result |
|---|---|---|---|---|---|
| 1, 16 December | 13 | Claude Opus 5.5 (`claude-opus-5-5`) | 502 | 344,000 | Stopped early. Hardware and hoverboard finished; fixes from seven others were kept |
| 2, 21 December | 3 | Claude Sonnet 5.5 (`claude-sonnet-5-5`), the third one finished on Sonnet 5.6 | 59 | 57,000 | Finished |
| 2, 22 December | 8 | Claude Opus 5.6 (`claude-opus-5-6`) | 393 | 533,000 | Finished |
| Total | 24 | | 954 | 935,000 | |

Two small helper agents on Claude Haiku 5.5 (`claude-haiku-5-5`) looked up datasheet and ROS
facts during batch 1. The coordinator ran on Claude Opus 5.5 and Sonnet 5.5, then on Opus 5.6 from
22 December.

One correction for the record: batch 1 was meant to continue on Sonnet, but the session files show only
Opus 5.5 for those 13 agents.

### Batch 1: 13 agents, one area each

| Area | Tool calls | Outcome |
|---|---|---|
| CAN bridge and messages | 56 | Finished, 6 patches |
| Hoverboard CAN firmware | 42 | Finished, 3 patches |
| Mission manager | 40 | Stopped, 7 patches kept |
| STM32 firmware | 46 | Stopped, 3 patches kept |
| Launcher, Pi setup, map bundles | 27 | Stopped, 2 patches kept |
| Robot description | 35 | Stopped, 1 patch kept |
| GUI interface | 42 | Stopped, 1 patch kept |
| Pi scripts and docs | 52 | Stopped, 1 patch kept |
| GUI library code | 41 | Stopped, edits kept and patched later |
| Fleet server | 18 | Stopped, nothing kept |
| Mapping, navigation, bringup | 31 | Stopped, nothing kept |
| Root docs, CI, repository | 45 | Stopped, nothing kept |
| Wiring docs against firmware | 27 | Stopped, nothing kept |

### Batch 2: 11 agents

| Area | Model | Tool calls | Patches in total |
|---|---|---|---|
| Mission manager | Sonnet 5.5 | 14 | 8 |
| STM32, first pass | Sonnet 5.5 | 27 | 5 |
| Launcher, Pi setup, map bundles | Sonnet 5.5 and 5.6 | 18 | 9 (1 by the coordinator) |
| STM32, second pass | Opus 5.6 | 59 | 11 with the first pass |
| Fleet server, two passes | Opus 5.6 | 83 | 16 |
| Navigation, mapping, bringup | Opus 5.6 | 52 | 5 |
| GUI library code | Opus 5.6 | 48 | 9 |
| GUI interface | Opus 5.6 | 46 | 8 |
| Pi scripts and docs | Opus 5.6 | 42 | 5 |
| Electrical docs | Opus 5.6 | 39 | 6 |
| Robot description | Opus 5.6 | 24 | 4 |

The repository-wide pass (links, CI, leaked secrets, leftovers) was done by the coordinator.

## Results

The area reports hold 44 high, 69 medium and 69 low rows. Some bugs were reported by two agents, so
these are rows, not separate bugs. Among the high ones, 41 are separate, and one of those was withdrawn:
the first STM32 pass "fixed" an e-stop frame order bug in the Zephyr build that the second pass showed
could not happen. That leaves 40: 37 fixed or changed, 3 open.

The wall margins count as changed: they still have to be tried on the robot.

### High-severity bugs that were fixed

| Area | What could happen |
|---|---|
| E-stop | The robot kept driving when the e-stop controller went silent. The wheels now stop |
| E-stop | An old `ESTOP=1` could go out after a release, or two e-stop frames could swap order (FreeRTOS and Arduino) |
| E-stop, Zephyr | With the CAN chip missing or unplugged, the board said "CAN ready" and sent nothing |
| Zephyr | A stuck I2C bus or a slow CAN mode change restarted the board |
| GUI | The robot kept driving after the key was released, or started moving when the e-stop was released |
| GUI | An open dialog covered the e-stop. One crashed panel removed it |
| GUI | A double-click while placing a rack sent the robot there |
| GUI | The screen said "Connected" for minutes after the robot had gone |
| GUI | Saving before the layout had loaded could erase the fleet's lanes and racks |
| Maps | New maps loaded unexplored space as free floor |
| Maps | On every map except Hang1, the robot started at Hang1's position |
| Navigation | With a rack on top, Nav2 could accept a path that hits a wall |
| Mission | With no lane route, the robot drove a straight line through the warehouse |
| Mission | Driving and lift commands were accepted at unsafe moments; changing settings froze the e-stop for a while |
| CAN bridge | A negative speed limit in the settings reversed the wheels |
| Fleet | One robot off Wi-Fi could stop traffic control and delay the fleet e-stop for the others |
| Fleet | Returning robots were ignored, waiting robots left too early, and robots on a curve claimed no path |
| Fleet | Three robots in a ring waited forever |
| Security | The web setup wrote the Pi password into a file that every user on the Pi can read |
| Security | An uploaded map could point to files outside the maps folder |
| Launcher | A cut-off map image hung the launcher; "Save map" could report success after a failure |
| Wiring docs | An old pin list would have shorted 12 V to ground |

If a Pi was set up with the GUI's setup wizard before 22 December, check the first line of
`/etc/systemd/system/amr-launcher.service`. If it is not `[Unit]`, delete that line and change the
password.

### Your decisions, and what was done

| Decision | Result |
|---|---|
| Stop the wheels when the e-stop controller is silent | Done. `require_estop_controller: false` turns it off for bench tests |
| Report a relay that does not cut the power | Done. New bit in frame 0x011, after 3 s, shown in the log and the GUI |
| Larger wall margins, no Gazebo tuning | Done: 0.80 m with a rack, 0.55 m at pickup. Recalculate with the real robot size |
| Send the speed limit again after a reconnect | Done |
| Keep a dropped robot as an obstacle until it is cleared or back | Done, with a clear button |
| Ask before a map drive and before a restart | Done |

## Still open

| Severity | What | Who |
|---|---|---|
| High | Backing out of a rack slot blind, with two or more robots | Needs a designed fix in the mission manager |
| High | 12 V short on RJ45 pin 3 | Relay board: 125 mA fuse, SMBJ5.0A, and a Schottky diode in the STM32 box |
| High | Lift height against rack height | Measure, then update the model and settings |
| Medium | Hoverboard PB8 gets 5 V while the board is off | 2.2 kohm and 3.3 kohm divider |
| Medium | Collision monitor is off, and the acceleration limits are high (from the first audit) | Decide with the real robot |
| Medium | No login on the robot's web pages | Fine on a closed network only |
| Medium | Navigation runs slam_toolbox's mapping node, so memory grows on long runs | Decide after long tests |
| Medium | On an open one-way lane, a target further along the same segment is refused | Small fix in the mission manager |
| Medium | On two-way lanes, four robots often deadlock (reported, no contact) | Use one-way loops |
| Low | The Zephyr driver can overflow on malformed CAN frames | Upstream driver |

The rest are in the "LEFT" rows of the area reports. Several rows marked LEFT there were closed later by
the coordinator: see the patches named `USER-` and `R2-final-`.

## Tests

Final run on 22 December, by the coordinator:

| Check | Result |
|---|---|
| Mission control, launcher and fleet tests | 178 passed, 1 expected failure (the open rack slot bug) |
| CAN bridge tests | 47 passed |
| Navigation, robot model, Pi script tests | 5, 34 and 4 passed. The model tests used a stand-in for `xacro`; CI uses the real one |
| GUI tests, lint, build | 20 passed, clean, builds |
| Firmware | All five STM32 builds and the hoverboard build |
| Firmware host tests | All 7 programs pass |

### Fleet simulation

Simulated hours with four robots, not real driving.

| Layout | Simulated | Contact |
|---|---|---|
| One-way loop, agent's run | 24 h, 109 km | None. Closest robot centres 1.11 m |
| One-way loop, repeated by the coordinator with new seeds | 5 h, 24 km | None. Closest 1.13 m |
| Two-way grid | 8 h, 17 km | None, but a deadlock was reported in 43 of 48 runs |
| One-way loop with rack slots | 4 h, repeated for 1 h | In every run |

These replace the earlier claim of "19 scenarios and a 40-hour soak" in `fleet.md`, which nothing in the
repository could reproduce.

## Before the robot drives

1. Rebuild the ROS workspace on the Pi and flash the STM32 at the same time. Frame 0x011 and the
   `SafetyStatus` message changed.
2. With the wheels lifted, press the e-stop button. The wheels must brake and the relay must open.
3. Unplug the STM32 box while driving with the wheels lifted. They must stop within about half a second.
4. Release the drive key, switch tabs and close the browser while driving. The wheels must stop each time.
5. With the power off, check that RJ45 pin 3 has no connection to pins 5 and 7.
6. Drive one lane and watch `/plan`. It must show the lane and go empty after a stop.

## Where everything is

- Area reports: `docs/audit_2026-12-16/round2/`, one file per area
- Every fix as a patch: `docs/audit_2026-12-16/patches/`. `R2-<area>-NN` are the swarm's, `USER-NN` your
  decisions, `R2-final-NN` the leftovers. They are already applied; within an area they build on each other
- The electrical patches apply to the Electrical_Development repository

## Suggested commits

Many files carry several changes, so these are grouped by folder. Run them in `Software_Development`.
The branch is `audit/2026-12-16`.

```
git add STM32_CANbus_Embedded RTOS_DECISION.*
git commit -m "Run the STM32 boards on FreeRTOS, add Arduino and Zephyr builds"

git add Hoverboard_Firmware
git commit -m "Hoverboard: correct the safe-state bit and feedback snapshot, add relay_fault to the DBC"

git add RaspberryPi_ROS2/src/amr_hardware RaspberryPi_ROS2/src/amr_interfaces
git commit -m "CAN bridge: stop when the e-stop controller is silent, report relay faults"

git add RaspberryPi_ROS2/src/amr_navigation RaspberryPi_ROS2/src/amr_mapping RaspberryPi_ROS2/src/amr_bringup RaspberryPi_ROS2/src/amr_description
git commit -m "Start each map at its own pose, fix the scan scripts and the simulated IMU"

git add RaspberryPi_ROS2/src/amr_mission_control
git commit -m "Mission control: fix unsafe driving, fleet traffic, map saving and Pi setup"

git add RaspberryPi_ROS2
git commit -m "Pi scripts: blink the CAN LED, harden setup; correct the docs"

git add .github docs/tools docs/diagrams docs/simulator
git commit -m "CI for the new builds and tests, add the CAN simulator"

git add -A
git commit -m "Add the audit reports and patches"
```

In `Electrical_Development`:

```
git add -A
git commit -m "Correct the wiring for the real mainboard, fuses, e-stop faults and pinout"
```

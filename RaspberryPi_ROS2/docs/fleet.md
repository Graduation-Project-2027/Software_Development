# Fleet management

Several robots, one laptop. The laptop runs the **fleet manager** (`fleet_server.py`); each robot
runs its own stack and `launcher_server.py`, from an identical copy of this repository. Robots never
talk to each other directly: the laptop sees all of them and relays what each needs to know.

![Fleet view: four robots on a one-way loop](../images/gui-fleet-3d.jpg)

## Architecture

```mermaid
flowchart LR
    subgraph Laptop
        GUI["Web GUI · Fleet + Robot console"] -- HTTP 8090 --> FS["fleet_server.py<br>discovery · traffic · maps · layout · setup"]
        FS --- PV["provision.py<br>SSH setup / deploy"]
    end
    subgraph Robot["Each robot (Raspberry Pi 5)"]
        LS["launcher_server.py :8088<br>stack, map library, identity, beacon"]
        RB["rosbridge :9090"] --- MM["mission_manager"] --- NAV["Nav2 (fleet_layer)"]
    end
    LS -- "UDP beacon :8089 (1 Hz)" --> FS
    FS -- "HTTP: settings, maps, launch" --> LS
    FS <-- "rosbridge: state, /plan, heartbeat, /fleet/peers" --> RB
    PV -- "SSH: setup, deploy" --> Robot
```

| Port | Where | What |
|---|---|---|
| 8088 | robot | `launcher_server.py`: stack control, map library, `/api/robot` identity and settings |
| 8089/udp | laptop | discovery: every launcher broadcasts a beacon once a second |
| 8090 | laptop | `fleet_server.py` HTTP API (and the built GUI, if `gui/dist` exists) |
| 9090 | robot | rosbridge, opened by the laptop to each robot in the fleet |
| 5173 | laptop | GUI dev server (`npm run dev`) |

Start on the laptop: `python3 src/amr_mission_control/fleet_server.py`, then the GUI. The laptop
needs Python 3 and, for setting up Pis, `pip install paramiko`; it does not need ROS (it reaches
the robots over rosbridge, not DDS, which also avoids DDS over Wi-Fi).

## Identity

Every robot runs the same repository. What makes it itself lives outside the workspace in
`~/.ros/amr_robot.json`: Robot ID (e.g. `AMR-03`), name, ROS domain, max speed, traffic priority,
notes. The fleet keys a robot by its **machine key** (`/etc/machine-id`), so renaming a robot keeps
its history; duplicate IDs (or SD-card clones) are flagged. A robot with no ID is *new*: it shows
under **Found on the network** until it is set up, and nothing is sent to a robot that has not been
added to the fleet. Set an ID on the robot with `launcher_server.py --set-id AMR-03`, from the setup
dialog, or as part of the SSH setup below.

Give each robot its own **ROS domain**: robots sharing a domain on one Wi-Fi mix their topics. The
launcher exports `ROS_DOMAIN_ID` to everything it starts; the fleet warns about shared domains.

## Setting up a Raspberry Pi from the GUI

**Fleet › Set up a new Raspberry Pi** turns a fresh Pi with Ubuntu Server 24.04 into a fleet robot
over SSH (`provision.py`). Enter its address, user and password; the laptop shows what it found
(Ubuntu version, board, memory, whether ROS is installed) and you choose the Robot ID, hostname
(defaults to the ID in lower case), name, ROS domain and optionally a new password. One job then:

1. sets the **hostname** and installs avahi, so the Pi answers to `amr-03` and `amr-03.local`;
2. installs **ROS 2 Jazzy** if missing, the official way (`ros2-apt-source` package, `ros-jazzy-ros-base`, `ros-dev-tools`);
3. uploads this workspace (sources only: no `build/ install/ log/`, no `node_modules`, no
   simulation-only Gazebo models; Windows line endings converted; scripts executable);
4. runs `install_dependencies.sh`, `colcon build --symlink-install --parallel-workers 2` and
   `scripts/setup_pi_hardware.sh` (CAN, I2C, lidar names, USB power);
5. sets the Robot ID and installs `launcher_server.py` as the **`amr-launcher` systemd service**
   (starts at boot; a sudoers rule lets the laptop restart it without a password);
6. installs the laptop's SSH key (`~/.ros/amr_fleet/id_rsa` on the laptop) for later deploys;
7. changes the login password, if asked (last, so the installer keeps its sudo);
8. waits for the robot's launcher, applies name and domain, and adds it to the fleet.

Afterwards reboot the Pi once (`sudo reboot`) to load the CAN, I2C and USB power settings, and name
its lidars ([hardware.md](hardware.md#3-lidars-rplidar-a1m8)).

A first setup takes 30–60 minutes on a Pi. The job runs on the laptop: the sheet can be closed and
reopened, the log streams live. The password is kept in memory for the job only. While the job runs
the user gets temporary password-less sudo (`/etc/sudoers.d/amr-provision`), removed at the end.

**Deploy code** (robot inspector) repeats upload → build → restart for a robot that is already set
up, over the laptop key. The robot's stack must be stopped first (the launcher restarts). It does
not run `setup_pi_hardware.sh`: after a change in `scripts/`, run that on the Pi by hand.

## Traffic control

The laptop runs traffic control at 5 Hz (`fleet_server.py`; the same rules run in the browser
Preview, `gui/src/lib/traffic.js`).

- **Reservations.** Each driving robot claims the next few metres of its Nav2 path (`speed × 5 s`,
  1.2–4 m). Claims closer than both robots' radii plus 0.15 m conflict. The path comes from `/plan`.
  On a lane curve the Nav2 planner is not involved, so the mission manager publishes the rest of the
  curve there itself, once a second, and clears it when the drive ends or is stopped.
- **Rack bays.** Between a site and its entry point a robot drives straight and never turns, so
  there it counts as the square it is (rack included), not the circle it sweeps when turning.
  Robots in neighbouring slots (racks 1.16 m apart, carrying racks 0.21 m apart) don't conflict;
  a robot about to turn out onto the lane still does.
- **Who goes first.** A robot standing in the other's path goes first (a leader before its
  follower, a robot waiting on a lane before the one that must drive along it). Otherwise the
  traffic priority setting, then a robot carrying a rack, then whoever started driving first.
- **Hold.** The other robot holds: `mission_manager` cancels its Nav2 goal, stops, and re-sends the
  same goal (or the rest of the lane curve) when released. The task continues. Holds ride on a
  heartbeat (`fleet_heartbeat`, ttl 2 s); a robot that stops hearing from the laptop holds in place.
  Docking, lifting and the straight in/out moves are never interrupted.
- **Back off.** Head-on (each in the other's way): the robot with the shorter way out reverses
  along the lane to the nearest spot clear of the other's whole route and waits there; a robot in
  a site's spur backs up its spur instead. The other one drives on only where the way is already
  clear of the robot backing off. If the lane can't clear it, it takes a **refuge**: an
  empty robot drives in under an occupied rack, a carrying robot only into a free location; sites
  in another robot's task are never used. A robot already at the end of its spur has no back-off;
  a back-off after which neither robot moves is dropped and the deadlock breaker decides instead.
- **Loops and deadlocks.** A circle of holds (A waits for B, B for C, C for A) gives one robot
  right of way: the highest-ranked whose way is clear of every robot's body; if it doesn't move
  within 4 s another is tried. In a tight ring, where everyone stands in the next one's way, one
  robot at a time moves up after 4 s, only as far as it stays outside the conflict distance of every
  other robot and gets no closer to their claims; if none has room for that, all keep holding and the
  ring is reported to the operator. Right of way that isn't used passes on: a robot that stands still
  for 4 s (blocked by the other, or unheld and stopped by anything else its costmap sees) lets
  the other go, if the other's way is clear of it. Two robots that still block each other are
  reported for the operator, and right of way keeps alternating between them so neither
  settles; a robot stuck behind a parked one gets a **Dock** button.
- **Dropped robots.** A robot that drops off the network may drive on for up to 2 s, so its claim
  stays for 3 s. After that its last position stays an obstacle for the others (costmaps and
  "stuck behind" warnings) until it links again and reports its position, or the operator presses
  **Clear its position** in the robot inspector (`POST /api/fleet/robots/KEY/clear_obstacle`). Only
  clear it when the robot is really gone: the others will drive through that spot. To send it back to
  its dock, bring it back online first; that ends the obstacle by itself. Removing the robot from the
  fleet also clears it. The obstacle is saved in `fleet.json`, so it survives a restart of the fleet
  manager. Robots that were still linked are remembered the same way when the manager is stopped with
  Ctrl+C, but not when the laptop crashes.
- **Speed cap.** The max speed setting of a robot is sent every time its link is established, because
  a restarted stack starts at its own default. This replaces a speed set on the robot's own console.
- **Awareness.** Each robot gets the others' footprints on `/fleet/peers` (PointCloud2 in its own
  `base_footprint` frame) and marks them in both costmaps (`fleet_layer` in
  `amr_navigation/config/navigation.yaml`), so it plans around robots its lidar can't see yet.

**One-way lanes** prevent head-on meetings entirely and are the recommended setup for loops: a lane
marked one-way is only driven in the order of its points (arrows on the floor); the mission
manager's lane graph respects it.

## Lanes and sites: driving rules

With lanes defined, a robot drives on them and nowhere else during a task:

1. out of a rack slot or the dock **straight back along that site's axis** to the lane;
2. along the lanes (rounded corners, one-way respected) from where it stands to the target's
   **entry point**;
3. squares up on the spot and drives **straight in**.

Every rack, drop zone and dock has a **face**: the arrow opposite its heading. Where that arrow
meets the lane is the entry point; the robot leaves the lane exactly there, at 90° to the lane when
the face was aimed at it. In **Layout › Racks and drop zones** each site shows which lane it faces;
*Face the next lane* aims it square at another lane, *Move* re-places it (aimed at the nearest
lane). A site that isn't square to a lane is flagged.

Lanes are drawn like a schematic: points snap onto existing nodes (the lanes link there), clicking
the lane's own first point closes a loop, each end can be connected or left open. **Edit nodes**
shows every node as a handle: drag to move, drop on another node to link them, Delete to remove.

## Maps and layout

- **Map library** on the laptop (`~/.ros/amr_fleet/maps`) with content fingerprints (yaml without
  the image line, image, pose graph). Pull a map from a robot, push it to others; a robot running a
  map can't have it replaced until its stack stops. Traffic control only compares robots on the
  same copy of a map.
- **Live map editing**: paint walls / free floor / unknown on the fleet floor; Save writes the
  library copy and sends the image to every robot with that copy. A robot navigating on it reloads
  it immediately (`map_server_static/load_map`); the pose graph is untouched, so localization
  carries on.
- **Shared layout**: one set of lanes, racks and drop zones (with occupancy) for the fleet, kept
  in sync on every robot; a robot that moves a rack reports the new occupancy and the others follow.

## Files

| Laptop | |
|---|---|
| `src/amr_mission_control/fleet_server.py` | fleet manager (HTTP 8090, discovery, traffic, maps, layout, setup jobs) |
| `src/amr_mission_control/provision.py` | SSH setup and deploy jobs |
| `src/amr_mission_control/map_bundle.py` | map bundles and fingerprints (shared with the launcher) |
| `~/.ros/amr_fleet/fleet.json`, `layout.json`, `maps/`, `id_rsa` | registry, shared layout, library, deploy key |

| Robot | |
|---|---|
| `launcher_server.py` | identity (`/api/robot`), beacon, map bundles, live map reload |
| `mission_manager_node.py` | fleet hold / heartbeat / back-off, strict lane driving, one-way lanes |
| `~/.ros/amr_robot.json` | Robot ID and settings |
| `amr-launcher.service` | systemd unit installed by the setup |

## Status

What the tests in this repository reproduce, all in simulation. Run from `src/amr_mission_control`:

| Command | Covers | Result on 2026-12-22 |
|---|---|---|
| `python -m pytest test -q` | Fleet manager logic, `/plan` on lane curves, and simulated drives under the real traffic code: rings of 3 and 4 robots, head-on, crossing, priority, following, parked and dropped robots, rack bays, random traffic with 4 robots | 174 passed, 1 xfailed |
| `npm test` (in `gui/`) | The same recorded ticks give the same holds in `traffic.js`; four Preview robots for one simulated hour | 18 passed |
| `python test/fleet_soak.py --hours 24` | 4 robots on a one-way loop | 24 simulated hours, 109 km: no contact, no unreported standstill, closest robot centres 1.11 m |
| `python test/fleet_soak.py --hours 8 --layout two-way` | 4 robots on a two-way grid | 8 simulated hours, 17 km: no contact, but a reported deadlock in 43 of 48 runs and footprints as close as 0.06 m. Use one-way lanes |
| `python test/fleet_soak.py --hours 4 --layout racks` | One-way loop with rack slots | **Contact in all 24 runs**, see below |
| `node test/preview_soak.mjs 100 100` (in `gui/`) | The Preview fleet with rack transports | 100 simulated hours, 8519 racks moved: no contact, no unreported standstill |

**Known problem:** a real robot backs out of a rack slot without claiming its way and without waiting
for a hold. Another robot passing at that moment can be hit. The Preview does not show this, because
its robots obey holds in a slot. Do not run several robots with rack tasks until this is fixed in
`mission_manager_node.py`. The expected failure in the test run marks this case.

Not yet run on the real robots: the lane curve on `/plan`, Nav2 reversing along a lane for a back-off
(MPPI `vx_min` is -0.3), the in-place turn and straight moves at lane feet, `fleet_layer` with real
peers, the rosbridge link from the laptop, the SSH setup on a real Pi, and an empty robot fitting
under a rack as a refuge.

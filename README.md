# Graduation Project 2027: Software Development

This directory contains the software developed for **LEVERAGE**, the E-JUST graduation project
AMR (Autonomous Mobile Robot) that transports warehouse racks. It brings together the hoverboard
motor-controller firmware and the Raspberry Pi ROS 2 robot framework with its web mission control.

![LEVERAGE mission control: planning, live floor plan and robot panel](RaspberryPi_ROS2/images/gui-navigation-new-map.png)

| Document | For |
|---|---|
| [FEATURES.md](FEATURES.md) | Every feature, large and small, grouped for presentation |
| [STATE_MACHINES.md](STATE_MACHINES.md) | The robot's four state machines (mission, e-stop, lift, lights) with transition tables, and its control layers |
| [USER_GUIDE.md](USER_GUIDE.md) | Step-by-step: setup, mapping, maps, lanes, missions, safety, troubleshooting |
| [RaspberryPi_ROS2/README.md](RaspberryPi_ROS2/README.md) | Robot software: packages, launch files, architecture |
| [RaspberryPi_ROS2/docs/fleet.md](RaspberryPi_ROS2/docs/fleet.md) | Fleet management: several robots from one laptop, traffic rules, Pi setup over SSH |
| [Hoverboard_Firmware/README.md](Hoverboard_Firmware/README.md) | Motor controller firmware and CAN protocol |
| [Electrical_Development: docs/wiring.md](https://github.com/Graduation-Project-2027/Electrical_Development/blob/main/docs/wiring.md) | Wiring: power, CAN, e-stop chain, lift, lights, and the pinout of every controller (separate repository) |

## Launch everything (Windows or Linux)

The work is split between two machines. The robot's Pi runs ROS and starts its own services at
boot. Your laptop runs the GUI, the fleet manager and the firmware tools. The laptop can run
Windows or Linux and does not need ROS.

### What runs where

| Machine | Program | Port | How it starts |
|---|---|---|---|
| Robot (Pi 5) | `can0` link and `can-watchdog` | | systemd, at boot |
| Robot (Pi 5) | `amr-launcher` (`launcher_server.py`) | 8088, UDP beacon 8089 | systemd, at boot |
| Robot (Pi 5) | ROS stack, rosbridge | 9090 | the **Launch** button in the GUI |
| Laptop | GUI (`npm run dev`) | 5173 | you, in a terminal |
| Laptop | Fleet manager (`fleet_server.py`) | 8090 | you, in a terminal |
| Laptop | Blackpill Tool, Hoverboard Tool | | you, when flashing firmware |

The Pi services are installed once, either by **Set up a Pi** in the GUI's Fleet workspace
([fleet.md](RaspberryPi_ROS2/docs/fleet.md#setting-up-a-raspberry-pi-from-the-gui)) or by hand on
the Pi with `sudo bash scripts/setup_pi_hardware.sh` plus the launcher service
([USER_GUIDE.md §3](USER_GUIDE.md#3-start-the-robot-and-open-the-gui)).

### Laptop setup (once)

| Need | Windows | Linux (Ubuntu 24.04) |
|---|---|---|
| Python 3 with tkinter | Installer from [python.org](https://www.python.org/downloads/), tick "Add python.exe to PATH" | `sudo apt install python3 python3-tk` |
| paramiko (Pi setup over SSH) | `pip install paramiko` | `sudo apt install python3-paramiko` |
| Node.js 24 (at least 20.19 or 22.12) | LTS installer from [nodejs.org](https://nodejs.org) | `curl -fsSL https://deb.nodesource.com/setup_24.x \| sudo -E bash -`, then `sudo apt install nodejs`. Ubuntu's own package (Node 18) is too old |
| PlatformIO (firmware only) | VS Code with the PlatformIO extension | VS Code with the PlatformIO extension |
| USB access (firmware only) | ST-Link driver; [Zadig](https://zadig.akeo.ie) WinUSB for DFU ([details](STM32_CANbus_Embedded/Blackpill_CAN_Software/README.md#blackpill-tool)) | `sudo usermod -aG dialout $USER`, the [PlatformIO udev rules](https://docs.platformio.org/en/latest/core/installation/udev-rules.html), then log out and back in |

Then install the GUI's packages once (and again after a pull that changes `package.json`):

```bash
cd RaspberryPi_ROS2/src/amr_mission_control/gui
npm install
```

The first time the fleet manager runs on Windows, the firewall asks about Python. Allow it on
private networks, otherwise robots never show up in the Fleet workspace.

### Every session

1. Power the robot and wait about a minute for the Pi to boot. To check it, open
   `http://<pi-ip>:8088/api/status` in a browser; it answers with a short JSON line.
2. On the laptop, start the fleet manager in one terminal and the GUI in a second one.

   Windows (PowerShell, from the `Software_Development` folder):

   ```powershell
   cd RaspberryPi_ROS2
   python src\amr_mission_control\fleet_server.py
   ```

   ```powershell
   cd RaspberryPi_ROS2\src\amr_mission_control\gui
   npm run dev
   ```

   Linux:

   ```bash
   cd RaspberryPi_ROS2
   python3 src/amr_mission_control/fleet_server.py
   ```

   ```bash
   cd RaspberryPi_ROS2/src/amr_mission_control/gui
   npm run dev
   ```

3. Open <http://localhost:5173>. The robot appears in the **Fleet** workspace within a few
   seconds; click it to open its robot view. With one robot you can skip the fleet manager and
   go straight to `http://localhost:5173/?robot=<pi-ip>`.
4. Open **System**, pick Navigation (and a map) or Mapping, and press **Launch**. Pressing it
   again with the same settings restarts the stack. **Stop** waits until every ROS process has
   exited, so the next launch never overlaps the old one.

To stop, press **Stop** in the GUI, then Ctrl+C in both laptop terminals. The Pi can stay on or
be shut down with `sudo poweroff` over SSH.

### Flashing firmware

| Board | Windows | Linux |
|---|---|---|
| Blackpill (e-stop, lift, lights, IMU) | Double-click `STM32_CANbus_Embedded/Blackpill_CAN_Software/Blackpill Tool.bat` | `cd STM32_CANbus_Embedded/Blackpill_CAN_Software && python3 tools/blackpill_gui.py` |
| Hoverboard | Double-click `Hoverboard_Firmware/Hoverboard Tool.bat` | `cd Hoverboard_Firmware && python3 tools/hoverboard_gui.py` |
| Bluepill IMU node | `cd STM32_CANbus_Embedded\Bluepill_IMU_Node`, then `pio run -t upload` (or Upload in VS Code) | the same, with `/` |

When the Blackpill is on the laptop's USB, unplug its 5 V header wire from the robot first, and
don't power it from the Pi's USB: that once crashed the Pi's SPI and USB together. Without the
tools, `pio run -t upload` works the same on both systems.

### No robot at hand

`npm run dev` in the GUI folder and open <http://localhost:5173/?preview>. Preview simulates the
robot and a small fleet in the browser. For Gazebo you need Ubuntu 24.04 with ROS 2 Jazzy:
`bash install_dependencies.sh --sim`, build, then `ros2 launch amr_navigation navigation.launch.py sim:=true`
([launch.md](RaspberryPi_ROS2/docs/launch.md)). Gazebo does not run on Windows; use WSL 2 or a
Linux machine.

## Mission control at a glance

One browser tab runs the robot: launch mapping or navigation, map a site and save it, edit maps,
plan rack transports on smooth lanes, watch costmaps and lidars like in RViz, drive by hand and
stop everything. A built-in **Preview** simulates the robot in the browser, so the interface can
be tried with no robot or ROS (`npm run dev` in `RaspberryPi_ROS2/src/amr_mission_control/gui`,
then open <http://localhost:5173/?preview>).

| Map a new site | Save it and navigate with it |
|---|---|
| ![Mapping](RaspberryPi_ROS2/images/gui-mapping-live.png) | ![Map saved](RaspberryPi_ROS2/images/gui-map-saved.png) |

| Edit maps | Rounded lanes and junctions |
|---|---|
| ![Map editor](RaspberryPi_ROS2/images/gui-map-editor.png) | ![Lanes](RaspberryPi_ROS2/images/gui-lanes-rounded.png) |

| Launch the stack, RViz and logs | Costmaps, lidars and dynamic obstacles |
|---|---|
| ![System sheet](RaspberryPi_ROS2/images/gui-system-sheet.png) | ![Dynamic obstacle](RaspberryPi_ROS2/images/gui-goto-point-dynamic-obstacle.png) |

### Fleet

A **Fleet** workspace runs several robots from one laptop (`fleet_server.py`): robots are found on
the network automatically, shown on a 3D floor, kept apart by traffic control (path reservations,
holds, backing off along the lane, refuges), and share one map library and one lane layout. A new
Raspberry Pi is set up from the GUI over SSH: hostname, ROS 2 Jazzy, workspace upload and build,
Robot ID and a launcher that starts at boot. Robots drive on lanes only and enter every rack from
its face, straight in at 90° to the lane. Preview simulates the whole fleet.

| Four robots on a one-way loop | Lanes as a schematic, racks with their faces |
|---|---|
| ![Fleet 3D](RaspberryPi_ROS2/images/gui-fleet-3d.jpg) | ![Fleet layout](RaspberryPi_ROS2/images/gui-fleet-layout.jpg) |

## Projects

### Hoverboard firmware

[`Hoverboard_Firmware/`](Hoverboard_Firmware/) contains STM32 firmware for controlling the hoverboard motors using field-oriented control (FOC). The project includes a CAN variant for differential-drive AMR control, with per-wheel speed commands and motor/vehicle status reporting.

- Main documentation: [Hoverboard Firmware README](Hoverboard_Firmware/README.md)
- CAN message definitions: [hoverboard_can.dbc](Hoverboard_Firmware/docs/hoverboard_can.dbc)
- CAN settings and firmware configuration: [Inc/config.h](Hoverboard_Firmware/Inc/config.h)
- Default PlatformIO build variant: `VARIANT_CAN`

Build and upload using the PlatformIO extension or CLI from the firmware directory. The firmware's ST-Link upload configuration is defined in `platformio.ini`.

### E-stop controller (Blackpill)

[`STM32_CANbus_Embedded/Blackpill_CAN_Software/`](STM32_CANbus_Embedded/Blackpill_CAN_Software/README.md) is the firmware of the BODY node: a WeAct Blackpill (STM32F411CEU6) with an MCP2515 CAN controller. It is the robot's e-stop authority: it switches the relay that powers the hoverboard board, reads the e-stop button, trips when the Pi stops sending commands, and reports `SAFETY_STATUS` on the bus. It also runs the lift (two motors with encoders, homed on limit switches), the stack light and the buzzer. **Blackpill Tool.bat** builds it, uploads over SWD (ST-Link) or USB DFU, and has a serial terminal with a live status panel.

### IMU node (Bluepill)

[`STM32_CANbus_Embedded/Bluepill_IMU_Node/`](STM32_CANbus_Embedded/Bluepill_IMU_Node/README.md) reads the MPU9250 on a Bluepill (STM32F103C8) with its built-in CAN controller, runs the orientation filter at 200 Hz and sends the IMU frames 0x2A0 to 0x2A3. Today the Blackpill reads the sensor; both boards run the same code from [`STM32_CANbus_Embedded/Libraries/amr_imu`](STM32_CANbus_Embedded/Libraries/amr_imu/README.md), so moving the IMU to the node changes nothing on the Pi.

### Raspberry Pi ROS 2 framework

[`RaspberryPi_ROS2/`](RaspberryPi_ROS2/) contains the ROS 2 AMR framework that runs on the robot's Raspberry Pi 5. Its packages cover the robot description, hardware drivers (CAN bridge to the hoverboard board, the e-stop controller and the IMU, two RPLidar A1M8), mapping, localization, navigation, teleoperation, and web-based mission control. Every launch file targets the real robot by default; `sim:=true` runs the same stack in Gazebo with RViz.

- Main documentation: [ROS 2 README](RaspberryPi_ROS2/README.md)
- Launch files and workflows: [docs/launch.md](RaspberryPi_ROS2/docs/launch.md)
- Mission control and GUI: [docs/mission_control.md](RaspberryPi_ROS2/docs/mission_control.md)
- Hardware setup on the Pi 5: [docs/hardware.md](RaspberryPi_ROS2/docs/hardware.md)

On the robot:

```bash
cd RaspberryPi_ROS2
bash install_dependencies.sh            # add --sim on a development PC
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch amr_navigation navigation.launch.py              # add sim:=true for Gazebo + RViz
```

Run the dependency installer once per machine. Source the ROS and workspace setup files in each new terminal before running ROS commands.

To run everything from the GUI instead, start the launcher and the GUI once after boot and open `http://<robot-ip>:5173` ([USER_GUIDE.md](USER_GUIDE.md#3-start-the-robot-and-open-the-gui)):

```bash
python3 src/amr_mission_control/launcher_server.py
cd src/amr_mission_control/gui && npm run serve
```

> **Renamed from AGV to AMR.** Packages are now `amr_*`. Machines that built the old workspace need `rm -rf build install log` before `colcon build`; saved locations and maps are migrated automatically ([details](USER_GUIDE.md#18-upgrading-from-the-old-agv-names)).

## Software relationship

The ROS 2 framework provides the robot-level navigation and mission-control software. The hoverboard firmware provides low-level motor control and describes its CAN interface in the DBC file. The `amr_hardware/can_bridge` node implements that protocol on the Raspberry Pi. The robot is a differential drive: one mainboard (CAN node 1) drives the two hub motors on the centre axle, and four casters sit at the corners. An STM32F411CEU6 on the same bus is the e-stop controller: it switches the relay that powers the hoverboard board, and it drives the lift, the stack light and the buzzer. Odometry, telemetry and the e-stop state are published as ROS topics. How these pieces decide and hand over control is in [STATE_MACHINES.md](STATE_MACHINES.md). The bridge has not yet been validated on the assembled robot; follow the first-drive checklist in [docs/hardware.md](RaspberryPi_ROS2/docs/hardware.md).

## Requirements at a glance

- **ROS 2 framework:** Ubuntu 24.04 with ROS 2 Jazzy (Raspberry Pi 5 on the robot); the project installer handles the ROS packages, hardware driver dependencies and GUI dependencies.
- **Hoverboard firmware:** PlatformIO with the STM32 platform and an ST-Link for uploading to the target board. The firmware repository also provides a Python/Tkinter configuration and build GUI.

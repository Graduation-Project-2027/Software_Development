# State machines

The robot runs four state machines on three computers. The mission manager on the Pi decides what
the robot does. The e-stop controller and the lift controller on the Blackpill keep it safe and
move the lift. The light bars show the result. They only talk through the CAN bus, and each lower
layer stops the robot by itself when the layer above goes quiet.

Every chart here comes from the code, and each section names the file. When the code changes,
change the chart in the same commit.

- [The layers](#the-layers)
- [How the machines talk](#how-the-machines-talk)
- [1. Mission manager (Pi)](#1-mission-manager-pi)
- [2. E-stop controller (Blackpill)](#2-e-stop-controller-blackpill)
- [3. Lift controller (Blackpill)](#3-lift-controller-blackpill)
- [4. Light scenes (Blackpill or Bluepill)](#4-light-scenes-blackpill-or-bluepill)
- [Redrawing the figures](#redrawing-the-figures)

## The layers

![The robot's control layers, exploded: drive at the bottom, body controller, CAN bus, Raspberry Pi, light bars on top](docs/diagrams/safety-layers.svg)

Read it from the bottom up.

| Layer | Stops the robot when | Time |
|---|---|---|
| Drive (hoverboard board) | no wheel command (HB_CMD) arrives | 200 ms |
| Body controller | the e-stop button is pressed, the Pi asks, or HB_CMD stops (host watchdog) | 20 ms debounce, 500 ms watchdog |
| Raspberry Pi | the e-stop latches, a step fails, the GUI says pause or stop | next control cycle |
| Light bars | never: they show the state and decide nothing | |

The body controller is the e-stop authority. It cuts the hoverboard's power through a relay and
needs nothing above it to do that. If the Pi crashes, the watchdog trips. If the CAN bus is cut,
the hoverboard stops on its own timeout first.

## How the machines talk

```mermaid
flowchart LR
  GUI["Mission control GUI"] -- "start, pause, stop, e-stop" --> MM

  subgraph PI["Raspberry Pi"]
    MM["Mission manager<br/>(state machine 1)"]
    BR["CAN bridge"]
    MM -- "/cmd_vel, /lift_joint/cmd_pos,<br/>/indicator, estop service" --> BR
    BR -- "/estop/status, /lift/status,<br/>/hoverboard/status" --> MM
  end

  subgraph BODY["Blackpill (BODY)"]
    ES["E-stop controller<br/>(state machine 2)"]
    LI["Lift controller<br/>(state machine 3)"]
    ES -- "e-stop latched" --> LI
  end

  HB["Hoverboard board"]
  LT["Light scenes<br/>(state machine 4)"]

  BR -- "HB_CMD 0x201" --> HB
  BR -- "ESTOP 0x010" --> ES
  BR -- "LIFT_CMD 0x021" --> LI
  ES -- "SAFETY_STATUS 0x011" --> BR
  LI -- "LIFT_STATUS 0x022" --> BR
  HB -- "MOTION 0x281, STATUS 0x381" --> BR
  ES -- "ESTOP 0x010, relay" --> HB
  BR -- "BODY_CMD 0x020" --> LT
  ES -. "every frame on the bus" .-> LT
```

## 1. Mission manager (Pi)

Code: `RaspberryPi_ROS2/src/amr_mission_control/amr_mission_control/mission_manager_node.py`
(`MissionState`, `_handle_*`, `_execute_queue`, `_execute_transport`, `_pickup`).

![Mission manager state machine](docs/diagrams/mission-state.svg)

The same machine in Mermaid, with the transport task opened up into its steps (`_current_task_step`):

```mermaid
stateDiagram-v2
  direction LR
  [*] --> Idle
  Idle --> Running : START [e-stop released, queue not empty]
  Running --> Transport : next task is a transport
  Running --> Navigating : next task is a go-to
  Navigating --> Running : arrived
  Running --> Returning : queue empty [dock set]
  Running --> Idle : queue empty [no dock]
  Returning --> Idle : at dock

  state Transport {
    direction LR
    [*] --> ToRack
    ToRack --> Centering : at staging point
    Centering --> Lifting : under the rack
    Lifting --> ToDest : lift at height
    ToDest --> Inserting : at drop staging
    Inserting --> Dropping : in the slot
    Dropping --> [*] : lift down
  }
  Transport --> Running : rack placed

  Transport --> Paused : PAUSE
  Running --> Paused : PAUSE
  Navigating --> Paused : PAUSE
  Paused --> Running : RESUME [paused step has stopped]

  Transport --> Error : step failed
  Navigating --> Error : step failed
  Error --> Idle : e-stop released, or failure acknowledged

  note right of Error
    E-STOP enters Error from every state.
    STOP returns to Idle from every state
    unless the e-stop is still latched.
  end note
```

In the code, ToRack, ToDest and plain go-to tasks all show as `NAVIGATING`. Centering and
Inserting are `NAVIGATING` with step `centering` / `inserting`, while Lifting and Dropping are
`LIFTING` / `DROPPING`. The lights get the finer step through BODY_CMD byte 2
(`amr_mission_control/indication.py`).

| From | Event | Guard | To | Action |
|---|---|---|---|---|
| Idle | START from the GUI, or a go-to / return-to-dock request | e-stop released, queue not empty, previous run finished stopping | Running | start the mission thread |
| Running | next task | | Navigating | Nav2 goal to the staging point (transport) or the target |
| Navigating (centering) | under the rack | docking succeeded | Lifting | lift to `lift_height`, wait for LIFT_STATUS at target |
| Lifting | lift at target | | Navigating | carrying footprint on, source rack marked free |
| Navigating (inserting) | in the drop slot | | Dropping | lift to 0 |
| Dropping | lift down | | Running | destination marked occupied, task removed from the queue |
| Running | queue empty | a dock is set | Returning | Nav2 goal to the dock |
| Running | queue empty | no dock | Idle | |
| Returning | at the dock | | Idle | |
| Running, Navigating, Lifting, Dropping | PAUSE | | Paused | cancel the Nav2 goal |
| Paused | RESUME | the paused step has stopped | Running | restart the thread; a rack on board is kept |
| Navigating, Lifting, Dropping | step failed (Nav2 failure, docking failed, lift timeout or fault) | | Error | `error = task`; a rack still on board is reported |
| any | E-STOP (GUI button, or `/estop/status` reports a latch) | | Error | zero `/cmd_vel`, cancel the goal, `error = estop` |
| Error | `/estop/status` released, or the failure acknowledged | | Idle | |
| any | STOP | e-stop not latched | Idle | cancel the goal and the current task |

Running is the point where the queue loop picks the next task. The variable is set to `RUNNING` on
START and RESUME only. Between two tasks it keeps the last step's value (`DROPPING`, `NAVIGATING`)
for the moment it takes the loop to set the next one, so the GUI never shows Running between tasks.

While driving, a fleet hold (another robot has right of way) keeps the robot in Navigating, stopped,
until the fleet manager clears it. `MissionState.COMPLETED` exists in the code but nothing enters
it; the lights' "done" scene comes from the moment the queue ends instead.

## 2. E-stop controller (Blackpill)

Code: `STM32_CANbus_Embedded/Blackpill_CAN_Software/src/safety.cpp` (`Safety`), times from
`include/config.h`. Host tests: `test_host/safety_host_test.cpp`.

Two regions run side by side: the e-stop itself, and the watchdog on the Pi's wheel commands.

```mermaid
stateDiagram-v2
  state "Body controller" as Body {
    state "E-stop" as Estop {
      [*] --> Released : power-up, button up
      [*] --> Safe : power-up with the button pressed
      Released --> Braking : trip / broadcast ESTOP=1
      Braking --> Safe : wheels stopped 150 ms, no motion frames 200 ms, or 1.5 s
      Braking --> Released : ESTOP=0 [button up]
      Safe --> Released : ESTOP=0 [button up] / close relay
    }
    --
    state "Host watchdog" as Watchdog {
      [*] --> Disarmed
      Disarmed --> Armed : first HB_CMD
      Armed --> Disarmed : no HB_CMD for 500 ms / trip
      Armed --> Disarmed : e-stop released
    }
  }
```

Braking and Safe together are "latched": SAFETY_STATUS reports the e-stop active in both.
`BOOT_LATCHED 1` in `config.h` also starts in Safe, waiting for a release from the Pi.

| State | Relay | What it does |
|---|---|---|
| Released | closed | hoverboard powered, normal driving |
| Braking | still closed | the hoverboard brakes actively to 0 rpm; ESTOP=1 is sent again every 100 ms while the hoverboard does not report it is latched |
| Safe | open | hoverboard unpowered |

A trip is any of: ESTOP=1 from the Pi (cause "host request"), the button pressed for 20 ms
("button"), the watchdog ("host timeout"), or `estop` on the console. The first cause is kept until
release. A local trip is broadcast as ESTOP=1 so the hoverboard brakes at once. The relay stays
closed while braking because an unpowered hoverboard can't brake: cutting power at speed would let
the robot roll.

Release only comes from ESTOP=0, and it is refused while the button is pressed. Releasing disarms
the watchdog until the next HB_CMD, so a release typed by hand on a bench without the bridge running
doesn't trip again straight away.

## 3. Lift controller (Blackpill)

Code: `STM32_CANbus_Embedded/Blackpill_CAN_Software/src/lift.cpp` (`Lift`). Host tests:
`test_host/lift_host_test.cpp`.

```mermaid
stateDiagram-v2
  [*] --> Unhomed
  Unhomed --> Homing : HOME, or GOTO before homing
  Homing --> Idle : both limit switches [no GOTO waiting]
  Homing --> Moving : both limit switches [GOTO waiting]
  Homing --> Unhomed : STOP or e-stop
  Homing --> Fault : 20 s without the switches, or stall
  Idle --> Moving : GOTO [target outside 40 counts]
  Moving --> Idle : at target, STOP, or e-stop
  Moving --> Fault : sides 800 counts apart, or stall for 500 ms
  Fault --> Homing : HOME
  note right of Fault
    GOTO is ignored here.
    Only HOME clears a fault.
  end note
```

While the e-stop is latched both motor outputs are 0. A move in progress is dropped: the target
becomes the current height, so the lift does not start again by itself after the release. The Pi
also forgets its target on an e-stop.

## 4. Light scenes (Blackpill or Bluepill)

Code: `STM32_CANbus_Embedded/Libraries/amr_lights/src/lights_model.cpp` (`Director::update`). Host
tests: `test/lights_host_test.cpp`. Every scene is described in the
[library README](STM32_CANbus_Embedded/Libraries/amr_lights/README.md), and a preview page
(`python tools/make_preview.py` there) plays each one.

This one is a priority list more than a graph. Every 20 ms the first true condition picks the scene:

```mermaid
flowchart TD
  T{"console test or demo?"} -- yes --> S0["test / identify / demo"]
  T -- no --> B{"first 1.5 s?"} -- yes --> S1["boot"]
  B -- no --> E{"e-stop latched?"} -- yes --> S2["estop"]
  E -- no --> L{"no SAFETY_STATUS?"} -- yes --> S3["safety_lost"]
  L -- no --> F{"fault?"} -- yes --> S4["fault"]
  F -- no --> LI{"lift moving?"} -- yes --> S5["lifting / lowering"]
  LI -- no --> R{"released in the last 1.5 s?"} -- yes --> S6["released"]
  R -- no --> P{"paused or fleet hold?"} -- yes --> S7["paused"]
  P -- no --> D{"docking?"} -- yes --> S8["docking"]
  D -- no --> M{"wheels turning or mission driving?"} -- yes --> S9["driving"]
  M -- no --> DN{"mission done?"} -- yes --> S10["done"]
  DN -- no --> NP{"no BODY_CMD?"} -- yes --> S11["no_pi"]
  NP -- no --> S12["idle"]
```

Two scenes depend on memory, not only on the current frames. "Boot" counts from power-up.
"Released" starts when the e-stop goes from latched to released. The driving scene also keeps a
little state of its own: the last travel direction, the turn signal (held 400 ms after the turn)
and the brake light (held 600 ms after the speed drops).

## Redrawing the figures

The two images are SVG files made with the
[diagram-design](https://github.com/cathrynlavery/diagram-design) skill (MIT), blueprint skin. The
skill sits in `.claude/skills/diagram-design`, which git ignores; on another machine, copy the
`skills/diagram-design` folder of that repository there. The generators live in
`docs/diagrams/tools` (the projection helpers in it are copied from the skill, with its license):

```
python docs/diagrams/tools/build_safety_layers.py
python docs/diagrams/tools/build_mission_state.py
cd .claude/skills/diagram-design
python scripts/self_check.py ../../../docs/diagrams/mission-state.html
python scripts/verify_geometry.py ../../../docs/diagrams/mission-state.html
python scripts/export_svg.py ../../../docs/diagrams/safety-layers.html ../../../docs/diagrams/safety-layers.svg --system-fonts
python scripts/export_svg.py ../../../docs/diagrams/mission-state.html ../../../docs/diagrams/mission-state.svg --system-fonts
```

`--system-fonts` matters: GitHub shows SVGs as images, and an image can't load web fonts.

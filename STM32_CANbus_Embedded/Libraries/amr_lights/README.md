# amr_lights

NeoPixel (WS2812B) lights for the AMR: four 8-pixel bars on the body, two at the front and two at the
back, plus one system bar inside. All five sit on one data line. The body bars show what the robot is
doing and whether it is safe to walk up to it. The system bar has one pixel per subsystem, so you can
read CAN, the Pi, the e-stop and the rest at a glance.

Any node can drive them. The node passes in every CAN frame it receives or sends, and the library
works out the rest. Both the Blackpill (BODY) and the Bluepill (IMU node) build it with
`LIGHTS_ENABLED 1`, so the strip can go on whichever board is easier to wire.

To see every scene without the strips, run `python tools/make_preview.py`. It builds the effect code on
the laptop and writes `lights_preview.html`.

## Body scenes

Highest priority first. The first one that matches wins.

| Scene | When | Look |
|---|---|---|
| test, identify | `lights test`, `lights id` on the console | colour test and rainbow; one colour per bar |
| boot | first 1.5 s | white sweep from the centre outwards |
| estop | SAFETY_STATUS says latched, or the hoverboard reports its e-stop | 1 s of 10 Hz red strobe, then a left/right double flash over dim red |
| safety_lost | no SAFETY_STATUS for 0.5 s (after 5 s of boot grace) | red and amber swapping sides |
| fault | Pi reports an error, hoverboard motor error, lift fault | slow red breathing |
| lifting / lowering | mission phase, or the lift moving (direction from its position) | amber beacon round the robot, clockwise up, anticlockwise down |
| released | 1.5 s after the e-stop is released | green sweep outwards |
| paused | mission paused or held by fleet traffic | amber breathing |
| docking | mission centring under a rack or pushing one in | dim white with a cyan scanner at the leading end |
| driving | wheels turning, or the mission is driving | white at the leading end, red at the other, amber sequential turn signals, brake light |
| done | mission finished (the Pi sends it for 4 s) | green chase outwards |
| no_pi | no BODY_CMD for 1 s | parking lights, inner pixels breathing blue |
| idle | ready | parking lights, inner pixels breathing green |

The leading end follows the measured wheel direction. When the robot reverses, the rear bars turn
white and the front bars red. Turn signals and brake lights also come from the hoverboard's measured
wheel speeds (frame 0x281), so they work for teleop too.

The inner pixel of each body bar carries a tag. Blue means a rack is on board, purple means joystick
driving, and blinking white means held by another robot. Blinking amber means the battery is under
20 %. Blinking red means it is under 10 %, and that one shows in every scene.

## System bar

| Pixel | Shows | Colours |
|---|---|---|
| 0 node | this board is running | teal heartbeat flash; white while a console scene runs |
| 1 can | its own CAN controller | green: traffic. Green breathing: no other node talking. Amber: error passive. Red slow: bus off. Red fast: controller not started |
| 2 pi | Pi software (BODY_CMD byte 4) | green: all fine, or older Pi software. Amber: a lidar, localisation or odometry missing. Blue: CAN bridge up, mission manager not. Red blink: frames stopped |
| 3 safety | e-stop controller | green: released and powered. Amber blink: released, relay still open. Red: button. Red slow: host watchdog. Magenta: stop from the Pi. Red fast: no SAFETY_STATUS |
| 4 drive | hoverboard board | green, cyan while moving, red: motor error, amber blink: hot. Amber steady: off on purpose (e-stop). Red blink: silent |
| 5 battery | hoverboard battery estimate | green above 50 %, yellow above 20 %, red blinking below |
| 6 lift | lift | green: home, cyan: raised, blue: moving, amber: not homed / homing, red: fault. Dark until the lift reports once |
| 7 imu | IMU (either node) | green, amber blink while measuring the gyro bias, red: no sensor or silent |

During the first 5 s, a source that hasn't reported yet breathes white ("waiting") instead of showing
an alarm.

## Inputs

| Frame | Used for |
|---|---|
| 0x011 SAFETY_STATUS | e-stop scene, safety pixel. The BODY node also passes its own state every loop, so the e-stop shows even with the MCP2515 unplugged |
| 0x020 BODY_CMD | bytes 0-1: stack light mode (all the older Pi software sends). Bytes 2-4: mission phase, flags (carrying, fleet hold), Pi health |
| 0x022 LIFT_STATUS | lift scenes and pixel |
| 0x280+n HB_MOTION | direction, turn signals, brake, speed |
| 0x380+n HB_STATUS | battery, motor errors, the hoverboard's e-stop flag |
| 0x2A2 IMU_ACCEL | IMU pixel |

The Pi fills bytes 2-4 in the mission manager (`amr_mission_control/indication.py`). The CAN bridge
adds the "mission manager running" bit.

## Output

The data goes out through SPI and DMA, and the CPU only starts each transfer. Interrupts stay on, so
CAN and USB keep working while the strip updates (unlike bit-banging, which blocks for over a
millisecond per frame). Each WS2812 bit is sent as 3 to 5 SPI bits, timed for whatever SPI clock the
chip can make.

| Board | Data pin | Peripheral | SPI clock |
|---|---|---|---|
| Bluepill STM32F103 | PA7 | SPI1, DMA1 channel 3 | 2.25 MHz, 3 bits per bit (T0H 444 ns, T1H 889 ns) |
| Blackpill STM32F411 | PA10 | SPI5 (AF6), DMA2 stream 4 channel 2 | from PCLK2, e.g. 3 MHz at 96 MHz |

Frames go out at 50 Hz. Brightness is applied before gamma (about 2.2), so dim levels stay smooth.
After that, the library estimates the strip current (20 mA per colour channel at full, 1 mA idle per
pixel) and scales everything down if it would go over `LIGHTS_MAX_MA`.

Wiring, in short (full version in Electrical_Development `docs/wiring.md`):

- The strip's 5 V comes from a 5 V supply that can deliver `LIGHTS_MAX_MA`, not from the MCU board.
  Grounds are shared.
- Put a 5 V level shifter (74AHCT125 or 74HCT245, powered from 5 V) between the 3.3 V data pin and
  DIN. Without one, WS2812B pixels on 5 V often work on the bench and then flicker on the robot.
- Add a 330 ohm resistor in series at DIN and a 1000 uF capacitor across 5 V and GND at the start of the
  chain.

## Settings (include/config.h)

| Setting | Default | Meaning |
|---|---|---|
| `LIGHTS_ENABLED` | 0 | 1: build the lights in |
| `LIGHTS_PIXELS_PER_BAR` | 8 | 4 to 16 |
| `LIGHTS_CHAIN` | system, FL, FR, RR, RL | bar order from the MCU outwards; leave bars out if they aren't fitted |
| `LIGHTS_OUTER_FIRST` | FL, RR | bars whose input end is at the outer corner |
| `LIGHTS_COLOR_ORDER` | GRB | `lights::ORDER_RGB` for strips that need it |
| `LIGHTS_BRIGHTNESS` | 160 | body bars, 0-255 |
| `LIGHTS_SYSTEM_BRIGHTNESS` | 60 | system bar |
| `LIGHTS_MAX_MA` | 1500 | current cap, 0 = none |
| `LIGHTS_FAST_RPM` | 120 | wheel speed shown as full headlight brightness |
| `LIGHTS_BATTERY_LOW_PERCENT` | 20 | |
| `LIGHTS_BATTERY_CRITICAL_PERCENT` | 10 | |

`HOVERBOARD_NODE_ID` comes from the project's config too.

To find the right chain settings, type `lights id`. Each bar shows its own colour: front-left red,
front-right green, rear-left blue, rear-right yellow, system white. Pixel 0 blinks white and should
sit at the inner end of each body bar. If a bar shows the wrong colour, fix `LIGHTS_CHAIN`. If the
blinking pixel is at the outer corner, add that bar to `LIGHTS_OUTER_FIRST`.

## Console

```
lights                      scene and why, what the lights see on the bus, the system bar, the output
lights test [s]             red, green, blue, white on every pixel, then a rainbow
lights id [s]               chain order and bar ends
lights show <scene> [s]     demo a scene (lights list names them); lights auto ends it
lights on | off
lights bright <body> [system]
```

## Files

| File | |
|---|---|
| `src/lights_model.*` | frame decoding (BusView), scene choice and system bar (Director) |
| `src/lights_render.*` | the effects |
| `src/lights_output.*` | chain layout, brightness, gamma, current cap, SPI bit encoding |
| `src/ws2812_hw.*` | SPI + DMA driver for the F103 and F411 |
| `src/lights.*` | what the nodes call; reads config.h |
| `src/lights_console.*` | the `lights` command |
| `test/lights_host_test.cpp` | host tests |
| `tools/` | preview generator |

## Testing

```
g++ -std=c++17 -Wall -Wextra -Isrc test/lights_host_test.cpp src/lights_model.cpp src/lights_render.cpp src/lights_output.cpp -o lights_test && ./lights_test
```

The test feeds bus traffic to the scene logic (boot, e-stop and release, faults, lift direction,
driving with turns, brakes and reversing, older Pi software, a Pi that stops) and checks the system
bar. It also checks what the effects paint, and decodes the SPI stream back into colours at several
clock speeds. CI runs it.

## Status

| | |
|---|---|
| Verified | host tests; both firmwares build without warnings; the preview |
| Not verified | anything on real strips: SPI timing on a scope, the DMA streams, colours and brightness in daylight |

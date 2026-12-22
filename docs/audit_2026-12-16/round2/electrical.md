# Round 2 audit: electrical (Electrical_Development repository)

Scope: `README.md`, `docs/wiring.md`, `bom/`, `notes/`, `pcb/README.md`, `references/README.md` in the sibling repository `Electrical_Development`.
Checked against the Blackpill (FreeRTOS, Arduino, Zephyr) and Bluepill configs, `Hoverboard_Firmware/Inc/config.h`, `Src/can.c`, `Src/setup.c`, the DBC, `setup_pi_hardware.sh`, `safety.cpp`, `can_bridge.py`, and the 2015 mainboard schematic.

**File paths in the table and in the patches are relative to the `Electrical_Development` root**, unless they start with `Software_Development/`. Apply the patches there, in number order. They are already applied in the working tree. Line numbers refer to the files after the fixes.

## Findings

| Severity | File:line | What | Status |
|---|---|---|---|
| High | docs/wiring.md section 9 | A short from RJ45 pin 3 (relay line) to pin 5 or 7 (+12 V) in the STM32 cable or its jacks holds the e-stop relay closed. The coil gets 171 mA at 12 V, so the 1 A fuse does not blow. The 12 V also feeds back through the P-FET body diode into the box's 5 V rail and can destroy the Blackpill, so the button is dead too. The file named this risk for the Pi jack only. | Text and a power-off check FIXED R2-electrical-05. Hardware LEFT (user decision). Suggested: 125 mA fuse and SMBJ5.0A across the coil at the relay, Schottky in series in the STM32 box, or a separate cable for the relay line |
| High | Software_Development/RaspberryPi_ROS2/src/amr_hardware/amr_hardware/can_bridge.py `_step` | When BODY goes silent (no 0x011), the bridge logs a warning and keeps sending wheel commands. With the short above, the robot drives with no working button. Fix: once BODY has been seen, send 0 rpm while its status is stale. | LEFT (not my file, safety policy) |
| High | pcb/README.md | Still described an old pinout: power on RJ45 pins 4 and 5, ground on 6, 7 and 8. In the current pinout pin 4 is ground and pin 7 is +12 V, so a board built from this list shorts the supply. It also had pin 3 passing through the Pi box and no terminator there. | FIXED R2-electrical-06 |
| Medium | docs/wiring.md section 8 | The file said the TJA1050's 5 V RXD can drive mainboard PB8 directly because the pin is 5 V tolerant. The limit is VDD + 4.0 V (STM32F103xC table 7, GD32F103 table 4-1). With the relay open VDD is 0, so the limit is 4.0 V and the pin sees about 5 V at every e-stop. The 2.2k/3.3k divider gives 3.0 V, above the 1.55 V minimum high. | Text FIXED R2-electrical-04. Fitting the divider LEFT (user) |
| Medium | docs/wiring.md section 9 | Failures that were not listed: e-stop button wires shorted together (reads as not pressed), relay driver or contact wires shorted (relay never opens), MCP2515 dead from power-up (the host watchdog never arms, the relay stays closed), logic converter failing short (battery voltage on the 12 V rail). | FIXED R2-electrical-05 (text). A 15 V TVS on the 12 V rail and a second button channel are LEFT (user) |
| Medium | Software_Development/STM32_CANbus_Embedded/Blackpill_CAN_Software/src/safety.cpp `update` | Nothing notices a relay that did not open. The drive keeps sending 0x281 and BODY still reports `hoverboard_power = 0`. Fix: raise a fault if motion frames still arrive about 1.5 s after the relay was opened. | LEFT (not my file). Same logic in the Arduino and Zephyr builds should be checked |
| Medium | docs/wiring.md section 2, Ground | Heavy current shares the thin grounds. About a fifth of the lift converter's return (up to 1.5 A of 6.7 A) goes through the RJ45 ground pins. If the thick lift ground comes loose, all of it does: 2.2 A per contact, over the 1.5 A rating, with no fuse in the path. The wire to the mainboard's logic ground pad is parallel to a lead that carries up to 34 A. | FIXED R2-electrical-03 (text). Wire sizes are for the user to confirm |
| Medium | docs/wiring.md section 2 | The position of the converter input fuses was not given, and there was no wire size for the 40 A feed. A fuse at the converter leaves its thin wire protected by 40 A only. | FIXED R2-electrical-03 |
| Medium | bom/parts.csv | Out of date in 13 rows: 8 A 5 V converter, Cat 5e, 0.75 A polyfuses, one TJA1050, no terminator on the Pi module, IMU on the Pi, two jacks in the Pi box. Logic converter, Bluepill and NeoPixel parts were missing. | FIXED R2-electrical-06 |
| Low | docs/wiring.md section 3 | A polyfuse was called fine for the 3 A Pi jack. A 3 A polyfuse trips at about 5 to 6 A, close to 3 A per contact. Also, one failed +12 V contact puts 2 A on the other without any sign. | FIXED R2-electrical-03 |
| Low | whole repository | "HB PCB" was described as a custom board. It is the original mainboard. Section 8 also said pin 3 is wired jack to jack, against section 3. Shield text covered both cable types; the cables are unshielded. | FIXED R2-electrical-01. The old section anchors still work, so links from Software_Development do not break |
| Low | docs/wiring.md sections 4, 5, 6 | The STM32 box text allowed the MCP2515 on 5 V. The Pi pin table had no 3.3 V supply for the MCP2515. PA10 was missing from the pin table. The 8 MHz notes left out the Zephyr build. The Bluepill's Arduino build also has the lights. | FIXED R2-electrical-02 |
| Low | docs/wiring.md section 2 | The hoverboard end's own 12 V to 5 V converter has no fuse of its own, only the 5 A input fuse of the logic converter. | LEFT (user). 1 A suggested, listed in section 11 |
| Low | Software_Development Blackpill READMEs, "MCP2515 module supply" | They still say the module runs from 5 V and suggest a 3.3 V transceiver. It should say: MCP2515 on 3.3 V, TJA1050 on 5 V, divider on RXD. The Bluepill READMEs and `RaspberryPi_ROS2/docs/hardware.md` still say "HB PCB". | LEFT (not my files) |
| OK | docs/wiring.md | Every Blackpill and Bluepill pin, Pi GPIO, mainboard pin (PB8 = 61, PB9 = 62), CAN ID, frame layout, frame rate, 1 Mbit/s and the 16 MHz crystal match the firmware. | OK |
| OK | docs/wiring.md | A broken pin 3, a short from pin 3 to ground, an unplugged STM32 cable and a floating PB12 all open the relay. In the F411 ROM bootloader PB12 has a pull-down (AN2606 table 84), so DFU flashing also keeps it open. | OK |

## Numbers recomputed

90 % converter efficiency for the large ones, 85 % for the small ones.

| Item | Result | File says |
|---|---|---|
| Pi box, 4 A at 5.1 V | 1.89 A at 12 V (2.4 A at the converter's 5 A limit, under the 3 A fuse) | about 2 A |
| STM32 box, 0.22 A at 5 V | 0.11 A | 0.1 A |
| NeoPixels, 1.5 A at 5 V | 0.69 A (1.4 A at 3 A out, under the 2 A fuse) | 0.7 A |
| Hoverboard end, 0.15 A at 5 V | 0.07 A | 0.1 A |
| Logic rail total | 3.4 A; 1.26 A from 36 V, 1.51 A from 30 V | 3.4, 1.3, 1.5 A |
| STM32 cable with NeoPixels on it | 1.3 A, over the 1 A fuse | about 1.3 A |
| Lift converter input at 15 A out | 5.6 A at 36 V, 6.7 A at 30 V, under the 15 A fuse | a third of motor current |
| Main feed worst case | 34 + 6.7 + 1.5 = 42 A | not given before |
| RJ45 +12 V contact, Pi cable | 1 A each, 2 A if one fails | 1 A, rating 1.5 A |
| Cable drop, 1 m at 2 A | 0.14 V (24 AWG), 0.22 V (26 AWG), plus contacts | 0.2 V |
| RXD divider | 3.0 V (3.15 V at 5.25 V), limit 4.3 V | 3.0 V |
| Relay coil | 71 mA at 5 V, 171 mA and 2.1 W at 12 V, 6 V maximum | 70 mA |
| ON SWITCH contact | 1.3 to 1.4 mA through 30 kΩ, 42 V open | was "about a milliamp" |
| Jack LEDs | green 4.5 mA, yellow 4 mA | not given |
| Bus load | 2 % without the IMU, 6 % with it | same |
| Field of 40 A | 80 µT at 10 cm, 8 µT at 1 m | same |

## Questions for the user

1. Where do the relay, the two TJA1050s and the Bluepill physically sit at the hoverboard end?
2. How should the relay line be protected against a short to +12 V: fuse and TVS at the relay, or its own cable?
3. Will you fit the RXD divider at mainboard PB8?
4. Should the Pi stop the robot when BODY goes silent?
5. Do you want a second contact in the e-stop button?

## Checks run

- Script: every `PIN_*` define of the Blackpill and Bluepill has a matching row in wiring.md. Ten Zephyr overlay pins match. The Arduino Blackpill pins equal the FreeRTOS ones. The rest of the overlay was compared by reading.
- Script: all relative links and anchors in the seven Markdown files resolve.
- `bom/parts.csv` parses: 48 rows, 9 columns.
- All six patches apply in order to the saved originals and give the current files, and reverse back to the originals. `git apply --check -R` passes for patch 06.
- Datasheets read: STM32F103xC, GD32F103, AN2606, SRD relay, a 1999 preliminary TJA1050 sheet.

## Not checked

- No measurements and no hardware.
- The RJHSE-5381 datasheet could not be downloaded. The 1.5 A contact rating, the LED pin polarity and the solder pin order (pin 3 beside pin 5) are not confirmed.
- MCP2515 limits (RXCAN VDD + 1 V, 0.7 VDD on SPI, 16 MHz at 3.3 V) and the small converters' voltage ratings are from memory.
- The mainboard was compared with the 2015 schematic only. Your board revision may differ.
- The Mermaid diagrams were edited but not rendered.
- The NeoPixel system bar on Pi GPIO20 is not documented, since it is undecided.

## Patches

`docs/audit_2026-12-16/patches/`: R2-electrical-01-hoverboard-end-facts, R2-electrical-02-pins-and-can-supply, R2-electrical-03-fuses-wires-grounds, R2-electrical-04-unpowered-mcu-rxd, R2-electrical-05-estop-chain-failures, R2-electrical-06-bom-and-box-lists.

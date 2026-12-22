# Hoverboard firmware audit (round 2)

Scope: the team's VARIANT_CAN additions in `Hoverboard_Firmware/` (`Src/can.c`, `Inc/can.h`, the CAN parts of `Src/util.c`, `Src/main.c`, `Src/bldc.c`, `Src/setup.c`, `Src/stm32f1xx_it.c`, the VARIANT_CAN and CAN sections of `Inc/config.h`, `platformio.ini`, `docs/hoverboard_can.dbc`, `README.md`). The upstream FOC model code was only read to check the interfaces (`r_inpTgt` scaling, hall direction).

## Findings

| # | Severity | File:line | What | Status |
|---|----------|-----------|------|--------|
| 1 | medium | `Src/can.c` status frame (safe_state bit) | The safe_state bit was `timeoutFlgADC or timeoutFlgSerial or timeoutFlgGen`. When the e-stop is latched and the command frames stop as well, `timeoutFlgSerial` is 1 but `util.c` keeps the board in SPD_MODE (active braking). The bit then claimed "motors de-energized (OPEN_MODE)" while the wheels were being braked. The bit now reads `ctrlModReq == OPEN_MODE`, the value the motor ISR actually uses. Comments in `can.h`, `config.h` and the DBC updated to match. The Pi only passes the flag through (`hoverboard.py`, `can_bridge.py`), nothing branches on it. | FIXED, R2-hoverboard-01-safe-state-bit |
| 2 | medium | `Src/can.c:83-90`, `Inc/config.h` CAN section | Bit timing is 32 MHz / 2 / 16 tq, BS1 11, BS2 4, SJW 4: sample point 75 %, correct. The CAN tolerance for this layout is 0.98 % per node, so about 2 % mismatch against a crystal node. The board runs on the HSI, which the F103 datasheet gives as roughly -1.3 to +2 % over 0 to 70 degC. 1 Mbit/s works on the bench but is close to the limit when the board is hot. The config comment said to lower CAN_BITRATE when errors rise; that does not help, because the tolerance is a ratio of the 16-quanta layout and is the same at every bitrate. Comment corrected. Hardware choice (no crystal), so the timing itself is left. Watch `can_error_counter` in HB_STATUS during a hot run. | Comment FIXED in R2-hoverboard-03-config-comments; timing LEFT (hardware) |
| 3 | low | `Src/can.c` CAN_FeedbackTask (current average) | `curL_DC_sum`, `curR_DC_sum` and `curDC_cnt` were read one after another while the 16 kHz motor ISR updates all three. An ISR in between gave a sample count that did not match the sums (error about 1 sample in 320). The three loads are now taken with interrupts off (three instructions, no effect on motor timing). | FIXED, R2-hoverboard-02-can-snapshot-and-swj |
| 4 | low | `Src/can.c` CAN_GPIO_Init | `AFIO->MAPR` was written with SWJ_CFG = 000. SWJ_CFG is write-only, so this silently re-enables full JTAG (PA15, PB3, PB4) if anything had disabled it before. Nothing does today, so there is no behaviour change, but the comment "full SWD/JTAG kept" was only true by accident. Now writes 111 ("no effect"), the same trick ST's HAL remap macros use. | FIXED, R2-hoverboard-02-can-snapshot-and-swj |
| 5 | low | `Inc/config.h` CAN frame table | The status frame byte 6 was described as "transmit error counter". The code sends max(TEC, REC), and so does the DBC. | FIXED, R2-hoverboard-03-config-comments |
| 6 | low | `Src/util.c` e-stop block, `Src/main.c:265` | On e-stop release (ESTOP=0) the board immediately follows the last command frame, through the normal rate limiter. The firmware has no re-arm step (the "inputs below 50 before enable" check only runs when `enable == 0`). This is safe in the current system because the Pi bridge sends 0 rpm while the e-stop is active (`can_bridge.py:383`) and the BODY relay removes the board's power while latched. If a firmware-side guard is wanted: after a release, hold 0 until a command frame with both wheels near 0 has arrived. This is a design decision, so it is described here and not changed. | LEFT (design, host covers it) |
| 7 | info | `Src/can.c` CAN_RX0_IRQ | ESTOP is decoded from bit 0 only, so a byte of 0x02 means "release". This matches the DBC (1-bit signal) and the Pi encoder. If "any non-zero byte = stop" is ever wanted, BODY, Pi and DBC have to change together. | LEFT (matches DBC) |
| 8 | info | `Src/util.c:1077`, `Src/main.c:266` | `CAN_EstopActive()` is read twice per loop. A frame arriving between the two reads gives one 5 ms loop where the rate limiter state is not cleared, or moves one step. Harmless. | LEFT |
| 9 | info | `Inc/config.h` VARIANT_CAN | `DEBUG_SERIAL_USART3` is on. CAN_TIMEOUT is counted in main loops, so printf jitter lengthens the 200 ms timeout in real time (by a few ms per print). The config comment already says to disable it in production. | LEFT (documented) |
| 10 | info | `Src/util.c` poweroff() with POWER_SWITCH_EXTERNAL | After a battery-dead or over-temperature power-off the board stays in a loop with `enable = 0` and keeps sending status. The wheels coast in that state even if the e-stop is latched. Power-off only happens below 20 rpm, and the BODY relay removes power anyway. | LEFT (acceptable) |
| 11 | info | `platformio.ini` | PlatformIO prints "Cannot find a linker script for the required board"; the `-T./STM32F103RCTx_FLASH.ld` flag is in `build_flags` as upstream has it. This is a tool message, not a compiler warning. RAM and flash sizes reported match the F103RC (48 KB, 256 KB). | LEFT (upstream) |

### Checked and correct

- Pins: CAN_PINS 1 remaps to PB8 (RX, input pull-up) and PB9 (TX, AF push-pull); PB8/PB9 are free on BOARD_VARIANT 0 and `config.h` blocks CAN_PINS 1 on BOARD_VARIANT 1. CAN_PINS 0 skips the charger pin init in `setup.c`.
- bxCAN init: INRQ/INAK with timeouts, ABOM (bus-off auto recovery), TXFP, automatic retransmission. Filter bank 0 in 32-bit list mode with exactly CAN_ID_CMD and CAN_ID_ESTOP, standard data frames only (IDE and RTR bits must match 0). FIFO 0 interrupt at priority 1 with priority group 4, below the motor DMA ISR at 0. The ISR drains the FIFO in a loop, so a 3-frame FIFO overrun is not a practical risk.
- TX with no ACK: when all three mailboxes are pending, they are aborted and the frame dropped, so fresh data goes out once a node answers. Never blocks.
- Frame layout matches the DBC and `amr_hardware/hoverboard.py` (`<hh`, `<ii`, `<hhhh`, `<HBbBBBB`): little-endian, signedness, DLCs, IDs 0x010/0x201/0x181/0x281/0x381, current x100 using the same scaling as upstream `left_dc_curr`, battery x100, temperature in degC (board value is x10), status bits 0 to 6, heartbeat +1 per frame, odometry as wrapping int32 with direction applied in unsigned arithmetic.
- Signs: TANK_STEERING sends input 1 to the left wheel and input 2 to the right; the output stage mirrors the right motor (`pwmr = -cmdR`) and the feedback uses the same factor (`CAN_DIR_R = -1`), with INVERT_L/R flipping command and feedback together. Odometry uses the model's own hall-to-position table and direction rule (+1 when the position index increases), so ticks have the same sign as `n_mot`.
- SPD_MODE scaling: the FOC model sets the speed target to `r_inpTgt * n_max / 1000`; `CAN_GetCommand` converts rpm with the runtime `n_max` (also correct if `n_max` comes from EEPROM) and clamps to +-1000, which is +-N_MOT_MAX.
- Timeout: 40 loops of 5 ms = 200 ms. The counter starts at CAN_TIMEOUT, so the board is in OPEN_MODE from the first loop until the first valid command. Frames shorter than 4 bytes (CMD) or empty (ESTOP), extended and remote frames are ignored and do not feed the watchdog.
- E-stop: latched on ESTOP=1, released only by ESTOP=0, zero target plus cleared rate limiter (immediate 0 rpm, active braking in SPD_MODE), and braking continues when the command frames stop (CONTROL_CAN == 0 path), unless an ADC or general timeout is also active. Not latched at power-up (BODY keeps the board unpowered while its e-stop is latched).
- Shared data: the command is one 32-bit word written in one store by the ISR, so left and right can never be torn across two frames; the frame counter, e-stop flag, odometry counters and accumulators are `volatile`, and all are naturally aligned 8, 16 or 32-bit accesses.

## Patches

- `docs/audit_2026-12-16/patches/R2-hoverboard-01-safe-state-bit.patch` (`Src/can.c`, `Inc/can.h`, `docs/hoverboard_can.dbc`, `Inc/config.h`)
- `docs/audit_2026-12-16/patches/R2-hoverboard-02-can-snapshot-and-swj.patch` (`Src/can.c`)
- `docs/audit_2026-12-16/patches/R2-hoverboard-03-config-comments.patch` (`Inc/config.h`)

## Checks run

- `pio run -e VARIANT_CAN` after a clean, before any change: SUCCESS, no compiler warnings (RAM 2572 B, flash 30056 B).
- `pio run -e VARIANT_CAN` after each patch: SUCCESS, no compiler warnings.
- Line endings (CRLF) of the edited files kept as they were.
- No hardware run; behaviour on the bus is not verified beyond reading the code.

/*
 * Reboot into the STM32 system bootloader (USB DFU) without touching BOOT0.
 *
 * rebootToDfu() stores a flag in an RTC backup register (kept across resets) and resets the MCU.
 * A SYS_INIT hook at the EARLY level checks the flag before Zephyr sets up clocks, USB or the
 * watchdog; the jump then happens from a clean reset state.
 */
#pragma once

void rebootToDfu();

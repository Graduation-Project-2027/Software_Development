/*
 * Serial console on USART1 (PA9 TX, PA10 RX), 115200 baud, through any USB-serial adapter
 * (CH340, CP2102, FTDI) at 3.3 V. Type "help" for the commands.
 */
#pragma once

#include <stdint.h>

#include "bxcan.h"

namespace console {

void begin();
void poll(uint32_t nowMs);
void event(const char *msg);                                          // time-stamped line
void printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void onFrame(const bxcan::Frame &f, bool tx);                         // trace, when "log" is on

}  // namespace console

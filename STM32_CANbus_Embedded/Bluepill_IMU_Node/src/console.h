/*
 * Serial console on USART1 (PA9 TX, PA10 RX), 115200 baud, through any USB-serial adapter
 * (CH340, CP2102, FTDI) at 3.3 V. Type "help" for the commands.
 *
 * Runs in the "console" task, the lowest priority. Any task may print: a mutex keeps lines whole.
 * The console task waits for room in the UART buffer; every other task only writes when the line
 * fits, and otherwise drops it (counted, see "tasks"), so printing never holds up CAN or the IMU.
 *
 * The "imu" and "lights" commands touch state owned by the imu and indicate tasks, so the console
 * hands them to that task (serve()), which runs them and writes the reply into a buffer the console
 * then prints.
 */
#pragma once

#include <stdint.h>

#include "bxcan.h"

namespace console {

enum class Owner : uint8_t { IMU, INDICATE, COUNT };

void begin();
void event(const char *msg);                                          // time-stamped line
void eventf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));   // the same, printf style
void printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void onFrame(const bxcan::Frame &f, bool tx);                         // trace, when "log" is on
void serve(Owner owner);   // called by the owning task once per pass: runs a command handed over to it

}  // namespace console

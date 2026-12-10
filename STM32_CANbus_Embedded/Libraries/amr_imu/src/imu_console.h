/*
 * The "imu" console command, shared by the Blackpill and the Bluepill consoles:
 *   imu              state, rates, bias, and why the sensor or the bias is missing
 *   imu cal          measure the gyro bias again
 *   imu magcal [s]   magnetometer calibration
 */
#pragma once

#include <stdint.h>

namespace imuConsole {

using Reply = void (*)(const char *fmt, ...);

void help(Reply reply);
void command(char **argv, int argc, uint32_t nowMs, Reply reply);   // argv[0] is "imu"

}  // namespace imuConsole

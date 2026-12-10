/*
 * The "lights" console command, shared by the Blackpill and the Bluepill consoles:
 *   lights                      scene and why, what the lights see on the bus, the system bar, the output
 *   lights test [s]             red, green, blue, white on every pixel, then a rainbow
 *   lights id [s]               one colour per bar, pixel 0 blinking: check the chain order and the ends
 *   lights show <scene> [s]     show a scene for a while (demo); "lights list" names them
 *   lights auto                 back to the robot's state
 *   lights on | off
 *   lights bright <body> [system]   0-255, until the next reset
 */
#pragma once

#include <stdint.h>

namespace lightsConsole {

using Reply = void (*)(const char *fmt, ...);

void help(Reply reply);
void command(char **argv, int argc, uint32_t nowMs, Reply reply);   // argv[0] is "lights"

}  // namespace lightsConsole

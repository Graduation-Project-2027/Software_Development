/*
 * USB serial debug console (any baud rate). Type "help" for the commands.
 *
 * Only the console task touches Serial. Other tasks print through event() and printf(), which copy the
 * text into a buffer and never wait: if the buffer is full (nobody reads the port) the text is dropped
 * and counted. The console task writes the buffer out.
 */
#pragma once

#include <stdint.h>

#include "MCP2515.h"

namespace console {
void begin();                                   // setup(): USB serial
void startTask();                               // setup(): the console task and its frame queue
void task(void *);
void event(const char *msg);                    // timestamped event line, any task
void printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));   // any task
// can task: every received and sent frame, for the CAN trace and the hbtest / hbdrive tests.
void onFrame(const CanFrame &f, bool tx, uint32_t now);
}  // namespace console

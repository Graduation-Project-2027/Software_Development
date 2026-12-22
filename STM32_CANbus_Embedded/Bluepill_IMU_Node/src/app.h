// State shared between the tasks (src/main.cpp) and the console.
#pragma once

#include "bxcan.h"
#include "node_logic.h"

namespace app {

// The wheel gate is written by the can task and read by the imu task and the console: these two
// go through a critical section so a reader never sees half of an update.
void wheelsOnMotion(const uint8_t *data, uint8_t len, uint32_t nowMs);
node::WheelGate wheels();   // a consistent copy

extern volatile bxcan::Result canResult;   // last bxcan::begin() result
extern const char *resetCause;

// Frames lost between tasks because a queue was full (shown by "tasks").
extern volatile uint32_t lightsQueueDrops;   // can -> indicate
extern volatile uint32_t imuCmdDrops;        // can -> imu (IMU_CMD)

}  // namespace app

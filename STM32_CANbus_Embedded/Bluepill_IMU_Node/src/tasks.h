/*
 * The node's FreeRTOS tasks and the supervisor that feeds the MCU watchdog.
 *
 *   task        priority  period   owns
 *   supervisor  5         100 ms   the IWDG: reloads it only while every task checks in on time
 *   can         4         1 ms     bxCAN: receive and dispatch, IMU frames out, bus health events
 *   imu         3         1 ms     imuHw (I2C1, INT pin): sampling, filter, IMU_CMD, frames to "can"
 *   indicate    2         20 ms    the LED and, with LIGHTS_ENABLED, every lights:: call
 *   console     1         5 ms     USART1: commands, replies
 *
 * Every task calls checkIn() once per pass. A task silent for longer than its deadline stops the
 * reloads, the IWDG resets the node within IWDG_TIMEOUT_US, and the next start names the task.
 */
#pragma once

#include <STM32FreeRTOS.h>
#include <stdint.h>

namespace tasks {

enum Id : uint8_t { SUPERVISOR, CAN, IMU, INDICATE, CONSOLE, COUNT };

using Reply = void (*)(const char *fmt, ...);

void start();                      // create the tasks and start the scheduler; does not return
void checkIn(Id id);
// Sleep until the next period. After a pass that overran by a whole period, start counting again
// from now instead of running the missed passes back to back.
void waitNext(TickType_t &wake, uint32_t periodMs);
void print(Reply reply);           // the "tasks" console command
const char *resetNote();           // why the last reset happened, if this firmware noted it; "" if not

}  // namespace tasks

// The task bodies (src/main.cpp, src/console.cpp).
void canTask(void *);
void imuTask(void *);
void indicateTask(void *);
namespace console {
void task(void *);
}

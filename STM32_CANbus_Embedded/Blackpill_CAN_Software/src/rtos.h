/*
 * FreeRTOS tasks of the body controller, the supervisor that feeds the MCU watchdog, and the fail-safe
 * hooks. Priorities high to low:
 *
 *   supervisor  every 50 ms: reloads the IWDG only while every task checks in within its deadline
 *   safety      every 2 ms:  e-stop logic, button, relay
 *   can         every 1 ms:  MCP2515 (sole owner of SPI1), receive, dispatch, transmit, health check
 *   lift        every 1 ms:  lift motors and encoders, LIFT_STATUS
 *   imu         every 1 ms:  IMU reads (the driver paces itself at IMU_RATE_HZ), IMU frames
 *   indicate    every 20 ms: stack light, buzzer, on-board LED, NeoPixel lights (all lights:: calls)
 *   console     every 2 ms:  USB serial console (sole owner of Serial)
 */
#pragma once

#include <STM32FreeRTOS.h>
#include <stdint.h>

namespace rtos {

enum Task : uint8_t { SUPERVISOR, SAFETY, CAN, LIFT, IMU, INDICATE, CONSOLE, TASK_COUNT };

using TaskFn = void (*)(void *);

// First thing in setup(): CPU faults open the relay and stop the lift (rtos.cpp, faultHandler).
void installFaultHandler();

// setup(): create a task (static stack and TCB, see rtos.cpp) and finally start the scheduler.
void create(Task t, TaskFn fn);
void start();   // never returns

// Periodic tasks: vTaskDelayUntil(), except that a task that fell more than a period behind (a long
// console job such as canscan) starts a fresh rhythm instead of running back-to-back to catch up.
void sleepUntilNext(TickType_t &last, uint32_t periodMs);

// Every task calls this once per cycle; the supervisor resets the MCU if one stops calling it.
void checkIn(Task t);

TaskHandle_t handle(Task t);
const char *name(Task t);
bool isTask(Task t);   // true if the caller is that task

// Why the last reset happened, if this firmware caused it (watchdog miss, assert, stack overflow).
// Returns false if nothing was recorded. Reads and clears the record; call once in setup().
bool takeResetReason(char *msg, unsigned n);

// "tasks" console command.
using Reply = void (*)(const char *fmt, ...);
void printTasks(Reply reply);

}  // namespace rtos

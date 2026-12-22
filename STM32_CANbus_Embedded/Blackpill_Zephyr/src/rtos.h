/*
 * Zephyr threads of the body controller, the supervisor that feeds the MCU watchdog, and the fail-safe
 * hooks. Same tasks, periods and deadlines as the FreeRTOS build (../Blackpill_CAN_Software/src/rtos.h).
 * Zephyr numbers priorities the other way round: 0 is the most urgent preemptible priority.
 *
 *   supervisor  prio 1, every 50 ms: feeds the IWDG only while every thread checks in within its deadline
 *   safety      prio 2, every 2 ms:  e-stop logic, button, relay
 *   can         prio 3, every 1 ms:  MCP2515 (Zephyr CAN driver), receive, dispatch, transmit, health
 *   lift        prio 4, every 1 ms:  lift motors and encoders, LIFT_STATUS
 *   imu         prio 5, every 1 ms:  IMU reads (the driver paces itself at IMU_RATE_HZ), IMU frames
 *   indicate    prio 6, every 20 ms: stack light, buzzer, on-board LED, NeoPixel lights (all lights:: calls)
 *   console     prio 7, every 2 ms:  USB serial console (sole owner of the CDC ACM UART)
 */
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <zephyr/kernel.h>

namespace rtos {

enum Task : uint8_t { SUPERVISOR, SAFETY, CAN, LIFT, IMU, INDICATE, CONSOLE, TASK_COUNT };

using TaskFn = void (*)();

// main(): create a thread (static stack, not started yet), then start() starts them all with the
// watchdog. start() returns; main() may then return too, the threads keep running.
void create(Task t, TaskFn fn);
void start();

// Periodic threads: sleeps until the next period. A thread that fell more than a period behind (a long
// console job such as canscan) starts a fresh rhythm instead of running back-to-back to catch up.
// `next` starts at 0.
void sleepUntilNext(int64_t &next, uint32_t periodMs);

// Every thread calls this once per cycle; the supervisor resets the MCU if one stops calling it.
void checkIn(Task t);

bool running();        // start() has been called
bool isTask(Task t);   // true if the caller is that thread
const char *name(Task t);

// One-word notification to a thread (the console waits for job and safety results with it). A new
// value overwrites one not yet taken, as FreeRTOS's eSetValueWithOverwrite did.
void notify(Task t, uint32_t value);
bool waitNotify(Task t, uint32_t &value, uint32_t timeoutMs);   // false: timed out
void clearNotify(Task t);

// Why the last reset happened, if this firmware caused it (watchdog miss, fatal error, stack overflow),
// or that the IWDG fired. Reads and clears the record; call once in main().
bool takeResetReason(char *msg, size_t n);
bool watchdogCausedReset();

// After start(): the IWDG runs. If not, nothing would catch a hung firmware: main.cpp keeps the relay open.
bool watchdogRunning();

// "tasks" console command.
using Reply = void (*)(const char *fmt, ...);
void printTasks(Reply reply);

}  // namespace rtos

// Defined in main.cpp: relay open and lift motors off, called with interrupts locked just before a
// reset caused by a missed check-in or a fatal error.
void failSafeOutputs();

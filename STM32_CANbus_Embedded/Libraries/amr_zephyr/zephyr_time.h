/*
 * Time helpers for the Zephyr builds, with the names and wrap-around behaviour of the Arduino ones that
 * the shared libraries (amr_imu, amr_lights) and the application code use: 32-bit counters that roll
 * over, compared with unsigned subtraction.
 */
#pragma once

#include <stdint.h>
#include <zephyr/kernel.h>

static inline uint32_t millis() { return k_uptime_get_32(); }

// Microseconds from the CPU cycle counter (zephyr_time.cpp).
uint32_t micros();

// Inside a thread this sleeps (other threads run), as delay() did under FreeRTOS.
static inline void delay(uint32_t ms) { k_msleep((int32_t)ms); }
static inline void delayMicroseconds(uint32_t us) { k_busy_wait(us); }

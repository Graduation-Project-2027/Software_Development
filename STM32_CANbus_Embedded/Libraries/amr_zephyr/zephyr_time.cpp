#include "zephyr_time.h"

#include <zephyr/irq.h>

// The 32-bit cycle counter wraps every 44 s at 96 MHz (60 s at 72 MHz), which is not a multiple of
// 2^32 us, so it is extended to 64 bits first. That needs a call more often than once per wrap; the IMU
// and the lights call micros() every few milliseconds.
uint32_t micros() {
    static uint32_t last = 0;
    static uint64_t total = 0;
    const unsigned int key = irq_lock();
    const uint32_t now = k_cycle_get_32();
    total += (uint32_t)(now - last);
    last = now;
    const uint64_t cycles = total;
    irq_unlock(key);
    return (uint32_t)k_cyc_to_us_floor64(cycles);
}

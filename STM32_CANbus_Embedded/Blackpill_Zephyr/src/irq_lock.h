/*
 * Locks interrupts for the life of the object (a few dozen cycles: copying a view, moving a ring buffer
 * index). Nests, and works before the threads start. On Cortex-M Zephyr's irq_lock() raises BASEPRI.
 */
#pragma once

#include <zephyr/irq.h>

class IrqLock {
public:
    IrqLock() : key_(irq_lock()) {}
    ~IrqLock() { irq_unlock(key_); }
    IrqLock(const IrqLock &) = delete;
    IrqLock &operator=(const IrqLock &) = delete;

private:
    unsigned int key_;
};

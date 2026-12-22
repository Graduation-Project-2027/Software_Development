/*
 * Masks all interrupts for the life of the object (a few dozen cycles: copying a view, moving a ring
 * buffer index). Works before the scheduler starts and nests, unlike taskENTER_CRITICAL().
 */
#pragma once

#include <Arduino.h>

class IrqLock {
public:
    IrqLock() : primask_(__get_PRIMASK()) { __disable_irq(); }
    ~IrqLock() { __set_PRIMASK(primask_); }
    IrqLock(const IrqLock &) = delete;
    IrqLock &operator=(const IrqLock &) = delete;

private:
    uint32_t primask_;
};

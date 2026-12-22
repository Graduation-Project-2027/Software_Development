#include "bootloader.h"

#include <soc.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>

static constexpr uint32_t DFU_MAGIC = 0xB007DF00u;
static constexpr uint32_t SYSTEM_MEMORY = 0x1FFF0000u;   // STM32F411 system bootloader

static void backupAccess() {
    RCC->APB1ENR |= RCC_APB1ENR_PWREN;
    (void)RCC->APB1ENR;
    PWR->CR |= PWR_CR_DBP;
}

void rebootToDfu() {
    backupAccess();
    RTC->BKP0R = DFU_MAGIC;
    k_msleep(20);   // let the console flush its last line
    NVIC_SystemReset();
}

static void jumpToSystemBootloader() {
    __disable_irq();
    SysTick->CTRL = 0;
    SysTick->LOAD = 0;
    SysTick->VAL = 0;
    for (uint32_t i = 0; i < 8; i++) {
        NVIC->ICER[i] = 0xFFFFFFFFu;
        NVIC->ICPR[i] = 0xFFFFFFFFu;
    }
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
    (void)RCC->APB2ENR;
    SYSCFG->MEMRMP = SYSCFG_MEMRMP_MEM_MODE_0;   // system flash mapped at 0x00000000
    __DSB();
    __ISB();
    const uint32_t sp = *reinterpret_cast<volatile uint32_t *>(SYSTEM_MEMORY);
    const uint32_t entry = *reinterpret_cast<volatile uint32_t *>(SYSTEM_MEMORY + 4);
    // Hand over the CPU as a hardware reset would: vector table at 0 (the system flash mapped above, not
    // Zephyr's, or the bootloader's USB interrupt would land in Zephyr's fault handler) and the main stack
    // (Zephyr's start-up code already runs on the process stack). In assembly, because the stack changes.
    SCB->VTOR = 0;
    __set_BASEPRI(0);
    __asm volatile(
        "msr msp, %0\n"
        "movs r3, #0\n"
        "msr control, r3\n"
        "isb\n"
        "cpsie i\n"   // nothing is enabled or pending; the bootloader expects interrupts unmasked
        "bx %1\n"
        :: "r"(sp), "r"(entry) : "r3", "memory");
    __builtin_unreachable();
}

// EARLY runs before the clock driver (PRE_KERNEL_1), so the chip still runs on the reset clock.
static int checkDfuFlag() {
    backupAccess();
    if (RTC->BKP0R == DFU_MAGIC) {
        RTC->BKP0R = 0;
        jumpToSystemBootloader();
    }
    return 0;
}

SYS_INIT(checkDfuFlag, EARLY, 0);

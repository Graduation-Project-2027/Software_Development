/*
 * FreeRTOS configuration of the body controller. The STM32duino FreeRTOS library includes this file
 * instead of its FreeRTOSConfig_Default.h because it exists. Tasks: src/rtos.h.
 *
 * Tick: the core's SysTick_Handler() increments the HAL tick (millis()) and then calls
 * osSystickHandler(), which the library points at the FreeRTOS tick once the scheduler runs. The port
 * reprograms SysTick to configTICK_RATE_HZ from the CPU clock, so that must stay 1000 for millis().
 */
#pragma once

#if defined(__ICCARM__) || defined(__CC_ARM) || defined(__GNUC__)
#include <stdint.h>
extern uint32_t SystemCoreClock;
#endif

#define configMEMMANG_HEAP_NB                  -1      /* newlib malloc with FreeRTOS locks (library default) */
/*
 * The core's USB CDC driver calls malloc() inside the USB interrupt when the host configures the port
 * (usbd_cdc.c, USBD_CDC_Init). The library's default malloc lock asserts in an interrupt (and our
 * configASSERT resets the MCU), so every USB connection would reset the board. With this, the lock
 * masks interrupts up to configMAX_SYSCALL_INTERRUPT_PRIORITY instead; platformio.ini moves the USB
 * interrupt below that limit (USBD_IRQ_PRIO 6) so the lock covers it too.
 */
#define MALLOCS_INSIDE_ISRs
#define configSUPPORT_STATIC_ALLOCATION        1       /* every task and queue is a static object: RAM shows at link time */
#define configSUPPORT_DYNAMIC_ALLOCATION       0

extern char _end;
extern char _estack;
extern char _Min_Stack_Size;
#define configMINIMAL_STACK_SIZE               ((uint16_t)128)     /* idle task, words */
#define configISR_STACK_SIZE_WORDS             ((uint32_t)&_Min_Stack_Size / 4)   /* MSP, kept free by the newlib heap */
#define configTOTAL_HEAP_SIZE                  ((size_t)((uint32_t)&_estack - (uint32_t)&_Min_Stack_Size - (uint32_t)&_end))

#define configUSE_PREEMPTION                   1
#define configUSE_PORT_OPTIMISED_TASK_SELECTION 1
#define configMAX_PRIORITIES                   8
#define configUSE_IDLE_HOOK                    0
#define configUSE_TICK_HOOK                    0
#define configCPU_CLOCK_HZ                     (SystemCoreClock)
#define configTICK_RATE_HZ                     ((TickType_t)1000)  /* must match the HAL tick (1 ms) */
#define configMAX_TASK_NAME_LEN                (10)
#define configUSE_TRACE_FACILITY               1                   /* "tasks" console command */
#define configUSE_16_BIT_TICKS                 0
#define configIDLE_SHOULD_YIELD                1
#define configUSE_MUTEXES                      1
#define configUSE_RECURSIVE_MUTEXES            0
#define configUSE_COUNTING_SEMAPHORES          0
#define configQUEUE_REGISTRY_SIZE              0
#define configUSE_TASK_NOTIFICATIONS           1
#define configCHECK_FOR_STACK_OVERFLOW         2                   /* hook: rtos.cpp, opens the relay and resets */
#define configCHECK_FOR_STACK_OVERFLOW_BLINK   0                   /* not the library's blink hook */
#define configUSE_MALLOC_FAILED_HOOK           0
#define configUSE_MALLOC_FAILED_HOOK_BLINK     0
#define configUSE_APPLICATION_TASK_TAG         0
#define configGENERATE_RUN_TIME_STATS          0
#define configUSE_NEWLIB_REENTRANT             1                   /* snprintf, strtod, errno per task */
#define configUSE_CO_ROUTINES                  0
#define configMAX_CO_ROUTINE_PRIORITIES        (2)
#define configUSE_TIMERS                       0
#define configENABLE_MPU                       0
#define configENABLE_FPU                       1
#define configENABLE_TRUSTZONE                 0

#define INCLUDE_vTaskPrioritySet               0
#define INCLUDE_uxTaskPriorityGet              1
#define INCLUDE_vTaskDelete                    0
#define INCLUDE_vTaskCleanUpResources          0
#define INCLUDE_vTaskSuspend                   1
#define INCLUDE_vTaskDelayUntil                1
#define INCLUDE_vTaskDelay                     1
#define INCLUDE_xTaskGetSchedulerState         1                   /* osSystickHandler() needs it */
#define INCLUDE_uxTaskGetStackHighWaterMark    1
#define INCLUDE_xTaskGetIdleTaskHandle         1
#define INCLUDE_eTaskGetState                  1
#define INCLUDE_xTaskGetCurrentTaskHandle      1

/* Cortex-M4 interrupt priorities (4 bits). No ISR in this firmware calls the FreeRTOS API. */
#ifdef __NVIC_PRIO_BITS
#define configPRIO_BITS                        __NVIC_PRIO_BITS
#else
#define configPRIO_BITS                        4
#endif
#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY      0xf
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY 5
#define configKERNEL_INTERRUPT_PRIORITY        (14 << (8 - configPRIO_BITS))   /* as the library default (10.3.2, #57) */
#define configMAX_SYSCALL_INTERRUPT_PRIORITY   (configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))

/* A failed assert opens the relay, stops the lift motors and resets the MCU (rtos.cpp). */
#if !defined(__ASSEMBLER__)
#ifdef __cplusplus
extern "C" {
#endif
void rtosAssertFailed(int line);
#ifdef __cplusplus
}
#endif
#define configASSERT(x) do { if ((x) == 0) rtosAssertFailed(__LINE__); } while (0)
#endif

#define vPortSVCHandler    SVC_Handler
#define xPortPendSVHandler PendSV_Handler
/* SysTick_Handler stays in the core; it calls osSystickHandler() (library, CMSIS_RTOS/cmsis_os.c). */

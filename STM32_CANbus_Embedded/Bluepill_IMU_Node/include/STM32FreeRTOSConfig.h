/*
 * FreeRTOS settings for the IMU node (STM32duino FreeRTOS reads this file instead of its default).
 * Kept small for the 64 KB part: static allocation only (no FreeRTOS heap), no software timers, no
 * co-routines, no run-time statistics. The tasks and their stacks are in src/tasks.cpp.
 *
 * Tick: SysTick at 1 kHz. The Arduino core's SysTick handler keeps counting millis() and calls the
 * FreeRTOS tick through osSystickHandler(), so millis() and vTaskDelay() share one clock.
 */
#pragma once

#if defined(__ICCARM__) || defined(__CC_ARM) || defined(__GNUC__)
#include <stdint.h>
extern uint32_t SystemCoreClock;
#ifdef __cplusplus
extern "C" {
#endif
void rtosAssertFailed(uint32_t line);   // src/tasks.cpp: note the line, then reset
#ifdef __cplusplus
}
#endif
#endif

// ---------------------------------------------------------------- STM32duino FreeRTOS options
#define configMEMMANG_HEAP_NB                 -1   // newlib malloc wrapper: no static heap array (heap_1..5 reserve 15 KB)
#define configUSE_MALLOC_FAILED_HOOK_BLINK    0
#define configCHECK_FOR_STACK_OVERFLOW_BLINK  0    // our own hook in src/tasks.cpp
extern char _Min_Stack_Size;                       // linker script: the main (interrupt) stack
#define configISR_STACK_SIZE_WORDS            ((uint32_t)&_Min_Stack_Size / 4)
#define configTOTAL_HEAP_SIZE                 0    // nothing is allocated dynamically

// ---------------------------------------------------------------- scheduler
#define configUSE_PREEMPTION                  1
#define configUSE_PORT_OPTIMISED_TASK_SELECTION 1
#define configCPU_CLOCK_HZ                    (SystemCoreClock)
#define configTICK_RATE_HZ                    ((TickType_t)1000)
#define configMAX_PRIORITIES                  6    // idle 0, console 1 ... supervisor 5
#define configMINIMAL_STACK_SIZE              ((uint16_t)96)   // idle task, in words; interrupts use the main stack
#define configMAX_TASK_NAME_LEN               12
#define configUSE_16_BIT_TICKS                0
#define configIDLE_SHOULD_YIELD               1
#define configUSE_TASK_NOTIFICATIONS          1

// ---------------------------------------------------------------- features
#define configUSE_MUTEXES                     1
#define configUSE_RECURSIVE_MUTEXES           0
#define configUSE_COUNTING_SEMAPHORES         0
#define configQUEUE_REGISTRY_SIZE             0
#define configUSE_QUEUE_SETS                  0
#define configUSE_TIMERS                      0
#define configUSE_CO_ROUTINES                 0
#define configMAX_CO_ROUTINE_PRIORITIES       1
#define configUSE_TRACE_FACILITY              1    // task numbers and states for the "tasks" command
#define configUSE_STATS_FORMATTING_FUNCTIONS  0
#define configGENERATE_RUN_TIME_STATS         0
#define configUSE_NEWLIB_REENTRANT            0    // a newlib context per task costs about 1 KB each; see the note below
#define configUSE_APPLICATION_TASK_TAG        0

// ---------------------------------------------------------------- memory
#define configSUPPORT_STATIC_ALLOCATION       1
#define configSUPPORT_DYNAMIC_ALLOCATION      0

// ---------------------------------------------------------------- hooks and checks
#define configUSE_IDLE_HOOK                   0
#define configUSE_TICK_HOOK                   0
#define configUSE_MALLOC_FAILED_HOOK          0
#define configCHECK_FOR_STACK_OVERFLOW        2    // stack end pattern checked at every switch; hook in src/tasks.cpp
#define configASSERT(x)                       if ((x) == 0) rtosAssertFailed(__LINE__)

// ---------------------------------------------------------------- API functions included
#define INCLUDE_vTaskPrioritySet              0
#define INCLUDE_uxTaskPriorityGet             1
#define INCLUDE_vTaskDelete                   0
#define INCLUDE_vTaskCleanUpResources         0
#define INCLUDE_vTaskSuspend                  0
#define INCLUDE_vTaskDelayUntil               1
#define INCLUDE_vTaskDelay                    1
#define INCLUDE_xTaskGetSchedulerState        1    // osSystickHandler() needs it
#define INCLUDE_xTaskGetCurrentTaskHandle     1
#define INCLUDE_uxTaskGetStackHighWaterMark   1
#define INCLUDE_xTaskGetIdleTaskHandle        1
#define INCLUDE_eTaskGetState                 1
#define INCLUDE_xTimerPendFunctionCall        0
#define INCLUDE_xSemaphoreGetMutexHolder      0

// ---------------------------------------------------------------- Cortex-M3 interrupt priorities
#ifdef __NVIC_PRIO_BITS
#define configPRIO_BITS                       __NVIC_PRIO_BITS
#else
#define configPRIO_BITS                       4
#endif
#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY      0xf
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY 5
#define configKERNEL_INTERRUPT_PRIORITY       (14 << (8 - configPRIO_BITS))
#define configMAX_SYSCALL_INTERRUPT_PRIORITY  (configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))

// Only used by ARMv8-M ports; set so the shared headers see a value.
#define configENABLE_MPU                      0
#define configENABLE_FPU                      0
#define configENABLE_TRUSTZONE                0

// The port's exception handlers under their CMSIS names. SysTick stays with the Arduino core.
#define vPortSVCHandler    SVC_Handler
#define xPortPendSVHandler PendSV_Handler

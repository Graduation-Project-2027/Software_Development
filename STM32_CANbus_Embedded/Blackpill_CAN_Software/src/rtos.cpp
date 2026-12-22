#include "rtos.h"

#include <Arduino.h>
#include <IWatchdog.h>
#include <stdio.h>

#include "config.h"
#include "console.h"

namespace rtos {
namespace {

// Stack sizes in words. From -fstack-usage: the deepest static chain of each task is 0.7 to 1.0 KB
// (printing a line: vout/event 216 bytes, Safety::emit 140, streamLine 400, imuHw::update 248) plus
// newlib's vsnprintf (~0.5 KB, not measured) plus ~0.25 KB for a context switch with the FPU state.
// The imu and indicate tasks get more: float formatting in "imu" and the lights renderer. "tasks"
// shows what is left on the hardware.
struct Spec {
    const char *name;
    UBaseType_t priority;
    uint32_t stackWords;
    uint32_t deadlineMs;   // longest allowed gap between two check-ins
};

constexpr Spec SPECS[TASK_COUNT] = {
    {"supervisor", 7, 384, 0},      // watches the others; its own hang stops the reloads too
    {"safety", 6, 512, 20},         // 2 ms period
    {"can", 5, 512, 100},           // 1 ms period; MCP2515 start-up waits 5 ms, mode changes up to 10 ms
    {"lift", 4, 512, 50},           // 1 ms period
    {"imu", 3, 768, 500},           // 1 ms period; looking for a missing sensor waits 100 ms (datasheet reset)
    {"indicate", 2, 768, 200},      // 20 ms period
    {"console", 1, 768, 1000},      // 2 ms period; replies wait up to 60 ms for the USB host
};

constexpr uint32_t SUPERVISOR_PERIOD_MS = 50;

// Static memory: task stacks and control blocks.
StackType_t stackSupervisor[SPECS[SUPERVISOR].stackWords];
StackType_t stackSafety[SPECS[SAFETY].stackWords];
StackType_t stackCan[SPECS[CAN].stackWords];
StackType_t stackLift[SPECS[LIFT].stackWords];
StackType_t stackImu[SPECS[IMU].stackWords];
StackType_t stackIndicate[SPECS[INDICATE].stackWords];
StackType_t stackConsole[SPECS[CONSOLE].stackWords];
StackType_t *const STACKS[TASK_COUNT] = {stackSupervisor, stackSafety, stackCan, stackLift,
                                         stackImu, stackIndicate, stackConsole};
StaticTask_t tcb_[TASK_COUNT];
TaskHandle_t handle_[TASK_COUNT] = {};

volatile TickType_t lastCheckIn_[TASK_COUNT] = {};
volatile uint32_t maxGap_[TASK_COUNT] = {};   // longest gap the supervisor saw, ms
bool missed_[TASK_COUNT] = {};
bool tripped_ = false;
char lastReset_[100] = "";   // for the "tasks" command: the USB terminal is rarely open at start-up

StaticTask_t idleTcb_;
StackType_t idleStack_[configMINIMAL_STACK_SIZE];

// Reset reason in an RTC backup register (BKP0R belongs to the DFU reboot, bootloader.cpp).
constexpr uint32_t REASON_MAGIC = 0xB1000000u;
enum Reason : uint32_t { REASON_MISS = 1, REASON_STACK = 2, REASON_ASSERT = 3, REASON_FAULT = 4 };

void backupAccess() {
    RCC->APB1ENR |= RCC_APB1ENR_PWREN;
    (void)RCC->APB1ENR;
    PWR->CR |= PWR_CR_DBP;
}

void recordReason(Reason r, uint32_t value) {
    backupAccess();
    RTC->BKP1R = REASON_MAGIC | (r << 16) | (value & 0xFFFF);
}

int indexOf(TaskHandle_t h) {
    for (int i = 0; i < TASK_COUNT; i++)
        if (handle_[i] == h) return i;
    return -1;
}

// Last words: relay open (the driver also has a pull-down for the reset that follows), lift motors off,
// then reset. Runs with interrupts disabled, so nothing else can switch the relay back on.
[[noreturn]] void failSafe(Reason r, uint32_t value) {
    __disable_irq();
    digitalWrite(PIN_RELAY, RELAY_ACTIVE_HIGH ? LOW : HIGH);
    TIM9->CCR1 = 0;
    TIM9->CCR2 = 0;
    recordReason(r, value);
    NVIC_SystemReset();
    while (true) {}
}

void supervisorTask(void *) {
    TickType_t last = xTaskGetTickCount();
    for (;;) {
        sleepUntilNext(last, SUPERVISOR_PERIOD_MS);
        lastCheckIn_[SUPERVISOR] = xTaskGetTickCount();
        const TickType_t now = xTaskGetTickCount();
        bool ok = true;
        for (int i = SUPERVISOR + 1; i < TASK_COUNT; i++) {
            if (!handle_[i]) continue;
            const uint32_t gap = now - lastCheckIn_[i];
            if (gap > maxGap_[i]) maxGap_[i] = gap;
            if (gap <= SPECS[i].deadlineMs) continue;
            ok = false;
            if (!missed_[i]) {
                missed_[i] = true;
                // The late task may be the safety task: open the relay now rather than when the IWDG
                // fires (up to IWDG_TIMEOUT_US later). The reason is printed after the restart.
                failSafe(REASON_MISS, (uint32_t)i);
            }
        }
        if (!ok) tripped_ = true;   // once missed, never reload again: the IWDG resets the MCU
        if (!tripped_) IWatchdog.reload();
    }
}

const char *stateName(eTaskState s) {
    switch (s) {
        case eRunning:   return "running";
        case eReady:     return "ready";
        case eBlocked:   return "blocked";
        case eSuspended: return "suspended";
        default:         return "deleted";
    }
}

// A CPU fault (bad pointer, misaligned access, ...): relay open and lift off now. The FreeRTOS
// library's own HardFault_Handler (STM32FreeRTOS.c) blinks forever with the outputs as they were until
// the IWDG fires, and it cannot be overridden at link time, so installFaultHandler() points the vector
// table at this one.
void faultHandler() {
    const uint32_t cfsr = SCB->CFSR;
    failSafe(REASON_FAULT, (cfsr & 0xFFFF) ? (cfsr & 0xFFFF) : (cfsr >> 16));
}

constexpr uint32_t VECTORS = 16 + SPI5_IRQn + 1;   // STM32F411: SPI5 is the last interrupt
alignas(512) uint32_t ramVectors_[VECTORS];

}  // namespace

void installFaultHandler() {
    const uint32_t *flash = reinterpret_cast<const uint32_t *>(SCB->VTOR);
    for (uint32_t i = 0; i < VECTORS; i++) ramVectors_[i] = flash[i];
    ramVectors_[3] = reinterpret_cast<uint32_t>(&faultHandler);   // HardFault
    __disable_irq();
    SCB->VTOR = reinterpret_cast<uint32_t>(ramVectors_);
    __DSB();
    __enable_irq();
}

void create(Task t, TaskFn fn) {
    const Spec &s = SPECS[t];
    lastCheckIn_[t] = xTaskGetTickCount();
    handle_[t] = xTaskCreateStatic(fn, s.name, s.stackWords, nullptr, s.priority, STACKS[t], &tcb_[t]);
    configASSERT(handle_[t] != nullptr);
}

void start() {
    create(SUPERVISOR, supervisorTask);
    vTaskStartScheduler();
    rtosAssertFailed(__LINE__);   // only returns if the idle task could not be created
}

void sleepUntilNext(TickType_t &last, uint32_t periodMs) {
    const TickType_t period = pdMS_TO_TICKS(periodMs);
    const TickType_t now = xTaskGetTickCount();
    if (now - last > period) last = now;
    vTaskDelayUntil(&last, period);
}

void checkIn(Task t) { lastCheckIn_[t] = xTaskGetTickCount(); }

TaskHandle_t handle(Task t) { return handle_[t]; }
const char *name(Task t) { return SPECS[t].name; }
bool isTask(Task t) {
    return handle_[t] && xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED && xTaskGetCurrentTaskHandle() == handle_[t];
}

bool takeResetReason(char *msg, unsigned n) {
    backupAccess();
    const uint32_t v = RTC->BKP1R;
    RTC->BKP1R = 0;
    if ((v & 0xFF000000u) != REASON_MAGIC) return false;
    const uint32_t value = v & 0xFFFF;
    const char *task = value < TASK_COUNT ? SPECS[value].name : "?";
    switch ((v >> 16) & 0xFF) {
        case REASON_MISS:   snprintf(msg, n, "Last reset: task %s missed its watchdog check-in", task); break;
        case REASON_STACK:  snprintf(msg, n, "Last reset: stack overflow in task %s", task); break;
        case REASON_ASSERT: snprintf(msg, n, "Last reset: FreeRTOS assert (STM32FreeRTOSConfig.h configASSERT, line %lu)",
                                     (unsigned long)value); break;
        case REASON_FAULT:  snprintf(msg, n, "Last reset: hard fault (CFSR 0x%04lX)", (unsigned long)value); break;
        default:            return false;
    }
    snprintf(lastReset_, sizeof lastReset_, "%s", msg);
    return true;
}

void printTasks(Reply reply) {
    reply("task        prio  state      stack  free  check-in  limit  worst  missed\r\n");
    for (int i = 0; i < TASK_COUNT; i++) {
        const Spec &s = SPECS[i];
        if (!handle_[i]) continue;
        const TickType_t last = lastCheckIn_[i];   // before the clock: the tasks keep running while this prints
        const TickType_t age = xTaskGetTickCount() - last;
        reply("%-10s  %4lu  %-9s  %5lu  %4lu  %5lu ms  %5lu  %5lu  %s\r\n", s.name,
              (unsigned long)uxTaskPriorityGet(handle_[i]), stateName(eTaskGetState(handle_[i])),
              (unsigned long)s.stackWords, (unsigned long)uxTaskGetStackHighWaterMark(handle_[i]),
              (unsigned long)age, (unsigned long)s.deadlineMs, (unsigned long)maxGap_[i],
              missed_[i] ? "YES" : "no");
    }
    TaskHandle_t idle = xTaskGetIdleTaskHandle();
    reply("%-10s  %4lu  %-9s  %5lu  %4lu\r\n", "idle", (unsigned long)uxTaskPriorityGet(idle),
          stateName(eTaskGetState(idle)), (unsigned long)configMINIMAL_STACK_SIZE,
          (unsigned long)uxTaskGetStackHighWaterMark(idle));
    reply("stack and free in words; worst = longest gap between check-ins the supervisor saw (it looks every %lu ms)\r\n",
          (unsigned long)SUPERVISOR_PERIOD_MS);
    if (lastReset_[0]) reply("%s\r\n", lastReset_);
    if (tripped_) reply("A task missed its check-in: the IWDG is no longer reloaded and resets the MCU\r\n");
}

}  // namespace rtos

extern "C" {

void rtosAssertFailed(int line) { rtos::failSafe(rtos::REASON_ASSERT, (uint32_t)line); }

void vApplicationStackOverflowHook(TaskHandle_t task, char *name) {
    (void)name;
    const int i = rtos::indexOf(task);
    rtos::failSafe(rtos::REASON_STACK, i < 0 ? 0xFF : (uint32_t)i);
}

void vApplicationGetIdleTaskMemory(StaticTask_t **tcb, StackType_t **stack, uint32_t *words) {
    *tcb = &rtos::idleTcb_;
    *stack = rtos::idleStack_;
    *words = configMINIMAL_STACK_SIZE;
}

// The core's delay() spins on yield(). Inside a task, sleep for a tick instead, so a library delay()
// (MCP2515 start-up, IMU reset) lets the lower-priority tasks run. Before the scheduler starts, in an
// interrupt or with interrupts masked it stays a busy wait.
void yield(void) {
    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING && __get_IPSR() == 0 && __get_BASEPRI() == 0 &&
        __get_PRIMASK() == 0)
        vTaskDelay(1);
}

}  // extern "C"

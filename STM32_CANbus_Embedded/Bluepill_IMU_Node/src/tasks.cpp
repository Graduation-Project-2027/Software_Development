#include "tasks.h"

#include <Arduino.h>
#include <IWatchdog.h>

#include "config.h"
#include "console.h"

namespace {

// Stack sizes in words (4 bytes). Each holds the deepest call chain of its task with room to spare;
// "tasks" on the console shows the unused part (high-water mark) to trim them on the real board.
//   supervisor: the check loop and one console event (200-byte line + vsnprintf)
//   can:        two-level CAN dispatch, a frame trace line, a 200-byte event line
//   imu:        the I2C driver, the filter maths (soft float), a 96-byte message and its event line,
//               and the forwarded "imu" console command (three 16-byte number strings + vsnprintf)
//   indicate:   lights rendering and the forwarded "lights" console command
//   console:    command parsing, the "status" reply (200-byte line + vsnprintf), "tasks"
struct Spec {
    const char *name;
    TaskFunction_t fn;
    uint16_t stackWords;
    UBaseType_t priority;
    uint16_t periodMs;
    uint16_t deadlineMs;   // longest allowed time between two check-ins
};

void supervisorTask(void *);

constexpr uint16_t STACK_SUPERVISOR = 256, STACK_CAN = 384, STACK_IMU = 512, STACK_INDICATE = 384, STACK_CONSOLE = 512;

// Deadlines: the longest a healthy pass can take, with margin. The IMU task's worst pass is a sensor
// that comes back: the library's start-up sequence waits about 110 ms (vTaskDelay through yield()).
const Spec SPECS[tasks::COUNT] = {
    {"supervisor", supervisorTask, STACK_SUPERVISOR, 5, 100, 300},
    {"can", canTask, STACK_CAN, 4, 1, 100},
    {"imu", imuTask, STACK_IMU, 3, 1, 500},
    {"indicate", indicateTask, STACK_INDICATE, 2, 20, 200},
    {"console", console::task, STACK_CONSOLE, 1, 5, 1000},
};

StackType_t stackSupervisor_[STACK_SUPERVISOR], stackCan_[STACK_CAN], stackImu_[STACK_IMU],
    stackIndicate_[STACK_INDICATE], stackConsole_[STACK_CONSOLE];
StackType_t *const STACKS[tasks::COUNT] = {stackSupervisor_, stackCan_, stackImu_, stackIndicate_, stackConsole_};
StaticTask_t tcb_[tasks::COUNT];
TaskHandle_t handle_[tasks::COUNT];

struct Beat {
    volatile TickType_t last = 0;   // tick of the last check-in
    TickType_t worst = 0;           // longest gap seen by the supervisor [ms]
    uint32_t misses = 0;            // supervisor passes that found the task past its deadline
};
Beat beat_[tasks::COUNT];
bool failed_ = false;               // a task missed its deadline: the watchdog is no longer reloaded

// ---------------------------------------------------------------- reset notes
// Backup registers survive a reset (not a power cycle on a Bluepill, whose VBAT is on 3.3 V). A note
// written just before the reset says which task caused it.
enum Note : uint16_t { NOTE_NONE = 0, NOTE_WATCHDOG = 0xA5A1, NOTE_STACK = 0xA5A2, NOTE_ASSERT = 0xA5A3 };
constexpr uint16_t IDLE_INDEX = 0xFF;

void enableBackup() {
    RCC->APB1ENR |= RCC_APB1ENR_PWREN | RCC_APB1ENR_BKPEN;
    (void)RCC->APB1ENR;
    PWR->CR |= PWR_CR_DBP;
}

void writeNote(Note n, uint16_t value) {
    BKP->DR2 = value;
    BKP->DR1 = n;
}

const char *taskName(uint16_t index) {
    if (index < tasks::COUNT) return SPECS[index].name;
    return index == IDLE_INDEX ? "IDLE" : "?";
}

void supervisorTask(void *) {
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        tasks::waitNext(wake, SPECS[tasks::SUPERVISOR].periodMs);
        tasks::checkIn(tasks::SUPERVISOR);
        const TickType_t now = xTaskGetTickCount();
        for (uint8_t i = 0; i < tasks::COUNT; i++) {
            Beat &b = beat_[i];
            const TickType_t age = now - b.last;
            if (age > b.worst) b.worst = age;
            if (age <= pdMS_TO_TICKS(SPECS[i].deadlineMs)) continue;
            b.misses++;
            if (failed_) continue;
            failed_ = true;
            writeNote(NOTE_WATCHDOG, i);
            console::eventf("Watchdog: task '%s' has not checked in for %lu ms (deadline %u ms). Reset in about 1 s",
                            SPECS[i].name, (unsigned long)age, SPECS[i].deadlineMs);
        }
        if (!failed_) IWatchdog.reload();
    }
}

const char *stateName(eTaskState s) {
    switch (s) {
        case eRunning:   return "running";
        case eReady:     return "ready";
        case eBlocked:   return "blocked";
        case eSuspended: return "suspended";
        case eDeleted:   return "deleted";
        default:         return "?";
    }
}

}  // namespace

// ---------------------------------------------------------------- FreeRTOS hooks (C linkage)
extern "C" {

void vApplicationGetIdleTaskMemory(StaticTask_t **tcb, StackType_t **stack, uint32_t *words) {
    static StaticTask_t idleTcb;
    static StackType_t idleStack[configMINIMAL_STACK_SIZE];
    *tcb = &idleTcb;
    *stack = idleStack;
    *words = configMINIMAL_STACK_SIZE;
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *) {
    uint16_t index = IDLE_INDEX;
    for (uint8_t i = 0; i < tasks::COUNT; i++)
        if (handle_[i] == task) index = i;
    writeNote(NOTE_STACK, index);
    NVIC_SystemReset();
}

void rtosAssertFailed(uint32_t line) {
    taskDISABLE_INTERRUPTS();
    writeNote(NOTE_ASSERT, (uint16_t)line);
    NVIC_SystemReset();
}

}  // extern "C"

namespace tasks {

void start() {
    for (uint8_t i = 0; i < COUNT; i++) {
        const Spec &s = SPECS[i];
        handle_[i] = xTaskCreateStatic(s.fn, s.name, s.stackWords, nullptr, s.priority, STACKS[i], &tcb_[i]);
    }
    IWatchdog.begin(IWDG_TIMEOUT_US);
    vTaskStartScheduler();
    for (;;) {
    }   // not reached: the scheduler only returns if the idle task could not be created
}

void checkIn(Id id) { beat_[id].last = xTaskGetTickCount(); }

void waitNext(TickType_t &wake, uint32_t periodMs) {
    const TickType_t period = pdMS_TO_TICKS(periodMs);
    if (xTaskGetTickCount() - wake >= 2 * period) wake = xTaskGetTickCount();
    vTaskDelayUntil(&wake, period);
}

void print(Reply reply) {
    reply("task        state    prio  stack free      period  check-in  worst  deadline  late\r\n");
    for (uint8_t i = 0; i < COUNT; i++) {
        const Spec &s = SPECS[i];
        const Beat &b = beat_[i];
        const TickType_t last = b.last;   // before the clock: the tasks keep running while this prints
        const TickType_t age = xTaskGetTickCount() - last;
        reply("%-11s %-8s %4lu  %4lu of %4u B  %4u ms  %5lu ms %4lu ms %5u ms  %lu\r\n", s.name,
              stateName(eTaskGetState(handle_[i])), (unsigned long)uxTaskPriorityGet(handle_[i]),
              (unsigned long)uxTaskGetStackHighWaterMark(handle_[i]) * 4, s.stackWords * 4, s.periodMs,
              (unsigned long)age, (unsigned long)b.worst, s.deadlineMs, (unsigned long)b.misses);
    }
    TaskHandle_t idle = xTaskGetIdleTaskHandle();
    reply("%-11s %-8s %4lu  %4lu of %4u B\r\n", "IDLE", stateName(eTaskGetState(idle)), 0UL,
          (unsigned long)uxTaskGetStackHighWaterMark(idle) * 4, configMINIMAL_STACK_SIZE * 4);
    reply("Watchdog (%lu ms): %s\r\n", (unsigned long)(IWDG_TIMEOUT_US / 1000),
          failed_ ? "NOT reloaded any more, a task missed its deadline: reset coming" : "reloaded, every task on time");
}

const char *resetNote() {
    static char text[72];
    static bool read = false;
    if (read) return text;
    read = true;
    enableBackup();
    const uint16_t note = (uint16_t)BKP->DR1, value = (uint16_t)BKP->DR2;
    writeNote(NOTE_NONE, 0);
    text[0] = 0;
    if (note == NOTE_WATCHDOG) snprintf(text, sizeof text, "task '%s' stopped checking in", taskName(value));
    else if (note == NOTE_STACK) snprintf(text, sizeof text, "stack overflow in task '%s'", taskName(value));
    else if (note == NOTE_ASSERT) snprintf(text, sizeof text, "FreeRTOS assert, line %u", value);
    return text;
}

}  // namespace tasks

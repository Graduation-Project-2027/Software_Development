#include "rtos.h"

#include <soc.h>
#include <stdio.h>
#include <zephyr/drivers/hwinfo.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/fatal.h>
#include <zephyr/sys/reboot.h>

#include "config.h"

namespace rtos {
namespace {

struct Spec {
    const char *name;
    int priority;
    uint32_t deadlineMs;   // longest allowed gap between two check-ins
};

constexpr Spec SPECS[TASK_COUNT] = {
    {"supervisor", 1, 0},      // watches the others; its own hang stops the feeding too
    {"safety", 2, 20},         // 2 ms period
    {"can", 3, 100},           // 1 ms period
    {"lift", 4, 50},           // 1 ms period
    {"imu", 5, 500},           // 1 ms period; looking for a missing sensor waits 100 ms (datasheet reset)
    {"indicate", 6, 200},      // 20 ms period
    {"console", 7, 1000},      // 2 ms period; replies wait up to 60 ms for the USB host
};

constexpr uint32_t SUPERVISOR_PERIOD_MS = 50;

// Stack sizes in bytes: the FreeRTOS sizes plus room for Zephyr's thread overhead and the FPU context.
// "tasks" shows what is left on the hardware (CONFIG_INIT_STACKS).
K_THREAD_STACK_DEFINE(stackSupervisor, 1536);
K_THREAD_STACK_DEFINE(stackSafety, 2048);
K_THREAD_STACK_DEFINE(stackCan, 2560);
K_THREAD_STACK_DEFINE(stackLift, 2048);
K_THREAD_STACK_DEFINE(stackImu, 3072);
K_THREAD_STACK_DEFINE(stackIndicate, 3072);
K_THREAD_STACK_DEFINE(stackConsole, 3584);

k_thread_stack_t *const STACKS[TASK_COUNT] = {stackSupervisor, stackSafety, stackCan, stackLift,
                                              stackImu, stackIndicate, stackConsole};
const size_t STACK_SIZES[TASK_COUNT] = {
    K_THREAD_STACK_SIZEOF(stackSupervisor), K_THREAD_STACK_SIZEOF(stackSafety), K_THREAD_STACK_SIZEOF(stackCan),
    K_THREAD_STACK_SIZEOF(stackLift), K_THREAD_STACK_SIZEOF(stackImu), K_THREAD_STACK_SIZEOF(stackIndicate),
    K_THREAD_STACK_SIZEOF(stackConsole)};

struct k_thread threads_[TASK_COUNT];
k_tid_t tid_[TASK_COUNT] = {};
TaskFn fn_[TASK_COUNT] = {};

struct Note {
    atomic_t value;
    struct k_sem sem;
};
Note notes_[TASK_COUNT];

// 32 bits, so a thread's write and the supervisor's read are each one instruction.
volatile uint32_t lastCheckIn_[TASK_COUNT] = {};
volatile uint32_t maxGap_[TASK_COUNT] = {};   // longest gap the supervisor saw, ms
bool missed_[TASK_COUNT] = {};
bool tripped_ = false;
bool running_ = false;

const struct device *const wdt_ = DEVICE_DT_GET(DT_NODELABEL(iwdg));
int wdtChannel_ = -1;
bool wdtRunning_ = false;
bool watchdogReset_ = false;
char lastReset_[100] = "";   // for the "tasks" command: the USB terminal is rarely open at start-up

// Reset reason in an RTC backup register (BKP0R belongs to the DFU reboot, bootloader.cpp).
constexpr uint32_t REASON_MAGIC = 0xB1000000u;
enum Reason : uint32_t { REASON_MISS = 1, REASON_STACK = 2, REASON_FATAL = 3, REASON_FAULT = 4 };
// BKP2R: the program counter of a CPU fault or fatal error (look it up with addr2line on firmware.elf).

void backupAccess() {
    RCC->APB1ENR |= RCC_APB1ENR_PWREN;
    (void)RCC->APB1ENR;
    PWR->CR |= PWR_CR_DBP;
}

void recordReason(Reason r, uint32_t value, uint32_t pc) {
    backupAccess();
    RTC->BKP2R = pc;
    RTC->BKP1R = REASON_MAGIC | (r << 16) | (value & 0xFFFF);
}

int indexOf(k_tid_t t) {
    for (int i = 0; i < TASK_COUNT; i++)
        if (tid_[i] == t) return i;
    return -1;
}

// Last words: relay open, lift motors off, then reset. Runs with interrupts locked, so nothing else can
// switch the relay back on.
[[noreturn]] void failSafe(Reason r, uint32_t value, uint32_t pc = 0) {
    (void)irq_lock();
    failSafeOutputs();
    recordReason(r, value, pc);
    NVIC_SystemReset();
    for (;;) {}
}

void entry(void *p1, void *, void *) {
    const int i = (int)(intptr_t)p1;
    fn_[i]();
}

void supervisor() {
    int64_t next = 0;
    for (;;) {
        sleepUntilNext(next, SUPERVISOR_PERIOD_MS);
        const uint32_t now = k_uptime_get_32();   // no other thread of the table runs until this one sleeps
        lastCheckIn_[SUPERVISOR] = now;
        bool ok = true;
        for (int i = SUPERVISOR + 1; i < TASK_COUNT; i++) {
            if (!tid_[i]) continue;
            const uint32_t gap = now - lastCheckIn_[i];
            if (gap > maxGap_[i]) maxGap_[i] = gap;
            if (gap <= SPECS[i].deadlineMs) continue;
            ok = false;
            if (!missed_[i]) {
                missed_[i] = true;
                // The late thread may be the safety thread: open the relay now rather than when the
                // IWDG fires. The reason is printed after the restart.
                failSafe(REASON_MISS, (uint32_t)i);
            }
        }
        if (!ok) tripped_ = true;   // once missed, never feed again: the IWDG resets the MCU
        if (!tripped_ && wdtChannel_ >= 0) wdt_feed(wdt_, wdtChannel_);
    }
}

void startWatchdog() {
    if (!device_is_ready(wdt_)) return;
    wdt_timeout_cfg cfg = {};
    cfg.window.min = 0;
    cfg.window.max = IWDG_TIMEOUT_US / 1000;
    cfg.flags = WDT_FLAG_RESET_SOC;
    wdtChannel_ = wdt_install_timeout(wdt_, &cfg);
    // Fed whenever a time-out was installed, also if wdt_setup() reports an error: the IWDG may be running
    // then. The relay only closes when it certainly is (watchdogRunning(), main.cpp).
    if (wdtChannel_ >= 0) wdtRunning_ = wdt_setup(wdt_, WDT_OPT_PAUSE_HALTED_BY_DBG) == 0;
}

}  // namespace

void create(Task t, TaskFn fn) {
    fn_[t] = fn;
    notes_[t].value = ATOMIC_INIT(0);
    k_sem_init(&notes_[t].sem, 0, 1);
    lastCheckIn_[t] = k_uptime_get_32();
    tid_[t] = k_thread_create(&threads_[t], STACKS[t], STACK_SIZES[t], entry, (void *)(intptr_t)t, nullptr, nullptr,
                              SPECS[t].priority, 0, K_FOREVER);
    k_thread_name_set(tid_[t], SPECS[t].name);
}

void start() {
    create(SUPERVISOR, supervisor);
    uint32_t cause = 0;
    if (hwinfo_get_reset_cause(&cause) == 0) {
        watchdogReset_ = cause & RESET_WATCHDOG;
        hwinfo_clear_reset_cause();
    }
    if (watchdogReset_ && !lastReset_[0]) snprintf(lastReset_, sizeof lastReset_, "Last reset: by the MCU watchdog");
    startWatchdog();
    const uint32_t now = k_uptime_get_32();
    for (int i = 0; i < TASK_COUNT; i++) lastCheckIn_[i] = now;
    running_ = true;
    // main() has priority 0, above all of them: they start running when it returns.
    for (int i = 0; i < TASK_COUNT; i++)
        if (tid_[i]) k_thread_start(tid_[i]);
}

void sleepUntilNext(int64_t &next, uint32_t periodMs) {
    const int64_t now = k_uptime_get();
    if (next == 0 || now - next > (int64_t)periodMs) next = now;
    next += periodMs;
    k_sleep(K_TIMEOUT_ABS_MS(next));
}

void checkIn(Task t) { lastCheckIn_[t] = k_uptime_get_32(); }

bool running() { return running_; }
bool isTask(Task t) { return running_ && tid_[t] && k_current_get() == tid_[t]; }
const char *name(Task t) { return SPECS[t].name; }

void notify(Task t, uint32_t value) {
    atomic_set(&notes_[t].value, (atomic_val_t)value);
    k_sem_give(&notes_[t].sem);
}

bool waitNotify(Task t, uint32_t &value, uint32_t timeoutMs) {
    if (k_sem_take(&notes_[t].sem, K_MSEC(timeoutMs)) != 0) return false;
    value = (uint32_t)atomic_set(&notes_[t].value, 0);
    return true;
}

void clearNotify(Task t) {
    k_sem_reset(&notes_[t].sem);
    atomic_set(&notes_[t].value, 0);
}

bool watchdogRunning() { return wdtRunning_; }
bool watchdogCausedReset() { return watchdogReset_; }

bool takeResetReason(char *msg, size_t n) {
    backupAccess();
    const uint32_t v = RTC->BKP1R, pc = RTC->BKP2R;
    RTC->BKP1R = 0;
    RTC->BKP2R = 0;
    if ((v & 0xFF000000u) != REASON_MAGIC) return false;
    const uint32_t value = v & 0xFFFF;
    const char *task = value < TASK_COUNT ? SPECS[value].name : "of Zephyr (driver, USB or main)";
    switch ((v >> 16) & 0xFF) {
        case REASON_MISS:  snprintf(msg, n, "Last reset: task %s missed its watchdog check-in", task); break;
        case REASON_STACK: snprintf(msg, n, "Last reset: stack overflow in task %s", task); break;
        case REASON_FATAL: snprintf(msg, n, "Last reset: Zephyr fatal error %lu at PC 0x%08lX", (unsigned long)value,
                                    (unsigned long)pc); break;
        case REASON_FAULT: snprintf(msg, n, "Last reset: CPU fault (Zephyr error %lu) at PC 0x%08lX", (unsigned long)value,
                                    (unsigned long)pc); break;
        default:           return false;
    }
    snprintf(lastReset_, sizeof lastReset_, "%s", msg);
    return true;
}

void printTasks(Reply reply) {
    reply("task        prio  state      stack  free  check-in  limit  worst  missed\r\n");
    for (int i = 0; i < TASK_COUNT; i++) {
        if (!tid_[i]) continue;
        size_t unused = 0;
        (void)k_thread_stack_space_get(tid_[i], &unused);
        char state[24];
        const uint32_t last = lastCheckIn_[i];   // before the clock: the tasks keep running while this prints
        const uint32_t age = k_uptime_get_32() - last;
        reply("%-10s  %4d  %-9s  %5u  %4u  %5lu ms  %5lu  %5lu  %s\r\n", SPECS[i].name, k_thread_priority_get(tid_[i]),
              k_thread_state_str(tid_[i], state, sizeof state), (unsigned)STACK_SIZES[i], (unsigned)unused,
              (unsigned long)age, (unsigned long)SPECS[i].deadlineMs, (unsigned long)maxGap_[i],
              missed_[i] ? "YES" : "no");
    }
    reply("stack and free in bytes; worst = longest gap between check-ins the supervisor saw (it looks every %lu ms)\r\n",
          (unsigned long)SUPERVISOR_PERIOD_MS);
    reply("MCU watchdog: %s\r\n", wdtRunning_ ? "running" : "NOT RUNNING, the relay stays open");
    if (lastReset_[0]) reply("%s\r\n", lastReset_);
    if (tripped_) reply("A task missed its check-in: the IWDG is no longer fed and resets the MCU\r\n");
}

}  // namespace rtos

// Every fatal error (CPU fault, stack overflow caught by the MPU guard, k_panic, failed assert) ends
// here instead of Zephyr's default halt: relay open, lift off, reason recorded, reset.
extern "C" void k_sys_fatal_error_handler(unsigned int reason, const struct arch_esf *esf) {
    const uint32_t pc = esf ? esf->basic.pc : 0;
    if (reason == K_ERR_STACK_CHK_FAIL) {
        const int i = rtos::indexOf(k_current_get());
        rtos::failSafe(rtos::REASON_STACK, i < 0 ? 0xFF : (uint32_t)i);
    }
    // CPU faults arrive as K_ERR_ARM_* codes (from K_ERR_ARCH_START up, listed in arch/arm/arch.h). The CFSR
    // is not worth reading here: Zephyr has already cleared it.
    if (reason == K_ERR_CPU_EXCEPTION || reason >= K_ERR_ARCH_START) rtos::failSafe(rtos::REASON_FAULT, reason, pc);
    rtos::failSafe(rtos::REASON_FATAL, reason, pc);
}

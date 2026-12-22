# FreeRTOS for this robot, from zero

This guide is for someone who has written Arduino-style firmware (`setup()` once, then `loop()`
forever) for STM32 boards and has never used a real-time operating system. It explains what FreeRTOS
is, why the Blackpill and the Bluepill are moving to it, every idea you need to read their code, and
how to build, flash, watch and debug the result.

The examples come from the LEVERAGE AMR. Both boards now run FreeRTOS. The periods, priorities,
stack sizes and deadlines quoted here match the code at the time of writing, but the source of truth
is the "Tasks" section of each board's README
([Blackpill](Blackpill_CAN_Software/README.md#tasks), [Bluepill](Bluepill_IMU_Node/README.md#tasks))
and the task tables in `Blackpill_CAN_Software/src/rtos.cpp` and `Bluepill_IMU_Node/src/tasks.cpp`.
If this guide and a README disagree, the README wins.

The FreeRTOS versions have been built and reviewed but not yet run on the robot. Task timing, stack
margins and the fail-safe paths still need checking on the hardware; see
[What changed in this project](#what-changed-in-this-project).

## Contents

1. [Why bother](#why-bother)
2. [What an RTOS is, and why FreeRTOS](#what-an-rtos-is-and-why-freertos)
3. [Core ideas](#core-ideas)
4. [How our firmware uses these ideas](#how-our-firmware-uses-these-ideas)
5. [What changed in this project](#what-changed-in-this-project)
6. [Operating it](#operating-it)
7. [Troubleshooting](#troubleshooting)
8. [Adding a new task](#adding-a-new-task)
9. [Glossary](#glossary)

## Why bother

Before the port, both STM32 boards ran a super-loop. A super-loop is one `loop()` function that
calls every job in turn, as fast as it can, forever:

```cpp
void loop() {
  checkEstop();       // button, host watchdog, relay
  serviceCan();       // read and send frames on the MCP2515
  updateLift();       // motors, encoders, limit switches
  updateImu();        // read the MPU9250 over I2C
  updateLights();     // stack light, buzzer, NeoPixels
  serviceConsole();   // USB commands
}
```

This works well while every function is short. The e-stop check runs once per pass, and if a pass
takes 200 microseconds, the e-stop is checked 5000 times a second. Nobody worries.

The trouble starts as features pile up, because the time between two e-stop checks is the sum of
everything else in the loop. Some examples from this robot:

- The IMU driver waits about 100 ms for the MPU9250 to come out of reset when it goes looking for a
  sensor that has dropped off the bus. In a super-loop, that 100 ms is 100 ms during which nobody
  reads the e-stop button and nobody checks whether the Pi is still sending wheel commands.
- A console command such as `status` writes a lot of text. Over USB, a write can wait for the host
  to take the data (the Blackpill allows up to 60 ms). Same effect: the e-stop logic waits for the
  terminal.
- Starting the MCP2515 CAN controller waits 5 ms, and changing its mode can take up to 10 ms.

None of these is a bug in the function itself. Each one is reasonable on its own. The problem is that
in a super-loop, the slowest thing in the loop sets the reaction time of the most important thing.

The second problem is jitter, which means variation in timing. The lift wants to read its encoders
at a steady rate, and the IMU filter wants samples at an even spacing. In a super-loop, the time
between two lift updates is 200 microseconds on a quiet pass and 60 ms on a pass where somebody
typed a command. You can patch around this with `millis()` checks ("only run if 1 ms has passed"),
but that only stops a job from running too often. It cannot make a job run on time while another
job is busy.

The usual fixes in a super-loop are to split every slow job into small steps (a state machine) and
to never wait for anything. That works, and the hoverboard motor board will stay that way, because
it is small and does one thing. On the Blackpill, with e-stop, lift, CAN, IMU, lights and a console,
it turns every driver into a puzzle. An RTOS solves the problem differently: the e-stop code gets to
interrupt the slow code.

## What an RTOS is, and why FreeRTOS

An operating system, at its smallest, is code that decides which piece of your program runs on the
CPU right now. A real-time operating system (RTOS) is one built to make that decision in a
predictable way, so you can say "the e-stop logic starts within a few microseconds of its timer
expiring, no matter what the console is doing". Real-time does not mean fast. It means the worst
case is known.

On a microcontroller, an RTOS is not a separate program you install. It is a library that you
compile into your firmware. Your firmware still owns the whole chip. The RTOS adds a scheduler (the
part that switches between jobs) and a set of tools for the jobs to pass data to each other safely.

FreeRTOS is one such library. It is small (the kernel is a handful of C files, roughly 5 to 10 KB of
flash on a Cortex-M), MIT licensed, maintained by Amazon Web Services since 2017, and has been ported
to almost every microcontroller there is. It is only a kernel: it gives you tasks, queues, mutexes,
semaphores, notifications and timers. It does not give you drivers, a file system or a network
stack. On our boards, the drivers still come from the STM32duino Arduino core and our own code.

We use the STM32duino FreeRTOS library, which packages FreeRTOS for the Arduino core we already use.
In PlatformIO it is one line in `platformio.ini`:

```ini
lib_deps =
    stm32duino/STM32duino FreeRTOS@10.3.3
```

Version 10.3.3 of the library contains the FreeRTOS kernel 10.3.1. The platform is pinned to
`ststm32@12.1.1` (Arduino core 1.9.0, GCC 9) so every machine builds the same thing.

### Zephyr, and the third option

Zephyr is a larger RTOS run by the Linux Foundation. Where FreeRTOS is a kernel you drop into an
existing project, Zephyr is a whole platform: its own build system (`west`, CMake, Kconfig), a
devicetree file that describes the board's hardware, a driver model with drivers for hundreds of
chips, and stacks for USB, Bluetooth, networking and file systems. It supports both of our chips.

The third option is to keep the bare-metal super-loop, with no RTOS at all.

| | Super-loop (bare metal) | FreeRTOS | Zephyr |
|---|---|---|---|
| What it is | Your own `loop()` | A scheduler library | A full RTOS platform with drivers |
| Fits our Arduino code | Yes, it is our code | Yes, our drivers and libraries stay | No, drivers and build move to Zephyr's model |
| Build system | PlatformIO | PlatformIO, one extra library | `west`, CMake, Kconfig, devicetree |
| Flash on the 64 KB Bluepill | Smallest | Kernel adds about 5.5 KB | Possible, but tight once USB/console/drivers are in |
| Slow code delays urgent code | Yes | No, if priorities are right | No |
| Learning curve | None | Moderate (this guide) | Steep |
| Drivers and stacks included | None | None | Many |

FreeRTOS fits this project for three reasons. The code base is STM32duino (Arduino on STM32), with
libraries such as `IWatchdog`, `Wire` and our own MCP2515, IMU and lights code, and FreeRTOS lets us
keep all of it. The Bluepill has 64 KB of flash and 20 KB of RAM, and the plain build already uses
most of that flash. And the build stays a normal PlatformIO build that the rest of the team already
knows.

Zephyr would give us real drivers for CAN, I2C and USB with one common API, a shell, logging and a
lot of tooling. It would cost a rewrite of every driver and library onto Zephyr's APIs, a new build
system to learn, and more flash. For a graduation project with a working Arduino code base, that is
a bad trade. If you start a new board from scratch someday, Zephyr is worth a look.

## Core ideas

All snippets use the FreeRTOS API as the STM32duino library exposes it: `#include <STM32FreeRTOS.h>`
and then the plain FreeRTOS functions. They are simplified to show one idea at a time.

### Task

A task is a function that runs forever, as if it had the CPU to itself. It looks like a little
`loop()` with its own `for (;;)`:

```cpp
void indicateTask(void *) {
  for (;;) {
    updateStackLight();
    vTaskDelay(pdMS_TO_TICKS(20));   // sleep 20 ms, let other tasks run
  }
}
```

A task must never return. Each task gets its own stack (its own memory for local variables and
function calls) and a small record the kernel keeps about it, the task control block (TCB).

On the Blackpill there is one task per job: safety, can, lift, imu, indicate, console, plus a
supervisor that watches the others. Each one is written as if it were alone, and it is allowed to
wait. The imu task can sit for 100 ms waiting for the sensor to reset, because while it waits, the
other tasks run.

### Scheduler

The scheduler is the part of FreeRTOS that picks which task runs. You start it once, at the end of
`setup()`, and it never returns:

```cpp
#include <STM32FreeRTOS.h>

static StackType_t blinkStack[128];    // 128 words = 512 bytes
static StaticTask_t blinkTcb;

void blinkTask(void *) {
  pinMode(LED_BUILTIN, OUTPUT);
  for (;;) {
    digitalToggle(LED_BUILTIN);
    vTaskDelay(pdMS_TO_TICKS(500));
  }
}

void setup() {
  xTaskCreateStatic(blinkTask, "blink", 128, nullptr, 1, blinkStack, &blinkTcb);
  vTaskStartScheduler();               // starts the tasks; never returns
}

void loop() {}                         // not used once the scheduler runs
```

Switching from one task to another is called a context switch. The CPU saves the registers of the
task that stops (onto that task's own stack) and loads the registers of the task that starts. On a
Cortex-M this takes a few microseconds.

About `loop()`: the STM32duino library, by default, calls `loop()` from the idle task (see
[The idle task](#the-idle-task)). Our configuration turns that off, so in our firmware `loop()` is
empty and never matters.

### Tick

The tick is a timer interrupt that fires at a fixed rate. Ours fires 1000 times a second
(`configTICK_RATE_HZ = 1000`), so one tick is 1 ms. On every tick, the kernel counts time, wakes any
task whose sleep has run out, and switches to it if it is more important than the one running.

All FreeRTOS times are in ticks. `pdMS_TO_TICKS(20)` converts 20 ms to ticks, which is 20 at our tick
rate. Write it that way anyway, so the code still reads right if the rate ever changes.

On STM32duino, the same SysTick interrupt also drives `millis()` and `HAL_GetTick()`. That is why the
tick rate must stay at 1000 Hz in our `STM32FreeRTOSConfig.h`: change it and `millis()` breaks.

A 1 kHz tick also means a task cannot sleep for less than about 1 ms, and `vTaskDelay(1)` sleeps until
the next tick, which may be anywhere from almost 0 to 1 ms away.

### Priorities and preemption

Every task has a priority, a number. In FreeRTOS, a higher number means more important. The idle
task has priority 0. (Careful: STM32 interrupt priorities work the other way round. See
[Interrupt rules](#interrupt-rules).)

The rule the scheduler follows is simple: the highest-priority task that is able to run is the one
that runs. If two ready tasks share a priority, they take turns, one tick each (time slicing).

Preemption means the scheduler will stop a running task in the middle of its code, without asking,
when a more important task becomes ready. Here is what that buys us:

1. The console task (lowest priority) is formatting a long `status` reply.
2. The tick fires. The safety task's 2 ms sleep is over, so safety becomes ready.
3. Safety has a higher priority than console, so the scheduler switches to safety right away,
   inside the tick interrupt's return. The console's half-built string stays on the console's stack.
4. Safety reads the button, checks the host watchdog, sets the relay, and goes back to sleep.
5. The console continues exactly where it stopped. It never notices.

The e-stop check now waits for nothing slower than itself. That is the whole point of the port.

The price: a high-priority task that never sleeps starves every task below it. Starve means they
never get CPU time. In a super-loop, `while (!flag) {}` only wastes time. In an RTOS, the same busy
wait in a high-priority task stops the lower tasks dead. Every task has to block (wait for time or
for data) at some point in each cycle.

### Task states

At any moment, each task is in one of four states:

| State | Meaning | Robot example |
|---|---|---|
| Running | On the CPU now. Only one task at a time on these chips | The console task while it prints the `tasks` table |
| Ready | Able to run, waiting for a more important task to finish | The lift task while safety runs |
| Blocked | Waiting for time to pass or for data, with an optional timeout | The indicate task during its 20 ms sleep, or can waiting on a queue |
| Suspended | Put aside with `vTaskSuspend()` until someone calls `vTaskResume()` | We do not use this in normal operation |

```mermaid
stateDiagram-v2
    Ready --> Running: highest priority ready task
    Running --> Ready: a more important task became ready
    Running --> Blocked: vTaskDelay, queue empty, waiting for a mutex
    Blocked --> Ready: time up, data arrived, timeout
    Running --> Suspended: vTaskSuspend
    Suspended --> Ready: vTaskResume
```

A healthy system spends most of its time with every task blocked and the idle task running. A task
that shows "ready" for a long time is being starved by something above it.

### vTaskDelay and vTaskDelayUntil

There are two ways to sleep, and periodic tasks should use the second one.

`vTaskDelay(n)` sleeps n ticks counted from now. If the indicate task does 3 ms of work and then calls
`vTaskDelay(pdMS_TO_TICKS(20))`, its period is 23 ms. If the work takes 5 ms next time, the period is
25 ms. The period drifts with the work.

`vTaskDelayUntil(&last, n)` sleeps until n ticks after the last wake time. The kernel keeps the
schedule, so the task wakes every 20 ms no matter how long the work took (as long as the work is
shorter than the period):

```cpp
void liftTask(void *) {
  TickType_t last = xTaskGetTickCount();     // the schedule starts now
  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(1)); // wake at last + 1 ms, then last is updated
    readEncoders();
    runSpeedLoops();
  }
}
```

One thing to know: if the work ever overruns by several periods, `vTaskDelayUntil` in our kernel
version does not skip the missed wake-ups. It returns at once for each missed period until it has
caught up, so the task runs several passes back to back. Both boards wrap it so the schedule restarts
from "now" after an overrun instead: `rtos::sleepUntilNext()` on the Blackpill (when more than one
period behind) and `tasks::waitNext()` on the Bluepill (when two periods behind). Use those wrappers
in new tasks.

Your Arduino `delay()` is a separate story. In the STM32duino core, `delay()` spins in a loop and
calls `yield()`. Both boards replace `yield()` so that, when it is called from a task with interrupts
enabled, it sleeps with `vTaskDelay(1)`. Before the scheduler starts, inside an interrupt or with
interrupts masked, it stays a busy wait. That way a library that calls `delay()` (the MCP2515
start-up, the IMU reset) lets the lower tasks run. In new code, call `vTaskDelay` or the wrappers
above directly.

### Stacks and stack overflow

A stack is the memory where a function keeps its local variables, the return address and saved
registers. In a super-loop there is one stack, at the top of RAM, and it grows as deep as it needs.
In FreeRTOS, every task has its own stack of a fixed size, chosen by you.

Sizes in FreeRTOS are in words. A word is 4 bytes on these chips, so a 512-word stack is 2 KB.

If a task uses more stack than it has, it writes past the end into whatever memory comes next,
probably another task's stack or a global variable. That is a stack overflow, and it causes the worst
kind of bug: something unrelated breaks, sometimes much later. Things that eat stack:

- big local arrays (`char buf[512];` inside a function),
- `snprintf` and friends, especially with `%f`, which can use several hundred bytes,
- deep call chains and recursion,
- the FPU (on the F411), which saves extra registers on every switch.

FreeRTOS can check for this. With `configCHECK_FOR_STACK_OVERFLOW 2` (our setting), the kernel fills
each stack with a known pattern when the task is created, and at every context switch it checks
that the last 16 bytes of the stack still hold the pattern and that the stack pointer is in range.
If either check fails, it calls a function you provide:

```cpp
extern "C" void vApplicationStackOverflowHook(TaskHandle_t task, char *name) {
  // Blackpill: open the relay, stop the lift motors, note which task, reset the MCU.
  // Bluepill: note which task, reset the MCU.
}
```

This check tells you about an overflow after the fact; it does not prevent one. It runs at switch time, so an overflow can do damage
before it is seen, and a big jump past the end can miss the pattern. The real protection is to give
each stack room to spare and to measure it.

The measurement is the high-water mark: the smallest amount of stack that has stayed free since the
task started. `uxTaskGetStackHighWaterMark(handle)` returns it, in words. The `tasks` console command
shows it for every task.

### Queues

Tasks run in the same memory, so they could share global variables. Without care that goes wrong:
the lift task might read a command while the can task is halfway through writing it. A queue is the
safe way to pass data from one task to another.

A FreeRTOS queue holds a fixed number of items of a fixed size. Sending copies the item into the
queue; receiving copies it out, oldest first. A task can block on a queue: "wake me when something
arrives, or after 5 ms".

```cpp
struct CmdMsg { uint8_t data[8]; uint8_t len; };

static StaticQueue_t liftQControl;
static uint8_t liftQStorage[4 * sizeof(CmdMsg)];
static QueueHandle_t liftQ;

// in setup(), before the scheduler starts:
liftQ = xQueueCreateStatic(4, sizeof(CmdMsg), liftQStorage, &liftQControl);

// can task: a LIFT_CMD frame arrived. Never wait: if the queue is full, count a drop.
CmdMsg m = toCmd(frame);
if (xQueueSend(liftQ, &m, 0) != pdTRUE) stats.queueDrops++;

// lift task: take every waiting command, never wait.
CmdMsg c;
while (xQueueReceive(liftQ, &c, 0) == pdTRUE) applyLiftCommand(c);
```

The last argument of `xQueueSend` and `xQueueReceive` is how long to wait, in ticks: `0` means don't
wait at all, `portMAX_DELAY` means wait forever. Our tasks that must keep their timing send with `0`
and count the drop if the queue is full, rather than wait for a slower task.

Queues also solve a hardware problem. Only the can task talks to the MCP2515 on SPI. If two tasks
used SPI at the same time, their bytes would interleave and both transfers would be garbage. So any
task that wants to send a frame puts it in a queue, and the can task does the sending. Each piece of
hardware has exactly one owner task, and the others talk to the owner through queues.

### Mutexes and priority inversion

A mutex (mutual exclusion) is a lock. A task takes it before using a shared thing, and gives it back
after. A second task that tries to take it blocks until it is free.

```cpp
static StaticSemaphore_t outMutexBuf;
static SemaphoreHandle_t outMutex = xSemaphoreCreateMutexStatic(&outMutexBuf);

void printLine(const char *line) {
  if (xSemaphoreTake(outMutex, pdMS_TO_TICKS(2)) != pdTRUE) return;  // drop the line, don't wait longer
  Serial.print(line);
  xSemaphoreGive(outMutex);
}
```

The Bluepill uses exactly this so console lines from different tasks don't get mixed together
mid-line. Tasks other than the console wait at most 2 ms for it (trace lines don't wait at all) and
drop the line if they can't get it. The Blackpill has no mutex anywhere; its tasks print into a 2 KB
ring buffer that only the console task empties, and a full buffer drops the text instead of waiting.

Mutexes have a famous trap called priority inversion. Picture three Blackpill tasks:

1. The console (low) takes a mutex and starts a slow print.
2. Safety (high) wakes up and wants the same mutex. It blocks, waiting for the console.
3. The lift task (medium) wakes up. It is more important than the console, so it runs, and the
   console, still holding the mutex, waits for the lift.

Now safety, the most important task, is waiting for the lift, a less important one. Priorities are
upside down. This exact bug kept resetting NASA's Mars Pathfinder lander in 1997.

FreeRTOS mutexes reduce the damage with priority inheritance: while a low task holds a mutex that a
high task wants, the low task temporarily gets the high priority, so the medium task can't cut in.
That bounds the wait, but safety still has to wait as long as the console holds the lock, and a USB
print can take tens of milliseconds.

So our rule is stronger: the safety task never takes a mutex that a lower task might hold. It never
waits on anything slower than itself. It receives inputs from a queue without waiting, sends its
e-stop broadcast into a queue without waiting, and publishes its state as a small snapshot that other
tasks copy inside a very short critical section (see [Critical sections](#critical-sections)).

### Semaphores and task notifications

A semaphore is a signal between tasks, or from an interrupt to a task. A binary semaphore is a flag
that one side gives and the other side takes ("something happened"). A counting semaphore counts
how many times it was given. FreeRTOS builds them on top of queues.

For the common case, "wake one specific task", FreeRTOS has a lighter tool: the task notification.
Every task has a built-in 32-bit notification value, so there is nothing to create.

```cpp
// The console asks the imu task to run a command, then waits for the answer.
xTaskNotifyGive(imuTaskHandle);                    // poke the imu task
// ... in the imu task:
ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));      // sleep until poked (or 100 ms pass)
```

Our console uses notifications this way. When you type a command that belongs to another task, such
as an `imu` command, the console hands it to the owner task, then waits on a notification for the
reply.

The classic use is an interrupt waking a task. Suppose the MCP2515's INT pin were wired to an EXTI
interrupt (a pin-change interrupt). The interrupt should do almost nothing, just wake the can task:

```cpp
void mcpIntHandler() {                               // runs as an interrupt
  BaseType_t woken = pdFALSE;
  vTaskNotifyGiveFromISR(canTaskHandle, &woken);
  portYIELD_FROM_ISR(woken);                         // switch to the can task on exit if it outranks the current one
}

void canTask(void *) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1));      // wake on the interrupt, or every 1 ms anyway
    readAndDispatchFrames();
  }
}
```

Our firmware polls instead: the can task wakes every 1 ms and asks the controller what it has,
and no interrupt calls FreeRTOS. Polling at 1 ms is simple and fast enough for our traffic. The
snippet shows the pattern for when you need lower latency.

### Interrupt rules

An interrupt service routine (ISR) is a function the hardware calls when something happens: a pin
changes, a byte arrives, a timer runs out. It runs on top of whatever task was running. Rules:

- Keep it short. Read the hardware, store the result, wake a task, return. Do the real work in the task.
- Never block. An ISR is not a task and cannot sleep, so `vTaskDelay`, `xQueueReceive` with a timeout,
  or `xSemaphoreTake` are forbidden.
- Only call the functions whose name ends in `FromISR`: `xQueueSendFromISR`, `xSemaphoreGiveFromISR`,
  `vTaskNotifyGiveFromISR`, `xTaskNotifyFromISR`. They take a `BaseType_t *` argument that tells you
  whether you woke a task more important than the one that was interrupted. Pass it to
  `portYIELD_FROM_ISR()` at the end.
- Interrupt priority matters. On STM32, the NVIC (the interrupt controller) uses lower numbers for
  more urgent interrupts, the opposite of FreeRTOS task priorities. An ISR may call `FromISR` functions
  only if its NVIC priority is numerically equal to or greater than (less urgent than)
  `configMAX_SYSCALL_INTERRUPT_PRIORITY`. Both chips have 4 priority bits (levels 0 to 15), and both
  boards' `STM32FreeRTOSConfig.h` set the limit to level 5 (`configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY`).
  ISRs at levels 0 to 4 must not call FreeRTOS at all, but FreeRTOS never delays them.

Breaking these rules usually shows up as a failed `configASSERT` (see
[Troubleshooting](#troubleshooting)) or as a crash that only happens under load.

The port hit a real case of this. The Arduino core's USB serial driver on the Blackpill calls
`malloc()` inside the USB interrupt when a PC opens the port. The library's default `malloc` lock
asserts when it is used inside an interrupt, and our assert resets the board, so every USB connection
would have reset the Blackpill. The fix has two parts: `MALLOCS_INSIDE_ISRs` in the Blackpill's
`STM32FreeRTOSConfig.h` makes the lock mask interrupts up to level 5 instead of asserting, and
`-D USBD_IRQ_PRIO=6` in `platformio.ini` moves the USB interrupt to level 6, below the limit, so the
lock covers it.

### Critical sections

Sometimes two tasks share a few bytes and a queue is overkill, for example the latest wheel speeds
that the can task receives and the imu task reads. A critical section is a stretch of code during
which nothing else can run: no task switch, no interrupt (or no interrupt below a certain urgency).

```cpp
taskENTER_CRITICAL();
wheelSpeeds = latest;        // a few words: copy and leave
taskEXIT_CRITICAL();
```

On a Cortex-M, `taskENTER_CRITICAL()` masks every interrupt at or below
`configMAX_SYSCALL_INTERRUPT_PRIORITY` urgency, which also stops the tick, so no task switch can
happen. The Bluepill uses it to pass the wheel speeds from can to imu, so the IMU never reads half an
update. The Blackpill uses a small helper class, `IrqLock` (`src/irq_lock.h`), which masks all
interrupts for the lifetime of the object. Unlike `taskENTER_CRITICAL()` it also works before the
scheduler starts, and it nests. The Blackpill shares state this way instead of with mutexes: the
safety task publishes a `SafetyView`, the can task a `CanView`, the indicate task an `IndicatorView`,
and readers copy the struct with interrupts off for a few dozen CPU cycles.

Critical sections must be tiny: copy a struct, move an index. Everything in the system, including the
safety task and the tick, waits until it ends. Never call a FreeRTOS function that might block, never
print, never touch I2C or SPI inside one.

### Static and dynamic allocation

Every task needs a stack and a TCB, and every queue needs storage. FreeRTOS can get that memory two
ways.

Dynamic allocation takes it from a heap at run time: `xTaskCreate()`, `xQueueCreate()`. Easy to write,
but the memory might not be there. You find out at run time, maybe on the robot, maybe only when some
rare path creates one more queue.

Static allocation means you declare the memory yourself as ordinary global arrays, and pass it in:
`xTaskCreateStatic()`, `xQueueCreateStatic()`, `xSemaphoreCreateMutexStatic()`. The memory is reserved
at build time, so the linker adds it to the RAM total. If it doesn't fit, the build fails on your
laptop instead of on the robot.

Both boards use static allocation only. Their `STM32FreeRTOSConfig.h` sets
`configSUPPORT_STATIC_ALLOCATION 1` and `configSUPPORT_DYNAMIC_ALLOCATION 0`, so `xTaskCreate()` and
`xQueueCreate()` don't exist in our builds. Most online tutorials use them; translate them to the
`Static` versions. Static allocation also requires you to supply the idle task's memory through
`vApplicationGetIdleTaskMemory()`, which our `rtos.cpp` / `tasks.cpp` already does.

### The idle task

When `vTaskStartScheduler()` runs, FreeRTOS creates one task of its own, the idle task, at priority
0. It runs whenever every other task is blocked. It also cleans up after deleted tasks (we never
delete any).

You can hook code into it (`configUSE_IDLE_HOOK`), and the STM32duino library's default hook calls
your `loop()`. Our configuration turns the hook off. The idle task still needs a small stack, and
`tasks` shows it too.

If the idle task never runs, the CPU is 100% busy and some task is not blocking when it should.

### Hardware watchdog and the supervisor

The IWDG (independent watchdog) is a hardware timer inside the STM32 with its own oscillator. Once
started, it counts down and resets the whole MCU when it reaches zero, unless the firmware reloads it
("feeds" or "kicks" it) in time. Nothing can stop it except a reset. Its job is to recover from a
firmware hang.

Don't confuse it with the host watchdog in the safety logic, which trips the e-stop when the Pi stops
sending wheel commands for 500 ms. That one watches the Pi. The IWDG watches our own firmware.

In a super-loop, feeding the watchdog is easy: reload it once per pass, and if any function hangs, the
pass never ends and the watchdog bites. With tasks this breaks. If the safety task fed the watchdog,
a hung imu task would go unnoticed, because safety keeps running happily above it.

The fix is a supervisor task:

1. Every task calls `checkIn()` once per pass, which records the current tick as that task's last
   heartbeat.
2. The supervisor wakes on a fixed period (50 ms on the Blackpill, 100 ms on the Bluepill) and checks
   every task's heartbeat age (time since its last check-in) against that task's deadline.
3. If all are on time, it reloads the IWDG. If any is late, it notes which task in a backup register
   and stops reloading for good. On the Bluepill it also prints the task's name, and the IWDG resets
   the MCU within 1 s. On the Blackpill it doesn't wait for the IWDG: the late task might be the
   safety task, so it opens the relay, stops the lift motors and resets the MCU immediately.

The supervisor is the only code that reloads the IWDG.

```cpp
void supervisorTask(void *) {
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(50));
    bool allOnTime = true;
    for (int i = 0; i < TASK_COUNT; i++)
      if (xTaskGetTickCount() - lastCheckIn[i] > deadlineMs[i]) allOnTime = false;
    if (allOnTime && !tripped) IWatchdog.reload();
    else tripped = true;               // once a task has missed, never feed again
    // (the Blackpill calls failSafe() here instead of waiting for the IWDG)
  }
}
```

The supervisor has the highest priority so that a busy task can't starve it. If the supervisor itself
hangs, nobody reloads the IWDG, and it resets the MCU (after 250 ms on the Blackpill, 1 s on the
Bluepill).

## How our firmware uses these ideas

Each board follows the same plan: one task per job, each piece of hardware owned by exactly one task,
queues between tasks, static allocation, stack overflow checking, and a supervisor that feeds the
IWDG only while every task checks in. A `tasks` console command shows each task's state, priority,
stack high-water mark and heartbeat age.

The tables below are copied from the task tables in `Blackpill_CAN_Software/src/rtos.cpp` and
`Bluepill_IMU_Node/src/tasks.cpp`. If you change a number, change it there and in the README's
"Tasks" section ([Blackpill](Blackpill_CAN_Software/README.md#tasks),
[Bluepill](Bluepill_IMU_Node/README.md#tasks)); those are what count.

### Blackpill (BODY controller, STM32F411)

Highest priority first. Stacks are in words (4 bytes). The deadline is the longest the task may go
without checking in.

| Task | Priority | Period | Stack | Deadline | Owns and does |
|---|---|---|---|---|---|
| supervisor | 7 | 50 ms | 384 | (none) | Feeds the 250 ms IWDG only if every task checked in on time |
| safety | 6 | 2 ms | 512 | 20 ms | The e-stop logic and the relay: button, host watchdog, trips and releases. Never waits on anything slower |
| can | 5 | 1 ms | 512 | 100 ms | The only task that talks to the MCP2515 on SPI1. Receives frames and hands them out through queues; sends frames for the other tasks, e-stop frames first |
| lift | 4 | 1 ms | 512 | 50 ms | The two lift motors, encoders and limit switches, `LIFT_STATUS` |
| imu | 3 | 1 ms | 768 | 500 ms | The IMU on I2C3 and its frames. The task wakes every 1 ms; the driver (`Libraries/amr_imu/src/imu_hw.cpp`) keeps its own 5 ms sample schedule |
| indicate | 2 | 20 ms | 768 | 200 ms | Stack light, buzzer, on-board LED, and every NeoPixel call |
| console | 1 | 2 ms | 768 | 1 s | The USB serial console |

The imu deadline is long because looking for a missing sensor waits about 100 ms. The can deadline
covers the MCP2515's start-up and mode changes (5 to 10 ms each).

How data moves on the Blackpill (queue names and depths from `src/main.cpp`):

```mermaid
flowchart LR
    MCP[("MCP2515<br/>on SPI1")]
    RELAY[("Relay and<br/>e-stop button")]
    USB[("USB serial")]
    IWDG[("IWDG<br/>250 ms")]

    SUP["supervisor<br/>50 ms"]
    SAF["safety<br/>2 ms"]
    CAN["can<br/>1 ms"]
    LIFT["lift<br/>1 ms"]
    IMU["imu<br/>1 ms"]
    IND["indicate<br/>20 ms"]
    CON["console<br/>2 ms"]

    MCP <--> CAN
    SAF <--> RELAY
    CON <--> USB

    CAN -->|"safetyQ (16): ESTOP, HB_CMD,<br/>motion, hoverboard status"| SAF
    CON -->|"safetyQ: estop, release"| SAF
    SAF -->|"estopQ (4): sent first"| CAN

    CAN -->|"liftQ (4): LIFT_CMD"| LIFT
    CAN -->|"imuQ (4): IMU_CMD"| IMU
    CAN -->|"lightsQ (32): every frame<br/>received or sent"| IND
    CAN -->|"frame queue (32): trace"| CON

    LIFT -->|"txQ (16): LIFT_STATUS"| CAN
    IMU -->|"txQ: IMU frames"| CAN
    CON -->|"txQ: test frames"| CAN

    SAF -.->|"SafetyView snapshot<br/>(interrupts off briefly)"| LIFT
    SAF -.-> IMU
    SAF -.-> IND
    SAF -.-> CAN

    SUP -->|"reload only if all on time"| IWDG
```

Some points the diagram shows:

- The can task sends in a fixed order each pass: `estopQ` first, then `SAFETY_STATUS`, then `txQ`.
  An e-stop broadcast never waits behind lift or IMU traffic.
- There are no mutexes. The safety task reaches the outside world only through queues it never waits
  on, and its state goes out as a `SafetyView` snapshot that the others copy with interrupts off for
  a few dozen cycles. The can task (`CanView`) and indicate task (`IndicatorView`) publish their state
  the same way. The lift reads the safety snapshot to stop its motors when the e-stop is active.
- The console never touches another task's hardware. The commands `can`, `send`, `selftest`,
  `canscan`, `lift`, `imu`, `lights` and `lamptest` run inside the task that owns the hardware, as a
  "job", and the console waits on a task notification for the result. `estop` and `release` are
  messages to the safety task.
- Every task prints into a 2 KB ring buffer that the console task writes to USB. Printing never
  blocks; a full buffer drops the text and counts it in `stats`.
- Every task checks in with the supervisor once per pass (not drawn, to keep the picture readable).

### Bluepill (IMU node, STM32F103)

Highest priority first. Stacks in bytes here, as the Bluepill README and its `tasks` command show them.

| Task | Priority | Period | Stack | Deadline | Owns and does |
|---|---|---|---|---|---|
| supervisor | 5 | 100 ms | 1 KB | 300 ms | Feeds the 1 s IWDG only if every task checked in on time |
| can | 4 | 1 ms | 1.5 KB | 100 ms | The built-in CAN controller (bxCAN): receive, dispatch, IMU frames out, bus state events |
| imu | 3 | 1 ms | 2 KB | 500 ms | The MPU9250 on I2C1 and its INT pin, the orientation filter |
| indicate | 2 | 20 ms | 1.5 KB | 200 ms | The LED and, in the build with lights, every NeoPixel call |
| console | 1 | 5 ms | 2 KB | 1 s | USART1 commands |

```mermaid
flowchart LR
    BX[("bxCAN")]
    MPU[("MPU9250<br/>on I2C1")]
    UART[("USART1<br/>PA9 / PA10")]
    IWDG[("IWDG<br/>1 s")]

    SUP["supervisor<br/>100 ms"]
    CAN["can<br/>1 ms"]
    IMU["imu<br/>1 ms"]
    IND["indicate<br/>20 ms"]
    CON["console<br/>5 ms"]

    BX <--> CAN
    MPU <--> IMU
    UART <--> CON

    CAN -->|"IMU_CMD queue (2)"| IMU
    IMU -->|"IMU frame queue (8)"| CAN
    CAN -->|"lights queue (16): frames,<br/>lights builds only"| IND
    CAN -.->|"WheelGate: wheel speeds<br/>(critical section)"| IMU

    CON -->|"imu command,<br/>reply buffer"| IMU
    CON -->|"lights command,<br/>reply buffer"| IND
    IMU -.->|"console lines<br/>(output mutex)"| CON
    CAN -.-> CON

    SUP -->|"reload only if all on time"| IWDG
```

The can task peeks at the IMU frame queue, sends the frame, and removes it only once a transmit
mailbox has accepted it, up to three frames per pass. A busy bus never loses a frame silently: the
queue fills up and the drop counter shows it. Console output from every task goes through one mutex;
the other tasks wait at most 2 ms for it (0 for frame trace lines) and drop the line if it can't go.
The `imu` and `lights` commands are served by the task that owns that state, which writes the answer
into a reply buffer for the console to print.

## What changed in this project

Both STM32 boards used to run one super-loop. They now run FreeRTOS with the tasks described above.
The hoverboard motor board did not change and stays a super-loop.

### On both boards

The build is pinned. `platformio.ini` asks for `platform = ststm32@12.1.1`, the same version as on
the laptop. CI used to pick up a newer platform, and that drift once broke a build. FreeRTOS comes
from `stm32duino/STM32duino FreeRTOS@10.3.3`, which contains FreeRTOS kernel 10.3.1. We need 10.3.3
rather than 10.3.2 because it lets us supply our own stack overflow hook instead of the library's.

Every task, queue and mutex is allocated statically; dynamic allocation is switched off in
`STM32FreeRTOSConfig.h`. Stack overflow checking uses method 2. `yield()` is replaced, so an Arduino
`delay()` called from a task with interrupts enabled sleeps with `vTaskDelay(1)` instead of spinning
(it still busy-waits before the scheduler starts, in an interrupt, or with interrupts masked).

The supervisor task is the only code that reloads the IWDG. There is a new `tasks` console command,
and after a reset caused by the firmware (a missed deadline, a stack overflow, an assert, and on the
Blackpill a hard fault) the start-up banner prints the reason.

### Blackpill

What behaves differently:

- An ESTOP frame now reaches the relay within about 3 ms instead of in the same loop pass: up to
  1 ms until the can task reads it, then a queue, then up to 2 ms until the safety task runs. In
  exchange, nothing else on the board can delay that path.
- The relay stays open through the whole of `setup()`. The safety task closes it on its first cycle,
  which only happens after the watchdog and the scheduler are running.
- A missed deadline, a failed `configASSERT`, a stack overflow and a hard fault (a CPU fault such as
  a bad pointer) all go through one function, `failSafe()`. It turns interrupts off, opens the relay,
  sets the lift PWM to 0, stores the reason in the RTC backup register BKP1R and resets the MCU. The
  next start prints the reason, for example "Last reset: task imu missed its watchdog check-in" or
  "Last reset: hard fault (CFSR 0x0400)". (CFSR is the Cortex-M fault status register; its bits say
  what kind of fault it was.)
- The hard fault handler is installed by copying the vector table (the table of interrupt handler
  addresses) into RAM and replacing one entry. The library's own handler can't be overridden at link
  time, and it would have blinked an LED forever with the relay left as it was until the IWDG fired.
- A hung supervisor is caught by the IWDG itself, 250 ms later.
- `canscan` now runs inside the can task, so the button and the relay keep working while it runs. It
  is refused unless the e-stop is latched, because it spends about 8 s listening at other bitrates
  and would miss ESTOP frames.
- The TEC, REC and EFLG values (the MCP2515's error counters and flags) shown on the console can be up
  to 100 ms old, because the console reads them from the can task's snapshot instead of from SPI.
- `stats` also counts queue drops.
- The lift and the imu tasks run every 1 ms; the stack light and NeoPixels update every 20 ms.
- USB: the Arduino core's USB serial driver calls `malloc()` inside its interrupt when a PC opens the
  port. Without a fix, that would reset the board on every USB connection. `MALLOCS_INSIDE_ISRs` in
  the config and `-D USBD_IRQ_PRIO=6` in `platformio.ini` handle it (see
  [Interrupt rules](#interrupt-rules)).

Sizes: 103.9 KB of 512 KB flash, 39 KB of 128 KB RAM. About 17 KB of that RAM is task stacks and about
9 KB is task control blocks, most of which is newlib reentrancy data. Newlib is the C library;
"reentrancy" here means each task gets its own copy of its internal state (`errno`, the state behind
`strtok`, and so on), so `snprintf` and `strtod` are safe to call from several tasks.

### Bluepill

- FreeRTOS costs about 5.5 KB of flash. With it, the build with the NeoPixel lights no longer fits in
  64 KB. `LIGHTS_ENABLED` now defaults to 0 on this board (the Blackpill still drives the lights), and
  a new environment, `bluepill_128k`, turns them on for chips that really have 128 KB of flash. The
  F103C8's flash size register always says 64 KB, so the only test is to flash that build and see
  whether the verify step passes (Bluepill README, "Flash size").
- Newlib reentrancy is off to save RAM (about 1 KB per task). The console uses `strtok_r`, the version
  that keeps its state in a variable you pass in, instead of `strtok`.
- A missed deadline: the supervisor prints the task's name, stops reloading, notes the task in the
  backup registers, and the IWDG resets the node within 1 s. The banner then says, for example,
  "Last reset: MCU watchdog: task 'imu' stopped checking in".
- A stack overflow or a failed assert notes the reason and resets the node at once.
- A hard fault blinks the PC13 LED until the IWDG resets the node. That is acceptable here, because
  this node has no safety function.

Sizes:

| Environment | Flash | RAM (static) |
|---|---|---|
| `bluepill` | 56.4 KB of 64 KB | 13.2 KB of 20 KB |
| `bluepill_128k` | 69.4 KB of 128 KB | 15.5 KB of 20 KB |

### Not yet checked on hardware

All of this has been built and reviewed, but not run on the robot. Still to check: task timing and
stack margins (read `tasks` after a full workout), that a USB connection no longer resets the
Blackpill, each fail-safe path, the IMU frame rate, the reset-reason messages, and the
`bluepill_128k` upload.

## Operating it

### Building

Run these from inside the board's folder (`Blackpill_CAN_Software/` or `Bluepill_IMU_Node/`), or use
the PlatformIO buttons in VS Code with that folder open:

```bash
pio run -e blackpill        # in Blackpill_CAN_Software/
pio run -e bluepill         # in Bluepill_IMU_Node/
```

On Windows, if `pio` is not on the PATH, it is `%USERPROFILE%\.platformio\penv\Scripts\pio.exe`.

At the end, PlatformIO prints RAM and flash use. Because every stack and queue is static, the RAM
figure includes all of them. If it fits, it fits; there is no heap that can run out later.

### Flashing

With an ST-Link on the SWD header (SWDIO, SWCLK, GND, 3V3):

```bash
pio run -e blackpill -t upload          # Blackpill over SWD
pio run -e bluepill -t upload           # Bluepill over SWD
pio run -e bluepill_clone -t upload     # Bluepill with a CS32F103 / CKS32F103 clone chip
pio run -e bluepill_128k -t upload      # Bluepill with the NeoPixel lights (needs a 128 KB chip, see its README)
```

The Blackpill can also be flashed over USB with the STM32 bootloader (DFU). Put it in DFU mode
(hold BOOT0, tap NRST, release BOOT0, or type `dfu` in the console), then:

```bash
pio run -e blackpill_dfu -t upload
```

On Windows the bootloader needs the WinUSB driver once (Zadig). `Blackpill Tool.bat` does all of this
with buttons; see the Blackpill README.

The relay driver has a pull-down, so the relay stays open (hoverboard power off) while the Blackpill
is being flashed or held in reset.

### Opening the console

The Blackpill console is USB (CDC serial) on the board's USB-C port. Open any serial terminal on that
port; the baud rate doesn't matter. `pio device monitor` works, and so does the terminal in
`Blackpill Tool.bat`.

The Bluepill console is on USART1: PA9 is TX, PA10 is RX. Connect a USB-serial adapter (its RX to
PA9, its TX to PA10, GND to GND) and open it at 115200 baud, 8N1. The Bluepill has no USB console
because on the F103, USB and CAN share one block of memory and cannot run together.

Type `help` for the command list.

### Reading the `tasks` output

`tasks` prints one line per task plus the idle task. The two boards lay it out a little differently.
The numbers below are made up for illustration; only the layout comes from the code.

On the Blackpill (`rtos::printTasks()` in `src/rtos.cpp`):

```
task        prio  state      stack  free  check-in  limit  worst  missed
supervisor     7  blocked      384   250     12 ms      0      0  no
safety         6  blocked      512   350      1 ms     20      3  no
can            5  blocked      512   300      0 ms    100      6  no
lift           4  blocked      512   330      0 ms     50      2  no
imu            3  blocked      768   410      1 ms    500     40  no
indicate       2  blocked      768   520      8 ms    200     21  no
console        1  running      768   400      0 ms   1000     62  no
idle           0  ready        128    90
stack and free in words; worst = longest gap between check-ins the supervisor saw (it looks every 50 ms)
```

| Column | Meaning |
|---|---|
| task | The task's name |
| prio | Its FreeRTOS priority. Higher number, more important |
| state | Running, ready, blocked or suspended at the moment the line was printed. The console is the one running, because it is printing. Most others should be blocked |
| stack | The stack size, in words (4 bytes each) |
| free | The high-water mark: the least free stack this task has ever had since start-up, in words |
| check-in | Heartbeat age: how long since the task last checked in |
| limit | The deadline in ms: how long the supervisor lets it go without a check-in. The supervisor's own is 0 because nobody watches it except the IWDG |
| worst | The longest gap between check-ins the supervisor has seen, in ms |
| missed | Whether this task has missed its deadline (in practice always "no", because a miss resets the board) |

On the Bluepill (`tasks::print()` in `src/tasks.cpp`):

```
task        state    prio  stack free      period  check-in  worst  deadline  late
supervisor  blocked     5   700 of 1024 B   100 ms      12 ms   100 ms   300 ms  0
can         blocked     4   900 of 1536 B     1 ms       0 ms     6 ms   100 ms  0
imu         blocked     3  1100 of 2048 B     1 ms       1 ms   112 ms   500 ms  0
indicate    blocked     2   950 of 1536 B    20 ms       8 ms    21 ms   200 ms  0
console     running     1  1200 of 2048 B     5 ms       0 ms    30 ms  1000 ms  0
IDLE        ready       0   250 of  384 B
Watchdog (1000 ms): reloaded, every task on time
Lost between tasks: console lines 0, frames for the lights 0, IMU_CMD frames 0
```

The ideas are the same, with three differences. Stack figures are in bytes, shown as "free of
total". There is a period column. And "late" counts the supervisor passes that found the task past
its deadline. The last two lines say whether the IWDG is still being reloaded and how many console
lines and queued frames were dropped because a queue or the output was full.

A healthy high-water mark is well above zero. As a rule of thumb, keep at least a quarter of the
stack, and never less than about 64 words, free. A task with 10 words free is one unusual code path
away from an overflow. The number only ever goes down, and it only reflects code paths that have
actually run, so read it after you have exercised the board: run `selftest`, long commands, unplug
and replug the IMU, trip and release the e-stop. A task with most of its stack still free after all
that can be trimmed to give RAM back.

A healthy heartbeat age is small and stays small: about one period for each task (a few
milliseconds for the 1 ms and 2 ms tasks, up to about 20 ms for indicate). The supervisor's own age
can be up to its period. Run `tasks` a few times. If one task's check-in age keeps growing between
runs, that task is stuck: blocked on something that never comes, spinning in a loop, or starved by a
task above it. When the age passes the limit, the board resets (next section). If several tasks
are late and they are all below a certain priority, look at the least important task that is still
on time: it is probably the one hogging the CPU.

A large worst gap that stays under the limit is not an error. The imu task, for example, legitimately
pauses for about 100 ms while it looks for a missing sensor, which is why its limit is generous.

### When something hangs

Say the imu task gets stuck inside an I2C read that never finishes. The other tasks keep running
normally, so the e-stop logic, CAN and the lift are unaffected at first. What happens next depends on
the board.

On the Blackpill:

1. The imu task stops checking in.
2. At the first supervisor pass after its heartbeat age passes its limit (500 ms), the supervisor
   calls `failSafe()`. That turns interrupts off, opens the relay (the hoverboard loses power), sets
   the lift PWM to 0, stores the reason in the RTC backup register BKP1R and resets the MCU straight
   away. It does not wait for the IWDG, because the late task could have been the safety task.
3. During and after the reset the relay output is not driven, and the pull-down on the relay driver
   keeps the relay open. It stays open through `setup()`; the safety task closes it again on its
   first cycle, once the watchdog and the scheduler are running, if the e-stop logic allows it.
4. The start-up banner prints the reason, for example
   "Last reset: task imu missed its watchdog check-in".

A stack overflow, a failed `configASSERT` or a hard fault takes the same `failSafe()` path, with
"Last reset: stack overflow in task console", "Last reset: FreeRTOS assert (...)" or
"Last reset: hard fault (CFSR 0x....)". If the supervisor itself hangs, nobody reloads the IWDG and it
resets the MCU after 250 ms; the console then says "Restarted by the MCU watchdog" with no task named. The worst time
from a task hang to the relay opening is the task's limit plus one supervisor period (50 ms).

On the Bluepill:

1. The imu task stops checking in.
2. When its heartbeat age passes its limit, the supervisor prints "Watchdog: task 'imu' has not
   checked in for ... ms", notes the task in the backup registers and stops reloading the IWDG for good.
3. The IWDG resets the node within 1 s.
4. The banner prints "Last reset: MCU watchdog: task 'imu' stopped checking in".

A stack overflow or a failed assert notes the reason and resets at once. A hard fault blinks the PC13
LED until the IWDG resets the node, and the banner shows only a watchdog reset. The worst time from
a hang to the reset is the task's limit, plus up to one supervisor period (100 ms), plus the IWDG
timeout (1 s).

The backup registers survive a reset but not a power cycle. If you switch the robot off and on, the
reason is gone, so read the console before you power-cycle.

## Troubleshooting

| Symptom | Likely cause | What to do |
|---|---|---|
| Banner says "stack overflow in task X" | Task X's stack is too small for some code path: a big local array, `snprintf` with floats, a deeper call chain than before | Raise that task's stack size in the task table (`src/rtos.cpp` or `src/tasks.cpp`) by a few hundred words, rebuild, exercise the board, then check its `free` column. Move big buffers out of functions into `static` storage |
| Banner says task X "missed its watchdog check-in" (Blackpill) or "stopped checking in" (Bluepill) | Task X blocked forever (a queue receive or mutex take with `portMAX_DELAY`, a driver waiting on hardware that never answers), forgot to call `checkIn()` on some path, or a task above it never blocks and starves it | Run `tasks` right after start-up and watch X's check-in age. Unplug the device X owns and see if it changes anything. Look for loops in X without a timeout. If tasks below a certain priority are all late, find the task above them that never sleeps |
| The board resets over and over with the same reason | The failure happens on every start: a missing sensor whose start-up wait is longer than the task's limit, a limit set too tight for start-up, or a crash early in a task | Read the reason in the banner. Disconnect the suspect device and see if the loop stops. Temporarily raise that task's limit to confirm. Use the ST-Link debugger to stop inside the task |
| Banner says "FreeRTOS assert" with a line number | A FreeRTOS function was misused: a blocking call from an interrupt, a non-`FromISR` function in an ISR, an ISR priority too urgent for FreeRTOS, a null queue handle (queue used before it was created) | Search the FreeRTOS source for `configASSERT` near that line to see what it checks. Check any ISR you added against [Interrupt rules](#interrupt-rules). Make sure queues are created in `setup()` before the tasks start |
| Blackpill banner says "hard fault (CFSR 0x....)" | A CPU fault: a null or wild pointer, a misaligned access, a stack that overflowed far past its end, a jump to a bad address | Look up the CFSR bits in the Cortex-M4 programming manual (or ST's PM0214) to see the kind of fault. Reproduce it with the ST-Link debugger attached and look at the call stack. On the Bluepill a hard fault blinks PC13 until the IWDG resets it, and the banner only shows a watchdog reset |
| Blackpill resets every time a PC opens its USB port | The USB serial driver's `malloc()` inside its interrupt is hitting the FreeRTOS `malloc` lock's assert. This is the problem the port fixed | Check that `MALLOCS_INSIDE_ISRs` is still defined in `include/STM32FreeRTOSConfig.h` and `-D USBD_IRQ_PRIO=6` is still in `platformio.ini` |
| Console stops answering, but CAN frames still flow | The console is the lowest priority, so it is the first to starve if a task above it stops blocking. Or the console is waiting for a job it handed to another task. Or the problem is on the PC side: another program holds the COM port, the port changed after a reset, wrong wiring or baud on the Bluepill adapter | Close and reopen the terminal, check the port. On the Bluepill, check TX/RX are crossed and the baud is 115200. If the console really is stuck, it has a 1 s limit, so the board resets within a few seconds and the banner names the task that caused it. If it does not reset, the console task is still checking in, so look at the PC side and the cable. On the Blackpill, output that can't go out is dropped from the 2 KB buffer (counted in `stats`), so a slow terminal loses text rather than stalling the board |
| Link error "region `RAM' overflowed by N bytes" | Static stacks, queues and buffers no longer fit in RAM (20 KB on the Bluepill, 128 KB on the Blackpill) | Read the `tasks` output from the last working build. Shrink the stacks with the most free words first, keeping a margin. Shorten queues. Check `SERIAL_TX_BUFFER_SIZE` and the lights buffers |
| Frames or commands get dropped; drop counters in `tasks` or `stats` grow | A queue is full: the receiving task is slower than the sender, the receiver is starved or stuck, or a burst is longer than the queue | Check the receiving task's check-in age first. If it is healthy, make the queue deeper or lower the sender's rate. On a bus-off, the can task deliberately empties its transmit queue; that is expected and the counters will show it |

## Adding a new task

Say you want bumpers on the robot, so it stops when it touches something. Here is how you would add
that to the Blackpill. The names below match the code at the time of writing; check them when you do
it.

1. Decide whether you need a task at all. Simple bumper switches are a few GPIO reads that never wait.
   The safety task already runs every 2 ms and owns the e-stop, so the simplest design is to read the
   switches in the safety task. A new task earns its place when the job waits or takes time, for
   example a bumper board that you read over I2C, or a time-of-flight distance sensor. The rest of
   this list assumes that case.

2. Decide what the task owns. Say it owns the bumper board's I2C bus. No other task may touch that
   bus. If the board shares a bus with the IMU (I2C3), let the imu task do the reads and pass the
   result on, rather than adding the Blackpill's first mutex.

3. Choose a period. Ask how fast the robot moves and how far it may travel before it reacts. At
   0.5 m/s, a 10 ms period means at most 5 mm of travel between reads. Use `rtos::sleepUntilNext()`
   (a wrapper around `vTaskDelayUntil`) so the period does not drift.

4. Choose a priority. More urgent than lights and console, less urgent than safety and can, because
   safety must still react within 2 ms and can must keep the bus serviced. Between lift and imu is a
   reasonable spot. The Blackpill allows 8 priority levels (`configMAX_PRIORITIES` in
   `include/STM32FreeRTOSConfig.h`, 0 to 7) and the firmware uses all of them, so either raise that number and
   renumber, or give the new task the same priority as an existing one (they will then take turns).

5. Add it to the task table in `src/rtos.h` and `src/rtos.cpp`: a new entry in the `Task` enum before
   `TASK_COUNT`, and a new row with its name, priority, stack size and deadline. Keep the name short:
   FreeRTOS stores at most `configMAX_TASK_NAME_LEN - 1` characters (9 here; the `tasks` command
   prints the full name from the table). Add a static stack array for it and add it to the `STACKS`
   list, as the other tasks are.

6. Choose a stack size. Start generous (768 words is what the I2C-heavy imu task gets),
   then trim it later from the `tasks` output.

7. Write the task:

   ```cpp
   void bumperTask(void *) {
     TickType_t last = xTaskGetTickCount();
     for (;;) {
       rtos::sleepUntilNext(last, 10);       // every 10 ms, resyncs after an overrun
       rtos::checkIn(rtos::BUMPER);           // heartbeat for the supervisor, once per pass
       uint8_t hit = 0;
       if (readBumperBoard(hit) && hit) {
         app::SafetyMsg m = makeBumperMsg(hit);
         if (!safetyQ_.send(m)) app::stats.queueDrops++;   // never wait on safety's queue
       }
     }
   }
   ```

   Make sure the I2C read has a timeout. If the read can hang, the task stops checking in and the
   supervisor resets the board, which is the right outcome, but a timeout and an error flag are better.

8. Connect it with queues. To trip the e-stop, add a new message type to `app::SafetyIn` and handle
   it in the safety task's `applySafety()`; send it through `safetyQ`. To tell the Pi, put a CAN frame
   in `txQ` and the can task will send it. The bumper task must never call the MCP2515 driver or touch
   the relay itself.

9. Set the deadline. It is the longest gap between two check-ins that is still normal. For a 10 ms
   task with an I2C read that can take a few milliseconds, 50 ms is reasonable. If the sensor's start-up
   includes a long wait, the deadline has to cover that too.

10. Check the watchdog chain. The supervisor loops over the task table, so it watches the new task
    automatically. On the Blackpill a miss goes straight to `failSafe()`, so the worst time from a
    hang to the relay opening and the reset is the deadline plus one supervisor period (50 ms). Make
    sure that is acceptable, and remember that a bumper fault now opens the relay and resets the
    whole board.

11. Create the task in `setup()` with `rtos::create(rtos::BUMPER, bumperTask)`, next to the other
    `rtos::create()` calls, after the queues it uses have been created (`safetyQ_.create()` and so
    on) and before `rtos::start()`.

12. Build and check RAM. The new stack shows up in the RAM total right away.

13. Test on the bench. Run `tasks`: the new task should be blocked most of the time, with a small
    check-in age and plenty of free stack. Unplug the bumper board and see that the robot behaves
    the way you decided it should (reports an error, or trips the e-stop), without a watchdog reset
    unless you meant one.

14. Update the "Tasks" section of the README and the diagram in this guide.

## Glossary

| Term | Meaning |
|---|---|
| Blocked | Task state: waiting for time to pass or for data, using no CPU |
| bxCAN | The CAN controller built into the STM32F103 |
| Context switch | Saving one task's registers and loading another's, so a different task runs |
| Critical section | A short piece of code during which interrupts (and so task switches) are masked |
| Deadline (check-in limit) | The longest a task may go without checking in before the supervisor stops feeding the IWDG |
| DFU | Device Firmware Upgrade, the STM32 bootloader's USB flashing mode |
| FreeRTOS | A small open-source real-time kernel: tasks, queues, mutexes, semaphores, notifications |
| `FromISR` function | A FreeRTOS function that is safe to call from an interrupt, such as `xQueueSendFromISR` |
| Heartbeat, check-in | A task recording "I am alive" once per pass, by calling `checkIn()` |
| Heartbeat age | Time since a task last checked in |
| High-water mark | The least free stack a task has had since it started, in words |
| Host watchdog | The safety logic's timer that trips the e-stop when the Pi stops sending wheel commands for 500 ms |
| Idle task | The task FreeRTOS creates at priority 0, which runs when nothing else can |
| ISR | Interrupt service routine, the function the hardware calls when an interrupt fires |
| IWDG | Independent watchdog, a hardware timer that resets the MCU unless the firmware reloads it in time |
| Jitter | Variation in when something happens, for example a 1 ms task that sometimes runs after 0.8 ms and sometimes after 3 ms |
| Mutex | A lock that only one task can hold at a time, with priority inheritance |
| NVIC | The Cortex-M interrupt controller. Lower number means more urgent |
| Preemption | The scheduler stopping a running task to run a more important one that became ready |
| Priority | A task's importance. In FreeRTOS, a higher number is more important |
| Priority inheritance | A mutex holder temporarily getting the priority of the most important task waiting for it |
| Priority inversion | A high-priority task waiting for a low-priority one, while a medium one runs |
| Queue | A fixed-size FIFO that copies items from one task to another safely |
| Ready | Task state: able to run, waiting for the CPU |
| RTOS | Real-time operating system: a scheduler with a predictable worst case |
| Running | Task state: on the CPU now |
| Scheduler | The part of the RTOS that decides which task runs |
| Semaphore | A signal between tasks or from an ISR. Binary (a flag) or counting |
| Stack | A task's private memory for local variables, return addresses and saved registers |
| Stack overflow | A task using more stack than it was given and writing over other memory |
| Starvation | A task never getting CPU time because a more important task never blocks |
| Static allocation | Memory for tasks and queues reserved at build time as global arrays |
| Dynamic allocation | Memory for tasks and queues taken from a heap at run time |
| Super-loop | Firmware that calls every job in turn from one endless `loop()` |
| Supervisor | Our highest-priority task, which feeds the IWDG only while every task checks in on time |
| Suspended | Task state: set aside with `vTaskSuspend()` until resumed |
| Task | A function that runs forever with its own stack and priority, scheduled by the RTOS |
| Task notification | A 32-bit value built into every task, used as a light way to wake that task |
| TCB | Task control block, the kernel's record of a task |
| Tick | The RTOS timer interrupt, 1 ms on our boards; all FreeRTOS times are counted in ticks |
| Time slicing | Tasks of equal priority taking turns, one tick each |
| Word | 4 bytes on these chips. FreeRTOS stack sizes are in words |
| Zephyr | A larger RTOS platform from the Linux Foundation, with its own build system and drivers |

/*
 * Shared application objects and the paths between the tasks (main.cpp, tasks in rtos.h).
 *
 * Ownership: each object below is used by one task only. Other tasks read the published views
 * (copied under a short interrupt lock, never a mutex) or post to the owner's queue.
 */
#pragma once

#include <stddef.h>

#include "MCP2515.h"
#include "indicator.h"
#include "safety.h"

struct Stats {
    uint32_t rx = 0, tx = 0, txFail = 0, rxOverflow = 0, busOff = 0, canInitFail = 0, consoleDrops = 0;
    uint32_t queueDrops = 0;   // a frame or command did not fit into a task's queue
};

namespace app {
extern MCP2515 can;            // can task only (and console jobs that run in it)
extern Indicator indicator;    // indicate task only
extern Stats stats;

// ---------------------------------------------------------------- published state
struct SafetyView {
    bool active, relayClosed, buttonPressed, hostArmed, motionFresh, hbStatusFresh, hbEstop;
    bool wheelsStill;          // motion frames fresh and both wheels at 0 rpm (IMU bias tracking)
    uint8_t cause, status0;    // status0: SAFETY_STATUS byte 0
    int16_t rpmLeft, rpmRight;
    uint32_t hostAge;          // ms since the last HB_CMD, UINT32_MAX if none yet
    uint32_t changes;          // counts Safety::takeChanged(): a new SAFETY_STATUS is due
};
struct CanView {
    bool ready;
    uint8_t eflg, tec, rec;    // read by the health check every 100 ms
};
struct IndicatorView {
    bool hostFresh;
    uint8_t mode, buzzer;
};

SafetyView safetyView();
CanView canView();
IndicatorView indicatorView();
inline bool canReady() { return canView().ready; }

// ---------------------------------------------------------------- safety task inputs
enum class SafetyIn : uint8_t { ESTOP_FRAME, HOST_COMMAND, MOTION, HB_STATUS, CONSOLE_TRIP, CONSOLE_RELEASE };
struct SafetyMsg {
    SafetyIn type;
    bool flag;
    int16_t a, b;
};
bool postSafety(const SafetyMsg &m, uint32_t waitMs = 0);   // false if the queue stayed full

// Console requests (CONSOLE_TRIP / CONSOLE_RELEASE): the safety task answers the console task with a
// task notification: RESULT_DONE, plus RESULT_OK (released) and RESULT_SENT (ESTOP=0 queued).
constexpr uint32_t RESULT_DONE = 0x100, RESULT_OK = 0x01, RESULT_SENT = 0x02;

// ---------------------------------------------------------------- CAN transmit
// Any task: queue a frame for the can task (after the safety frames). False if CAN is not ready or the
// queue is full.
bool queueFrame(const CanFrame &f);
// can task only: straight to the MCP2515.
bool sendFrame(const CanFrame &f);
bool sendEstop(bool latch);
bool canSelfTest(char *msg, size_t n);   // MCP2515 loopback test; msg receives the result text

// ---------------------------------------------------------------- console jobs
// A console command that needs hardware owned by another task runs in that task: the console task
// posts it and waits (draining its output) until the owner has run it on its next cycle.
enum class Owner : uint8_t { NONE, CAN, LIFT, IMU, INDICATE };
using JobFn = void (*)(char **argv, int argc, uint32_t now);
void runJob(Owner owner, JobFn fn, char **argv, int argc);   // console task only
void serviceJobs(Owner owner);                                // each owner, once per cycle
void lampTest(uint32_t now);                                  // indicate task only
}  // namespace app

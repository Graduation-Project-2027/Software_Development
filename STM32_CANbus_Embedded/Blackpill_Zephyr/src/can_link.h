/*
 * The MCP2515 through Zephyr's CAN API (driver "microchip,mcp2515", devicetree chosen zephyr,canbus).
 * Replaces the hand-written MCP2515 driver of the FreeRTOS build. Differences that matter:
 *  - the driver is interrupt driven: the MCP2515 INT pin must be wired (PB0);
 *  - bus-off recovery is automatic (as before, the chip does it), error counters come from can_get_state();
 *  - a missing, unplugged or reset chip is found by reading its registers here: the driver does not check.
 *
 * Only the can thread calls these, except where noted.
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

struct CanFrame {
    uint32_t id = 0;
    uint8_t len = 0;
    bool ext = false;
    bool rtr = false;
    uint8_t data[8] = {0};
};

namespace canLink {

enum class Mode : uint8_t { NORMAL, LOOPBACK, LISTEN_ONLY };
enum class State : uint8_t { STOPPED, ACTIVE, WARNING, PASSIVE, BUS_OFF };

struct Timing {
    uint16_t prescaler;
    uint8_t tq, prop, ps1, ps2, sjw;
    uint16_t samplePermille;
};

enum class Result : uint8_t { OK, NOT_READY, NO_RESPONSE, BAD_BITRATE, START_FAILED };

// Resets the chip and starts it at `bitrate` in `mode`. Frames already queued are dropped. Takes about
// 6 ms, at most about 30 ms (the bus held dominant).
Result begin(uint32_t bitrate, Mode mode = Mode::NORMAL);
bool deviceReady();
bool responding();           // the chip still has the settings and mode of the last begin()
bool transmitStuck(State st);   // a frame should have left long ago: restart with begin(). st: from state()
// Bit timing the driver would use for `bitrate`; false if it is not reachable with the crystal.
bool timingFor(uint32_t bitrate, Timing &t);
const Timing &timing();      // of the last successful begin()
uint32_t crystalHz();        // from the devicetree (osc-freq)

bool send(const CanFrame &f);   // false: the previous frame has not left yet (retry), or not started
bool receive(CanFrame &f);      // false: nothing received
State state(uint8_t &tec, uint8_t &rec);
uint32_t takeTxErrors();        // transmissions that failed since the last call (any thread)
uint32_t takeRxLost();          // received frames lost since the last call (chip buffers or queue full)
const char *stateName(State s);

}  // namespace canLink

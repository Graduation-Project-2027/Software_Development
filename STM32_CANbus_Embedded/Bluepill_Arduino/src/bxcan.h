/*
 * The F103's built-in CAN controller (bxCAN), register level, on PB8 (RX) and PB9 (TX). Polled: the
 * receive interrupt is shared with USB on this chip, and a FIFO of three frames is plenty for the few
 * frames this node listens to.
 *
 * Automatic bus-off recovery is on. When nobody acknowledges our frames (alone on the bus, wrong
 * bitrate, CAN_H and CAN_L swapped), the three transmit mailboxes fill up and stay full; after
 * CAN_TX_STUCK_MS they are emptied so fresh samples go out as soon as the bus works again.
 */
#pragma once

#include <stdint.h>

#include "node_logic.h"

namespace bxcan {

struct Frame {
    uint16_t id = 0;
    uint8_t len = 0;
    uint8_t data[8] = {0};
};

enum class Result : uint8_t { OK, BAD_BITRATE, INIT_TIMEOUT, LEAVE_TIMEOUT };

struct Status {
    uint8_t tec = 0, rec = 0;      // transmit and receive error counters
    bool warning = false;          // a counter at 96 or more
    bool passive = false;          // a counter at 128 or more: our frames are not being acknowledged
    bool busOff = false;           // TEC over 255: off the bus until 128 x 11 recessive bits are seen
    uint8_t lastError = 0;         // 0 none, 1 stuff, 2 form, 3 ack, 4 bit recessive, 5 bit dominant, 6 crc
};

struct Stats {
    uint32_t tx = 0, rx = 0;       // frames handed to the controller / received
    uint32_t aborted = 0;          // frames dropped from stuck mailboxes
    uint32_t rxOverruns = 0;       // the receive FIFO was full and a frame was lost
};

// acceptIds: the standard IDs to receive (up to 8); everything else is filtered out in hardware.
Result begin(uint32_t bitrate, const uint16_t *acceptIds, uint8_t count);
bool started();
const node::BitTiming &timing();
uint32_t pclkHz();
bool send(const Frame &f, uint32_t nowMs);
bool receive(Frame &f);
Status status();
const Stats &stats();
const char *resultText(Result r);
const char *errorName(uint8_t lastError);

}  // namespace bxcan

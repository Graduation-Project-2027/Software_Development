#include "can_link.h"

#include <string.h>
#include <zephyr/drivers/can.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/kernel.h>

namespace canLink {
namespace {

const struct device *const dev_ = DEVICE_DT_GET(DT_CHOSEN(zephyr_canbus));

// The same chip on the same bus, for the two things the CAN driver does not do: a reset, and a check that
// the chip is there and still has its settings. The driver never looks: its start-up succeeds without a
// chip (MISO then reads 0, which is also the code of "normal mode"). The SPI driver locks each transfer,
// so these can run next to the CAN driver's interrupt thread.
const struct spi_dt_spec spi_ = SPI_DT_SPEC_GET(DT_CHOSEN(zephyr_canbus), SPI_WORD_SET(8));
constexpr uint8_t CMD_RESET = 0xC0, CMD_READ = 0x03;
constexpr uint8_t REG_CANSTAT = 0x0E, REG_CNF3 = 0x28;   // CNF3, CNF2, CNF1 and CANINTE are consecutive
constexpr uint8_t MODE_MASK = 0xE0, MODE_CONFIG = 0x80;
constexpr uint32_t TX_STUCK_MS = 500;

// Every standard and every extended frame lands here; the can thread sorts them (as before).
CAN_MSGQ_DEFINE(rxq_, 32);
bool filtersAdded_ = false;
bool started_ = false;
Timing timing_ = {};
atomic_t txErrors_ = ATOMIC_INIT(0);
atomic_t rxDrops_ = ATOMIC_INIT(0);     // queue full
atomic_t rxSeen_ = ATOMIC_INIT(0);      // a frame arrived since the last send()
uint32_t lastOverruns_ = 0;
uint8_t regs_[4] = {0};                 // CNF3, CNF2, CNF1, CANINTE as set by the last begin()
uint8_t modeBits_ = 0;
// Frames handed to the driver and not yet reported done: at most one. The driver itself uses only one of
// the chip's transmit buffers, so frames leave in the order they were sent.
atomic_t inFlight_ = ATOMIC_INIT(0);
uint32_t sentAt_ = 0;

bool readRegs(uint8_t reg, uint8_t *out, size_t n) {
    uint8_t cmd[2] = {CMD_READ, reg};
    const struct spi_buf tx[] = {{cmd, sizeof cmd}, {nullptr, n}};
    const struct spi_buf rx[] = {{nullptr, sizeof cmd}, {out, n}};
    const struct spi_buf_set txs = {tx, 2}, rxs = {rx, 2};
    return spi_transceive_dt(&spi_, &txs, &rxs) == 0;
}

// Resets the chip. False if none answers: after a reset it must report configuration mode.
bool resetChip() {
    uint8_t cmd = CMD_RESET;
    const struct spi_buf tx = {&cmd, 1};
    const struct spi_buf_set txs = {&tx, 1};
    if (spi_write_dt(&spi_, &txs) != 0) return false;
    k_msleep(5);   // oscillator start-up (128 clocks, plus the crystal after a power-up)
    uint8_t stat = 0;
    return readRegs(REG_CANSTAT, &stat, 1) && (stat & MODE_MASK) == MODE_CONFIG;
}

void txDone(const struct device *, int error, void *) {
    if (error != 0) atomic_inc(&txErrors_);
    if (atomic_dec(&inFlight_) <= 0) atomic_set(&inFlight_, 0);
}

// Driver's interrupt thread.
void onRx(const struct device *, struct can_frame *frame, void *) {
    atomic_set(&rxSeen_, 1);
    if (k_msgq_put(&rxq_, frame, K_NO_WAIT) != 0) atomic_inc(&rxDrops_);
}

// The bit timing of the FreeRTOS build (lib/MCP2515, computeTiming). can_calc_timing() is not used: at
// 1 Mbit/s with a 16 MHz crystal it picks SJW 1, which tolerates about 0.6 % of clock error. The
// hoverboard board runs from its internal RC oscillator and needs the wider SJW 2.
bool chooseTiming(uint32_t bitrate, struct can_timing &z) {
    uint32_t core = 0;   // crystal / 2
    if (bitrate == 0 || can_get_core_clock(dev_, &core) != 0 || core % bitrate != 0) return false;
    const uint32_t ratio = core / bitrate;
    static const uint8_t layouts[][5] = {
        // tq, prop, ps1, ps2, sjw
        {16, 4, 6, 5, 4},   // sample point 68.75 %
        {10, 2, 4, 3, 2},   // 70 %
        {8, 1, 3, 3, 2},    // 62.5 %
    };
    for (const auto &l : layouts) {
        if (ratio % l[0] != 0 || ratio / l[0] > 64) continue;
        z.prescaler = (uint16_t)(ratio / l[0]);
        z.prop_seg = l[1];
        z.phase_seg1 = l[2];
        z.phase_seg2 = l[3];
        z.sjw = l[4];
        return true;
    }
    return false;
}

bool addFilters() {
    if (filtersAdded_) return true;
    struct can_filter std = {};
    std.id = 0;
    std.mask = 0;
    std.flags = 0;
    struct can_filter ext = {};
    ext.id = 0;
    ext.mask = 0;
    ext.flags = CAN_FILTER_IDE;
    filtersAdded_ = can_add_rx_filter(dev_, onRx, nullptr, &std) >= 0 &&
                    can_add_rx_filter(dev_, onRx, nullptr, &ext) >= 0;
    return filtersAdded_;
}

void fill(const struct can_timing &z, Timing &t) {
    t.prescaler = (uint16_t)z.prescaler;
    t.prop = (uint8_t)z.prop_seg;
    t.ps1 = (uint8_t)z.phase_seg1;
    t.ps2 = (uint8_t)z.phase_seg2;
    t.sjw = (uint8_t)z.sjw;
    t.tq = (uint8_t)(1 + z.prop_seg + z.phase_seg1 + z.phase_seg2);
    t.samplePermille = (uint16_t)(1000u * (1 + z.prop_seg + z.phase_seg1) / t.tq);
}

}  // namespace

bool deviceReady() { return device_is_ready(dev_); }

uint32_t crystalHz() { return DT_PROP(DT_CHOSEN(zephyr_canbus), osc_freq); }

bool timingFor(uint32_t bitrate, Timing &t) {
    if (!deviceReady()) return false;
    struct can_timing z = {};
    if (!chooseTiming(bitrate, z)) return false;
    fill(z, t);
    return true;
}

Result begin(uint32_t bitrate, Mode mode) {
    if (!deviceReady()) return Result::NOT_READY;
    struct can_timing z = {};
    if (!chooseTiming(bitrate, z)) return Result::BAD_BITRATE;
    started_ = false;
    // Reset first: it finds a missing chip at once, drops a frame that never left and clears a held INT
    // line. The driver's own mode changes would each wait for the missing chip to answer.
    if (!resetChip()) return Result::NO_RESPONSE;
    // The driver may still count as started, also after an earlier begin() that failed half way.
    const int stopped = can_stop(dev_);   // reports a pending frame as failed
    if (stopped != 0 && stopped != -EALREADY) return Result::START_FAILED;
    atomic_set(&inFlight_, 0);
    if (can_set_timing(dev_, &z) != 0) return Result::BAD_BITRATE;
    const can_mode_t m = mode == Mode::LOOPBACK ? CAN_MODE_LOOPBACK : mode == Mode::LISTEN_ONLY ? CAN_MODE_LISTENONLY
                                                                                              : CAN_MODE_NORMAL;
    if (can_set_mode(dev_, m) != 0 || !addFilters()) return Result::START_FAILED;
    if (!readRegs(REG_CNF3, regs_, sizeof regs_) || regs_[2] != (uint8_t)(((z.sjw - 1) << 6) | (z.prescaler - 1)))
        return Result::NO_RESPONSE;
    k_msgq_purge(&rxq_);
    if (can_start(dev_) != 0) return Result::START_FAILED;
    uint8_t stat = 0;
    if (!readRegs(REG_CANSTAT, &stat, 1)) return Result::NO_RESPONSE;
    modeBits_ = stat & MODE_MASK;
    lastOverruns_ = 0;   // can_start() clears the driver's counters
    fill(z, timing_);
    started_ = true;
    return Result::OK;
}

bool responding() {
    uint8_t r[4], stat = 0;
    return started_ && readRegs(REG_CNF3, r, sizeof r) && memcmp(r, regs_, sizeof r) == 0 &&
           readRegs(REG_CANSTAT, &stat, 1) && (stat & MODE_MASK) == modeBits_;
}

bool transmitStuck(State st) {
    if (!started_ || atomic_get(&inFlight_) == 0 || k_uptime_get_32() - sentAt_ < TX_STUCK_MS) return false;
    // Nobody acknowledges (error-passive) or bus-off: the chip keeps trying by itself and the frame leaves
    // when the bus is back. Unless frames do arrive: then somebody is there to acknowledge ours.
    return st == State::ACTIVE || st == State::WARNING || atomic_get(&rxSeen_) != 0;
}

const Timing &timing() { return timing_; }

bool send(const CanFrame &f) {
    if (!started_ || atomic_get(&inFlight_) > 0) return false;
    struct can_frame z = {};
    z.id = f.id;
    z.dlc = can_bytes_to_dlc(f.len > 8 ? 8 : f.len);
    z.flags = (f.ext ? CAN_FRAME_IDE : 0) | (f.rtr ? CAN_FRAME_RTR : 0);
    memcpy(z.data, f.data, 8);
    // With a callback the call does not wait. Counted before the call: the driver thread can report the
    // frame done before can_send() returns.
    atomic_inc(&inFlight_);
    atomic_set(&rxSeen_, 0);
    sentAt_ = k_uptime_get_32();
    if (can_send(dev_, &z, K_NO_WAIT, txDone, nullptr) == 0) return true;
    atomic_dec(&inFlight_);
    return false;
}

bool receive(CanFrame &f) {
    struct can_frame z;
    if (k_msgq_get(&rxq_, &z, K_NO_WAIT) != 0) return false;
    f.id = z.id;
    f.len = can_dlc_to_bytes(z.dlc);
    if (f.len > 8) f.len = 8;
    f.ext = z.flags & CAN_FRAME_IDE;
    f.rtr = z.flags & CAN_FRAME_RTR;
    memcpy(f.data, z.data, 8);
    return true;
}

State state(uint8_t &tec, uint8_t &rec) {
    enum can_state s = CAN_STATE_STOPPED;
    struct can_bus_err_cnt cnt = {};
    if (!deviceReady() || can_get_state(dev_, &s, &cnt) != 0) {
        tec = rec = 0;
        return State::STOPPED;
    }
    tec = cnt.tx_err_cnt;
    rec = cnt.rx_err_cnt;
    switch (s) {
        case CAN_STATE_ERROR_ACTIVE:  return State::ACTIVE;
        case CAN_STATE_ERROR_WARNING: return State::WARNING;
        case CAN_STATE_ERROR_PASSIVE: return State::PASSIVE;
        case CAN_STATE_BUS_OFF:       return State::BUS_OFF;
        default:                      return State::STOPPED;
    }
}

uint32_t takeTxErrors() { return (uint32_t)atomic_set(&txErrors_, 0); }

uint32_t takeRxLost() {
    const uint32_t overruns = can_stats_get_rx_overruns(dev_);   // both buffers of the chip full
    const uint32_t lost = overruns - lastOverruns_ + (uint32_t)atomic_set(&rxDrops_, 0);
    lastOverruns_ = overruns;
    return lost;
}

const char *stateName(State s) {
    switch (s) {
        case State::ACTIVE:  return "error-active";
        case State::WARNING: return "error-warning";
        case State::PASSIVE: return "error-passive";
        case State::BUS_OFF: return "bus-off";
        default:             return "stopped";
    }
}

}  // namespace canLink

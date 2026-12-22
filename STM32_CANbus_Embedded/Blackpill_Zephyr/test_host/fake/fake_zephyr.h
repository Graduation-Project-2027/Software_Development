/*
 * Just enough of Zephyr to run src/can_link.cpp on a PC: a small MCP2515 (registers behind the SPI calls)
 * and a CAN driver that behaves like Zephyr 4.5's can_mcp2515.c in the ways that matter here: its
 * start-up never checks for a chip, a mode change waits for CANSTAT, one transmit buffer.
 */
#pragma once

#include <errno.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <deque>

struct device {};
using atomic_t = long;
#define ATOMIC_INIT(v) (v)
inline long atomic_get(const atomic_t *a) { return *a; }
inline long atomic_set(atomic_t *a, long v) { long o = *a; *a = v; return o; }
inline long atomic_inc(atomic_t *a) { return (*a)++; }
inline long atomic_dec(atomic_t *a) { return (*a)--; }

using k_timeout_t = int;
#define K_NO_WAIT 0
#define CAN_FRAME_IDE 1
#define CAN_FRAME_RTR 2
#define CAN_FILTER_IDE 1
#define CAN_MODE_NORMAL 0
#define CAN_MODE_LOOPBACK 1
#define CAN_MODE_LISTENONLY 2
using can_mode_t = uint32_t;
struct can_frame { uint32_t id; uint8_t dlc, flags; uint8_t data[8]; };
struct can_filter { uint32_t id, mask; uint8_t flags; };
struct can_timing { uint16_t sjw, prop_seg, phase_seg1, phase_seg2, prescaler; };
struct can_bus_err_cnt { uint8_t tx_err_cnt, rx_err_cnt; };
enum can_state { CAN_STATE_ERROR_ACTIVE, CAN_STATE_ERROR_WARNING, CAN_STATE_ERROR_PASSIVE, CAN_STATE_BUS_OFF, CAN_STATE_STOPPED };
using can_tx_callback_t = void (*)(const device *, int, void *);
using can_rx_callback_t = void (*)(const device *, can_frame *, void *);
inline uint8_t can_bytes_to_dlc(uint8_t n) { return n; }
inline uint8_t can_dlc_to_bytes(uint8_t n) { return n > 8 ? 8 : n; }

struct k_msgq { std::deque<can_frame> q; size_t depth; };
#define CAN_MSGQ_DEFINE(name, n) struct k_msgq name = {{}, n}
inline int k_msgq_put(k_msgq *m, const can_frame *f, k_timeout_t) { if (m->q.size() >= m->depth) return -ENOMSG; m->q.push_back(*f); return 0; }
inline int k_msgq_get(k_msgq *m, can_frame *f, k_timeout_t) { if (m->q.empty()) return -ENOMSG; *f = m->q.front(); m->q.pop_front(); return 0; }
inline void k_msgq_purge(k_msgq *m) { m->q.clear(); }

namespace fake {
struct World {
    bool plugged = true, intWired = true, othersOnBus = true, busStuckDominant = false;
    uint32_t now = 0;
    uint8_t reg[128] = {0};      // the chip
    bool started = false;        // the driver
    can_mode_t mode = 0;
    can_tx_callback_t cb = nullptr;
    void *cbArg = nullptr;
    can_rx_callback_t rx = nullptr;
    uint32_t overruns = 0;
    int onWire = 0;              // frames that reached the bus
};
extern World w;
constexpr uint8_t CANSTAT = 0x0E, CNF3 = 0x28;
inline void powerOn() { memset(w.reg, 0, sizeof w.reg); w.reg[CANSTAT] = 0x80; }
inline bool driverMode(uint8_t bits) {      // mcp2515_set_mode_int(), 10 kHz tick
    if (w.plugged && !(w.busStuckDominant && bits == 0)) w.reg[CANSTAT] = bits;
    if ((w.plugged ? w.reg[CANSTAT] : 0) == bits) return true;
    w.now += 20;
    return false;
}
inline void txDone(int err) { auto cb = w.cb; w.cb = nullptr; if (cb) cb(nullptr, err, w.cbArg); }
inline void deliver(uint32_t id) { can_frame f = {}; f.id = id; if (w.started && w.plugged && w.intWired && w.rx) w.rx(nullptr, &f, nullptr); }
}  // namespace fake

inline void k_msleep(int ms) { fake::w.now += (uint32_t)ms; }
inline uint32_t k_uptime_get_32() { return fake::w.now; }

struct spi_dt_spec {};
struct spi_buf { void *buf; size_t len; };
struct spi_buf_set { const spi_buf *buffers; size_t count; };
#define DT_CHOSEN(x) 0
#define DEVICE_DT_GET(x) (&fakeDevice_)
#define DT_PROP(node, prop) 16000000u
#define SPI_WORD_SET(n) (n)
#define SPI_DT_SPEC_GET(node, op) {}
static device fakeDevice_;
inline int spi_write_dt(const spi_dt_spec *, const spi_buf_set *tx) {
    if (*(const uint8_t *)tx->buffers[0].buf == 0xC0 && fake::w.plugged) fake::powerOn();
    return 0;
}
inline int spi_transceive_dt(const spi_dt_spec *, const spi_buf_set *tx, const spi_buf_set *rx) {
    const uint8_t reg = ((const uint8_t *)tx->buffers[0].buf)[1];
    for (size_t i = 0; i < rx->buffers[1].len; i++)   // no chip: MISO is pulled down
        ((uint8_t *)rx->buffers[1].buf)[i] = fake::w.plugged ? fake::w.reg[reg + i] : 0;
    return 0;
}

inline bool device_is_ready(const device *) { return true; }   // also without a chip, like the real one
inline int can_get_core_clock(const device *, uint32_t *hz) { *hz = 8000000; return 0; }
inline int can_set_timing(const device *, const can_timing *t) {
    if (fake::w.started) return -EBUSY;
    if (!fake::w.plugged) return 0;
    uint8_t *r = &fake::w.reg[fake::CNF3];
    r[0] = (uint8_t)(t->phase_seg2 - 1);
    r[1] = (uint8_t)(0x80 | ((t->phase_seg1 - 1) << 3) | (t->prop_seg - 1));
    r[2] = (uint8_t)(((t->sjw - 1) << 6) | (t->prescaler - 1));
    r[3] = 0x3F;
    return 0;
}
inline int can_set_mode(const device *, can_mode_t m) { if (fake::w.started) return -EBUSY; fake::w.mode = m; return 0; }
inline int can_start(const device *) {
    if (fake::w.started) return -EALREADY;
    fake::w.overruns = 0;
    const uint8_t bits = fake::w.mode == CAN_MODE_LOOPBACK ? 0x40 : fake::w.mode == CAN_MODE_LISTENONLY ? 0x60 : 0;
    if (!fake::driverMode(bits)) return -EIO;
    fake::w.started = true;
    return 0;
}
inline int can_stop(const device *) {
    if (!fake::w.started) return -EALREADY;
    if (!fake::driverMode(0x80)) return -EIO;
    fake::w.started = false;
    fake::txDone(-ENETDOWN);
    return 0;
}
inline int can_add_rx_filter(const device *, can_rx_callback_t cb, void *, const can_filter *) { fake::w.rx = cb; return 0; }
inline int can_send(const device *, const can_frame *, k_timeout_t, can_tx_callback_t cb, void *arg) {
    if (!fake::w.started) return -ENETDOWN;
    if (fake::w.cb) return -EAGAIN;
    fake::w.cb = cb;
    fake::w.cbArg = arg;
    if (fake::w.plugged && fake::w.othersOnBus) {
        fake::w.onWire++;
        if (fake::w.intWired) fake::txDone(0);
    }
    return 0;
}
inline int can_get_state(const device *, can_state *s, can_bus_err_cnt *c) {
    *s = !fake::w.started ? CAN_STATE_STOPPED : fake::w.plugged && !fake::w.othersOnBus && fake::w.cb ? CAN_STATE_ERROR_PASSIVE : CAN_STATE_ERROR_ACTIVE;
    *c = {};
    return 0;
}
inline uint32_t can_stats_get_rx_overruns(const device *) { return fake::w.overruns; }

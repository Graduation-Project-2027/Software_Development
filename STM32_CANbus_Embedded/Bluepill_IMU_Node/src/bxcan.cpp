#include "bxcan.h"

#include <Arduino.h>
#include <STM32FreeRTOS.h>

#include "config.h"

namespace {

constexpr uint32_t MODE_TIMEOUT_MS = 10;

bool started_ = false;
node::BitTiming timing_;
bxcan::Stats stats_;
uint32_t lastFree_ = 0;   // last time a transmit mailbox was free

void initPins() {
    __HAL_RCC_AFIO_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_AFIO_REMAP_CAN1_2();   // CAN_RX -> PB8, CAN_TX -> PB9 (keeps SWD on)

    GPIO_InitTypeDef pin = {};
    pin.Pin = GPIO_PIN_8;
    pin.Mode = GPIO_MODE_INPUT;
    pin.Pull = GPIO_PULLUP;     // recessive when no transceiver is fitted, so the controller can start
    HAL_GPIO_Init(GPIOB, &pin);

    pin.Pin = GPIO_PIN_9;
    pin.Mode = GPIO_MODE_AF_PP;
    pin.Pull = GPIO_NOPULL;
    pin.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &pin);
}

// Once the scheduler runs, wait a tick at a time so the tasks below the can task keep running.
bool waitInak(bool set) {
    const uint32_t t0 = millis();
    while (((CAN1->MSR & CAN_MSR_INAK) != 0) != set) {
        if (millis() - t0 > MODE_TIMEOUT_MS) return false;
        if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) vTaskDelay(1);
    }
    return true;
}

}  // namespace

namespace bxcan {

Result begin(uint32_t bitrate, const uint16_t *acceptIds, uint8_t count) {
    started_ = false;
    if (!node::bitTiming(HAL_RCC_GetPCLK1Freq(), bitrate, timing_)) return Result::BAD_BITRATE;

    initPins();
    RCC->APB1ENR |= RCC_APB1ENR_CAN1EN;
    (void)RCC->APB1ENR;
    RCC->APB1RSTR |= RCC_APB1RSTR_CAN1RST;
    RCC->APB1RSTR &= ~RCC_APB1RSTR_CAN1RST;

    CAN1->MCR &= ~CAN_MCR_SLEEP;
    CAN1->MCR |= CAN_MCR_INRQ;
    if (!waitInak(true)) return Result::INIT_TIMEOUT;

    // Automatic bus-off recovery, automatic retransmission, transmit in the order queued.
    CAN1->MCR = CAN_MCR_INRQ | CAN_MCR_ABOM | CAN_MCR_TXFP;
    CAN1->BTR = node::btrValue(timing_);

    // Acceptance filters: 32-bit identifier lists, two IDs per bank, all into FIFO 0.
    if (count > 8) count = 8;
    CAN1->FMR |= CAN_FMR_FINIT;
    CAN1->FA1R = 0;
    for (uint8_t bank = 0; bank * 2 < count; bank++) {
        const uint32_t bit = 1UL << bank;
        const uint16_t a = acceptIds[bank * 2];
        const uint16_t b = bank * 2 + 1 < count ? acceptIds[bank * 2 + 1] : a;
        CAN1->FS1R |= bit;    // 32-bit scale
        CAN1->FM1R |= bit;    // identifier list
        CAN1->FFA1R &= ~bit;  // FIFO 0
        CAN1->sFilterRegister[bank].FR1 = (uint32_t)a << 21;   // standard ID, data frame
        CAN1->sFilterRegister[bank].FR2 = (uint32_t)b << 21;
        CAN1->FA1R |= bit;
    }
    CAN1->FMR &= ~CAN_FMR_FINIT;

    // Leaving initialisation needs 11 recessive bits on RX: a powered transceiver, or nothing fitted.
    CAN1->MCR &= ~CAN_MCR_INRQ;
    if (!waitInak(false)) return Result::LEAVE_TIMEOUT;
    lastFree_ = millis();
    started_ = true;
    return Result::OK;
}

bool started() { return started_; }
const node::BitTiming &timing() { return timing_; }
uint32_t pclkHz() { return HAL_RCC_GetPCLK1Freq(); }

bool send(const Frame &f, uint32_t nowMs) {
    if (!started_) return false;
    const uint32_t tsr = CAN1->TSR;
    int mb;
    if (tsr & CAN_TSR_TME0) mb = 0;
    else if (tsr & CAN_TSR_TME1) mb = 1;
    else if (tsr & CAN_TSR_TME2) mb = 2;
    else {
        if (nowMs - lastFree_ >= CAN_TX_STUCK_MS) {   // nobody is taking our frames: drop them
            CAN1->TSR = CAN_TSR_ABRQ0 | CAN_TSR_ABRQ1 | CAN_TSR_ABRQ2;
            stats_.aborted += 3;
            lastFree_ = nowMs;
        }
        return false;
    }
    lastFree_ = nowMs;

    const uint8_t len = f.len > 8 ? 8 : f.len;
    uint32_t lo = 0, hi = 0;
    for (uint8_t i = 0; i < len; i++) {
        if (i < 4) lo |= (uint32_t)f.data[i] << (8 * i);
        else hi |= (uint32_t)f.data[i] << (8 * (i - 4));
    }
    CAN1->sTxMailBox[mb].TDTR = len;
    CAN1->sTxMailBox[mb].TDLR = lo;
    CAN1->sTxMailBox[mb].TDHR = hi;
    CAN1->sTxMailBox[mb].TIR = ((uint32_t)(f.id & 0x7FF) << 21) | CAN_TI0R_TXRQ;
    stats_.tx++;
    return true;
}

bool receive(Frame &f) {
    if (!started_ || !(CAN1->RF0R & CAN_RF0R_FMP0)) return false;
    if (CAN1->RF0R & CAN_RF0R_FOVR0) {
        stats_.rxOverruns++;
        CAN1->RF0R = CAN_RF0R_FOVR0;   // write 1 to clear
    }
    const uint32_t rir = CAN1->sFIFOMailBox[0].RIR;
    const uint32_t rdtr = CAN1->sFIFOMailBox[0].RDTR;
    const uint32_t lo = CAN1->sFIFOMailBox[0].RDLR;
    const uint32_t hi = CAN1->sFIFOMailBox[0].RDHR;
    CAN1->RF0R = CAN_RF0R_RFOM0;       // release the FIFO slot

    f.id = (uint16_t)((rir >> 21) & 0x7FF);
    f.len = (uint8_t)(rdtr & 0x0F);
    if (f.len > 8) f.len = 8;
    for (uint8_t i = 0; i < 8; i++) f.data[i] = (uint8_t)((i < 4 ? lo >> (8 * i) : hi >> (8 * (i - 4))) & 0xFF);
    stats_.rx++;
    return true;
}

Status status() {
    Status s;
    const uint32_t esr = CAN1->ESR;
    s.tec = (uint8_t)((esr >> 16) & 0xFF);
    s.rec = (uint8_t)((esr >> 24) & 0xFF);
    s.warning = esr & CAN_ESR_EWGF;
    s.passive = esr & CAN_ESR_EPVF;
    s.busOff = esr & CAN_ESR_BOFF;
    s.lastError = (uint8_t)((esr >> 4) & 0x07);
    return s;
}

const Stats &stats() { return stats_; }

const char *resultText(Result r) {
    switch (r) {
        case Result::OK:            return "ok";
        case Result::BAD_BITRATE:   return "bitrate not reachable from this clock";
        case Result::INIT_TIMEOUT:  return "controller did not enter initialisation";
        case Result::LEAVE_TIMEOUT: return "RX (PB8) held dominant: check the TJA1050's 5 V and its RXD wire";
    }
    return "?";
}

const char *errorName(uint8_t lastError) {
    static const char *const names[8] = {"none", "stuff", "form", "no ACK", "bit (recessive)", "bit (dominant)", "CRC",
                                         "set by software"};
    return names[lastError & 7];
}

}  // namespace bxcan

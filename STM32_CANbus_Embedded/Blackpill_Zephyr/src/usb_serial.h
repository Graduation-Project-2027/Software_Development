/*
 * The USB virtual serial port (CDC ACM, devicetree node cdc_acm_uart0) with the few calls the console
 * used on Arduino's Serial: interrupt-driven, with a receive and a transmit ring buffer. Console thread
 * only, except the interrupt callback.
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace usbSerial {
constexpr int TX_SIZE = 1024;         // transmit buffer: availableForWrite() == TX_SIZE means all sent
bool begin();                         // false: the CDC ACM device is not ready
int available();                      // bytes waiting to be read
int read();                           // -1 if none
int availableForWrite();              // free room in the transmit buffer
size_t write(const uint8_t *buf, size_t n);   // 0 while no terminal is open (DTR low)
}  // namespace usbSerial

/*
 * WS2812 output through SPI + DMA: the CPU only starts a transfer, interrupts stay on, so CAN and USB
 * keep running while the strip is written. Only the SPI data pin is used (SCK and MISO stay free).
 *
 *   STM32F103 (Bluepill)   SPI1 MOSI on PA7,  DMA1 channel 3
 *   STM32F411 (Blackpill)  SPI5 MOSI on PA10, DMA2 stream 4 channel 2
 *
 * The data line needs a 5 V level shifter (74AHCT125 or similar) when the strip runs on 5 V.
 */
#pragma once

#include <stdint.h>

#include "lights_output.h"

namespace ws2812 {

const char *pinName();                    // "PA7", "PA10", or "none" on an unsupported chip
bool begin(lights::SpiTiming &timing);    // false: no SPI clock gives WS2812 timing, or unsupported chip
bool busy();                              // a transfer is still running
void start(const uint8_t *buf, uint16_t len);   // buf must stay untouched until busy() is false

}  // namespace ws2812

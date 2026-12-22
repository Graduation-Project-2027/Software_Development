#include "ws2812_hw.h"

#if defined(__ZEPHYR__)
// Zephyr build: the same register code, with the CMSIS headers from <soc.h>. SPI5 / SPI1 and the DMA
// stream must stay disabled in the devicetree, so no Zephyr driver touches them.
#include <soc.h>
static uint32_t pclk2Hz() {
    static const uint8_t SHIFT[8] = {0, 0, 0, 0, 1, 2, 3, 4};   // APB2 prescaler bits -> divide by 2^n
    return SystemCoreClock >> SHIFT[(RCC->CFGR & RCC_CFGR_PPRE2) >> RCC_CFGR_PPRE2_Pos];
}
#define HAL_RCC_GetPCLK2Freq pclk2Hz   // the HAL's RCC module is not part of every Zephyr build
#elif defined(STM32F1xx) || defined(STM32F4xx)
#include <Arduino.h>
#endif

namespace ws2812 {

#if defined(STM32F1xx)

// ---------------------------------------------------------------- STM32F103: SPI1 (PA7), DMA1 channel 3 (SPI1_TX)

const char *pinName() { return "PA7"; }

bool begin(lights::SpiTiming &t) {
    if (!lights::chooseTiming(HAL_RCC_GetPCLK2Freq(), t)) return false;
    RCC->APB2ENR |= RCC_APB2ENR_SPI1EN | RCC_APB2ENR_IOPAEN;
    RCC->AHBENR |= RCC_AHBENR_DMA1EN;
    (void)RCC->AHBENR;

    // PA7: alternate function push-pull, 50 MHz (CNF 10, MODE 11). SPI1 is not remapped after reset.
    GPIOA->CRL = (GPIOA->CRL & ~(0xFu << 28)) | (0xBu << 28);

    // Master, transmit only on the data line (bidirectional mode, output enabled), software NSS.
    SPI1->CR1 = 0;
    SPI1->CR2 = SPI_CR2_TXDMAEN;
    SPI1->CR1 = SPI_CR1_BIDIMODE | SPI_CR1_BIDIOE | SPI_CR1_SSM | SPI_CR1_SSI | SPI_CR1_MSTR |
                ((uint32_t)t.prescalerBits << SPI_CR1_BR_Pos);
    SPI1->CR1 |= SPI_CR1_SPE;

    DMA1_Channel3->CCR = 0;
    DMA1_Channel3->CPAR = (uint32_t)&SPI1->DR;
    return true;
}

bool busy() {
    if ((DMA1_Channel3->CCR & DMA_CCR_EN) && DMA1_Channel3->CNDTR != 0) return true;
    return !(SPI1->SR & SPI_SR_TXE) || (SPI1->SR & SPI_SR_BSY);
}

void start(const uint8_t *buf, uint16_t len) {
    DMA1_Channel3->CCR = 0;
    DMA1->IFCR = DMA_IFCR_CGIF3;
    DMA1_Channel3->CMAR = (uint32_t)buf;
    DMA1_Channel3->CNDTR = len;
    DMA1_Channel3->CCR = DMA_CCR_MINC | DMA_CCR_DIR | DMA_CCR_EN;   // memory -> SPI, 8 bit, no interrupt
}

#elif defined(STM32F4xx)

// ---------------------------------------------------------------- STM32F411: SPI5 (PA10, AF6), DMA2 stream 4 channel 2 (SPI5_TX)

const char *pinName() { return "PA10"; }

bool begin(lights::SpiTiming &t) {
    if (!lights::chooseTiming(HAL_RCC_GetPCLK2Freq(), t)) return false;
    RCC->APB2ENR |= RCC_APB2ENR_SPI5EN;
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_DMA2EN;
    (void)RCC->AHB1ENR;

    // PA10: alternate function 6, push-pull, fast, pull-down (line stays low between frames).
    GPIOA->MODER = (GPIOA->MODER & ~(3u << 20)) | (2u << 20);
    GPIOA->OTYPER &= ~(1u << 10);
    GPIOA->OSPEEDR = (GPIOA->OSPEEDR & ~(3u << 20)) | (2u << 20);
    GPIOA->PUPDR = (GPIOA->PUPDR & ~(3u << 20)) | (2u << 20);
    GPIOA->AFR[1] = (GPIOA->AFR[1] & ~(0xFu << 8)) | (6u << 8);

    SPI5->CR1 = 0;
    SPI5->CR2 = SPI_CR2_TXDMAEN;
    SPI5->CR1 = SPI_CR1_BIDIMODE | SPI_CR1_BIDIOE | SPI_CR1_SSM | SPI_CR1_SSI | SPI_CR1_MSTR |
                ((uint32_t)t.prescalerBits << SPI_CR1_BR_Pos);
    SPI5->CR1 |= SPI_CR1_SPE;

    DMA2_Stream4->CR = 0;
    while (DMA2_Stream4->CR & DMA_SxCR_EN) {
    }
    DMA2_Stream4->PAR = (uint32_t)&SPI5->DR;
    return true;
}

bool busy() {
    if ((DMA2_Stream4->CR & DMA_SxCR_EN) && DMA2_Stream4->NDTR != 0) return true;
    return !(SPI5->SR & SPI_SR_TXE) || (SPI5->SR & SPI_SR_BSY);
}

void start(const uint8_t *buf, uint16_t len) {
    DMA2_Stream4->CR = 0;
    while (DMA2_Stream4->CR & DMA_SxCR_EN) {
    }
    DMA2->HIFCR = DMA_HIFCR_CTCIF4 | DMA_HIFCR_CHTIF4 | DMA_HIFCR_CTEIF4 | DMA_HIFCR_CDMEIF4 | DMA_HIFCR_CFEIF4;
    DMA2_Stream4->M0AR = (uint32_t)buf;
    DMA2_Stream4->NDTR = len;
    // Channel 2, memory -> peripheral, memory increment, 8 bit, direct mode, no interrupt.
    DMA2_Stream4->CR = (2u << DMA_SxCR_CHSEL_Pos) | DMA_SxCR_MINC | DMA_SxCR_DIR_0 | DMA_SxCR_EN;
}

#else

// Host builds and other chips: no output.
const char *pinName() { return "none"; }
bool begin(lights::SpiTiming &) { return false; }
bool busy() { return false; }
void start(const uint8_t *, uint16_t) {}

#endif

}  // namespace ws2812

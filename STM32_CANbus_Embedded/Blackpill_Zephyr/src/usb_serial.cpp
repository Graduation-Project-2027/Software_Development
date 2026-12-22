#include "usb_serial.h"

#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/sys/ring_buffer.h>

namespace usbSerial {
namespace {

const struct device *const dev_ = DEVICE_DT_GET(DT_NODELABEL(cdc_acm_uart0));

RING_BUF_DECLARE(rx_, 256);
RING_BUF_DECLARE(tx_, TX_SIZE);
bool ready_ = false;

void onIrq(const struct device *dev, void *) {
    uart_irq_update(dev);
    if (uart_irq_rx_ready(dev)) {
        uint8_t buf[64];
        int n;
        while ((n = uart_fifo_read(dev, buf, sizeof buf)) > 0) ring_buf_put(&rx_, buf, (uint32_t)n);   // full: dropped
    }
    if (uart_irq_tx_ready(dev)) {
        uint8_t *p;
        const uint32_t n = ring_buf_get_ptr(&tx_, &p, 0);
        if (n == 0) {
            uart_irq_tx_disable(dev);
        } else {
            const int sent = uart_fifo_fill(dev, p, (int)(n > 64 ? 64 : n));
            if (sent > 0) ring_buf_consume(&tx_, (size_t)sent);
        }
    }
}

bool terminalOpen() {
    uint32_t dtr = 0;
    return uart_line_ctrl_get(dev_, UART_LINE_CTRL_DTR, &dtr) == 0 && dtr;
}

}  // namespace

bool begin() {
    if (!device_is_ready(dev_)) return false;
    uart_irq_callback_user_data_set(dev_, onIrq, nullptr);
    uart_irq_rx_enable(dev_);
    ready_ = true;
    return true;
}

int available() { return ready_ ? (int)ring_buf_size_get(&rx_) : 0; }

int read() {
    uint8_t c;
    return ready_ && ring_buf_get(&rx_, &c, 1) == 1 ? c : -1;
}

int availableForWrite() { return ready_ ? (int)ring_buf_space_get(&tx_) : 0; }

size_t write(const uint8_t *buf, size_t n) {
    if (!ready_ || !terminalOpen()) return 0;
    const uint32_t k = ring_buf_put(&tx_, buf, (uint32_t)n);
    if (k > 0) uart_irq_tx_enable(dev_);
    return k;
}

}  // namespace usbSerial

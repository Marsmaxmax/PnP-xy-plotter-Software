#include "connect.hpp"
#include "config.hpp"

namespace {
    constexpr uint16_t RX_SIZE = 1024;
    uint8_t rx_buf[RX_SIZE];
    volatile uint16_t rx_head = 0, rx_tail = 0;
    volatile bool rx_overflow = false;
}

namespace connect {

void init()
{
    if constexpr (CONN_TYPE == ConnType::CAN) backend_can::init();
    // USB wird von CubeMX (MX_USB_Device_Init) gestartet
}

void rx_push(const uint8_t *d, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) {
        uint16_t next = (rx_head + 1) & (RX_SIZE - 1);
        if (next == rx_tail) { rx_overflow = true; return; }
        rx_buf[rx_head] = d[i];
        rx_head = next;
    }
}

uint16_t available() { return (rx_head - rx_tail) & (RX_SIZE - 1); }

uint16_t read(uint8_t *dst, uint16_t max)
{
    uint16_t n = 0;
    while (n < max && rx_tail != rx_head) {
        dst[n++] = rx_buf[rx_tail];
        rx_tail = (rx_tail + 1) & (RX_SIZE - 1);
    }
    return n;
}

bool tx_ready()
{
    if constexpr (CONN_TYPE == ConnType::USB) return backend_usb::tx_ready();
    else                                      return backend_can::tx_ready();
}

bool write(const uint8_t *src, uint16_t len)
{
    if (len == 0 || len > MAX_PACKET || !tx_ready()) return false;
    if constexpr (CONN_TYPE == ConnType::USB) return backend_usb::tx(src, len);
    else                                      return backend_can::tx(src, len);
}

bool overflowed()
{
    bool f = rx_overflow;
    rx_overflow = false;
    return f;
}

} // namespace connect
// Connect: USB-CDC-Transport mit RX-Ringpuffer (ISR -> Mainloop), TX non-blocking.
#include "connect.hpp"
#include "usbd_cdc_if.h"

extern USBD_HandleTypeDef hUsbDeviceFS;  // definiert in usb_device.c

namespace {
constexpr uint16_t RX_SIZE = 1024;               // muss Zweierpotenz sein
uint8_t rx_buf[RX_SIZE];
volatile uint16_t rx_head = 0, rx_tail = 0;      // nur Head schreibt die ISR, nur Tail die Loops
}

extern "C" void usb_rx_push(const uint8_t *d, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) {
        uint16_t next = (rx_head + 1) & (RX_SIZE - 1);
        if (next == rx_tail) return;              // Überlauf: Bytes verwerfen, altes verwerfen wäre hier komplexer
        rx_buf[rx_head] = d[i];
        rx_head = next;
    }
}

namespace connect {

void init()
{
    // USB wird von CubeMX gestartet (MX_USB_Device_Init in main.c). Nichts zu tun.
}

bool tx_ready()
{
    auto *hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    return hcdc != nullptr && hcdc->TxState == 0;
}

uint16_t available()
{
    return (rx_head - rx_tail) & (RX_SIZE - 1);
}

bool send(const uint8_t *src, uint16_t len)
{
    if (len == 0) return false;
    // CDC_Transmit_FS verlangt nicht-const Buffer -> Kopie in statischen TX-Puffer.
    static uint8_t tx_buf[256];
    if (len > sizeof(tx_buf)) len = sizeof(tx_buf);
    for (uint16_t i = 0; i < len; i++) tx_buf[i] = src[i];
    return CDC_Transmit_FS(tx_buf, len) == USBD_OK;
}

uint16_t receive(uint8_t *dst, uint16_t max)
{
    uint16_t n = 0;
    while (n < max && rx_tail != rx_head) {
        dst[n++] = rx_buf[rx_tail];
        rx_tail = (rx_tail + 1) & (RX_SIZE - 1);
    }
    return n;
}

} // namespace connect
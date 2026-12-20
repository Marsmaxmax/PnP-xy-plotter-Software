#pragma once
#include <cstdint>

namespace connect {
    inline constexpr uint16_t MAX_PACKET = 64;        // für USB-FS und CAN-FD gleich

    void     init();                                  // einmal in app_init aufrufen
    uint16_t available();
    uint16_t read(uint8_t *dst, uint16_t max);
    bool     tx_ready();
    bool     write(const uint8_t *src, uint16_t len); // false bei busy oder len > MAX_PACKET
    bool     overflowed();

    void     rx_push(const uint8_t *d, uint32_t n);   // nur für die Backends
}

namespace backend_usb {
    bool tx_ready();
    bool tx(const uint8_t *d, uint16_t len);
}

namespace backend_can {
    void init();
    bool tx_ready();
    bool tx(const uint8_t *d, uint16_t len);
}
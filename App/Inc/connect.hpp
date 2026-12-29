// Connect: Transport-Interface (aktuell nur USB CDC). Non-blocking, Ringpuffer.
#pragma once
#include <cstdint>

namespace connect {

void     init();                                   // einmal in app_init aufrufen
bool     tx_ready();                                 // true wenn ein TX-Paket gerade nicht busy ist
uint16_t available();                                // Bytes im RX-Ringpuffer
bool     send(const uint8_t *src, uint16_t len);      // false wenn TX busy oder len==0
uint16_t receive(uint8_t *dst, uint16_t max);         // non-blocking, liefert 0..max Bytes

} // namespace connect

// Wird aus CDC_Receive_FS (usbd_cdc_if.c) aufgerufen (USB-ISR-Kontext).
extern "C" void usb_rx_push(const uint8_t *d, uint32_t n);
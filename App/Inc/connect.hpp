// Connect: USB-CDC-Transport mit Frame-Protokoll. Non-blocking, Ringpuffer.
//
// Frame (Host <-> Board):
//   0xAA 0x55 | cmd u8 | seq u8 | len u16 LE | payload[len] | crc u8
// CRC = crc8_atm über alles vor dem CRC-Byte (frame_crc.hpp).
#pragma once
#include <cstdint>

namespace connect {

void     init();                                       // einmal in app_init aufrufen
bool     tx_ready();                                     // true wenn TX nicht busy
uint16_t available();                                      // Rohbytes im RX-Ringpuffer (ungeparst)

// Baut Frame (Sync/CMD/SEQ/LEN/CRC intern), seq wird hochgezählt.
// false wenn len > MAX_PAYLOAD oder TX busy.
bool     send_frame(uint8_t cmd, const uint8_t *payload, uint16_t len);

// Non-blocking: parst den RX-Ringpuffer, liefert bei gültigem Frame (CRC ok,
// SEQ passend) die Payload-Bytes in dst. Rückgabe: Anzahl Payload-Bytes (0 = nichts).
uint16_t receive_frame(uint8_t *dst, uint16_t max);

} // namespace connect

extern "C" void usb_rx_push(const uint8_t *d, uint32_t n); // aus CDC_Receive_FS (USB-ISR)
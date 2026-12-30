// Connect: USB-CDC-Transport mit Frame-Protokoll. Non-blocking, Ringpuffer.
//
// Frame (Host <-> Board):
//   0xAA 0x55 | cmd u8 | seq u8 | len u16 LE | payload[len] | crc u8
// CRC = crc8_atm über alles vor dem CRC-Byte (frame_crc.hpp).
//
// SEQ-Regel (NOTES.md): Antworten tragen dieselbe SEQ wie die Anfrage.
// send_frame() stempelt NICHT mehr selbst – der Aufrufer (Dispatcher in app.cpp)
// gibt die zu spiegelnde SEQ explizit an.
#pragma once
#include <cstdint>

namespace connect {

void     init();                                       // einmal in app_init aufrufen
bool     tx_ready();                                     // true wenn TX nicht busy
uint16_t available();                                      // Rohbytes im RX-Ringpuffer (ungeparst)

// Baut Frame (Sync/CMD/LEN/CRC intern), seq wird vom Aufrufer vorgegeben
// (SEQ-Spiegelung der Anfrage). false wenn len > MAX_PAYLOAD oder TX busy.
bool     send_frame(uint8_t cmd, const uint8_t *payload, uint16_t len, uint8_t seq);

// Non-blocking: parst den RX-Ringpuffer, liefert bei gültigem Frame (CRC ok,
// SEQ passend) die Payload-Bytes in dst. cmd erhält das CMD-Byte des Headers,
// seq das SEQ-Byte des Frames (für die SEQ-Spiegelung der Antwort).
// Rückgabe: Anzahl Payload-Bytes (kann 0 sein, wenn der Frame LEN=0 hat);
// -1 = kein vollständiger gültiger Frame.
int16_t receive_frame(uint8_t *dst, uint16_t max, uint8_t &seq, uint8_t &cmd);

} // namespace connect

extern "C" void usb_rx_push(const uint8_t *d, uint32_t n); // aus CDC_Receive_FS (USB-ISR)
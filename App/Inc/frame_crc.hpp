// CRC-8 (Poly 0x07, "ATM"-Variante wie im TMC2209-Datasheet-Kontext).
// Wird vom Frame-Protokoll und vom TMC2209-Modul gemeinsam genutzt.
#pragma once
#include <cstdint>

// CRC über ALLE len Bytes von data (MSB/LSB-Reihenfolge wie im alten TMC-Code:
// Bits werden LSB-first verarbeitet, Poly 0x07, Init 0).
uint8_t crc8_atm(const uint8_t *data, uint16_t len);

// Frame-Aufbau (Host <-> Board):
//   0xAA 0x55 | cmd u8 | seq u8 | len u16 LE | payload[len] | crc u8
// CRC deckt alles vor dem CRC-Byte (0xAA .. payload) ab.
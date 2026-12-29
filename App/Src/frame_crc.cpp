#include "frame_crc.hpp"

// Identische Logik wie zuvor TMC2209::calculateCRC, nur ohne das
// "letztes Byte ist CRC"-Handling (das macht der Aufrufer).
uint8_t crc8_atm(const uint8_t *data, uint16_t len)
{
    uint8_t crc = 0;
    for (uint16_t i = 0; i < len; i++) {
        uint8_t byte = data[i];
        for (uint8_t j = 0; j < 8; j++) {
            if (((crc >> 7) ^ (byte & 0x01)) != 0) {
                crc = (crc << 1) ^ 0x07;
            } else {
                crc <<= 1;
            }
            byte >>= 1;
        }
    }
    return crc;
}
// Connect: USB-CDC-Transport mit Frame-Protokoll + RX-Ringpuffer (ISR -> Mainloop).
#include "connect.hpp"
#include "frame_crc.hpp"
#include "usbd_cdc_if.h"

extern USBD_HandleTypeDef hUsbDeviceFS;  // definiert in usb_device.c

namespace {
constexpr uint16_t RX_SIZE = 1024;               // Ringpuffer, muss Zweierpotenz sein
uint8_t rx_buf[RX_SIZE];
volatile uint16_t rx_head = 0, rx_tail = 0;      // Head schreibt nur die ISR, Tail nur die Loops

constexpr uint16_t MAX_PAYLOAD = 512;            // Schutz gegen kaputte LEN-Felder

// Minimaler Frame-Parser über den Roh-Ringpuffer.
enum class PState : uint8_t { SYNC1, SYNC2, CMD, SEQ, LEN_L, LEN_H, PAYLOAD, u8_CRC };
PState   p_state = PState::SYNC1;
uint8_t  p_cmd = 0, p_seq = 0;
uint16_t p_len = 0, p_got = 0;
uint8_t *p_payload = nullptr;                    // zeigt in dst von receive_frame
}

extern "C" void usb_rx_push(const uint8_t *d, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) {
        uint16_t next = (rx_head + 1) & (RX_SIZE - 1);
        if (next == rx_tail) return;              // Überlauf: neues Byte verwerfen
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

// seq wird vom Aufrufer vorgegeben (SEQ-Spiegelung der Anfrage, NOTES.md).
// connect.cpp zählt hier KEINE eigene TX-SEQ mehr.
bool send_frame(uint8_t cmd, const uint8_t *payload, uint16_t len, uint8_t seq)
{
    if (len > MAX_PAYLOAD || !tx_ready()) return false;

    // Frame bauen: Sync | cmd | seq | len LE | payload | crc
    uint8_t head[6] = {
        0xAA, 0x55,
        cmd,
        seq,
        (uint8_t)(len & 0xFF), (uint8_t)(len >> 8)
    };

    // CRC über alles vor dem CRC-Byte. Kleiner Stack-Puffer: head + payload.
    uint8_t crc_src[6 + MAX_PAYLOAD];
    for (uint16_t i = 0; i < 6; i++) crc_src[i] = head[i];
    for (uint16_t i = 0; i < len; i++) crc_src[6 + i] = payload[i];
    uint8_t crc = crc8_atm(crc_src, 6 + len);

    // Über send() geht der Weg ohnehin durch CDC_Transmit_FS -> hier direkt senden:
    // head+crc in einen stabilen TX-Puffer kopieren.
    static uint8_t tx_buf[6 + MAX_PAYLOAD + 1];
    for (uint16_t i = 0; i < 6; i++) tx_buf[i] = head[i];
    for (uint16_t i = 0; i < len; i++) tx_buf[6 + i] = payload[i];
    tx_buf[6 + len] = crc;

    if (CDC_Transmit_FS(tx_buf, 6 + len + 1) != USBD_OK) return false;
    return true;
}

// Ein Byte aus dem Ringpuffer holen (non-blocking). true = Byte geholt.
static bool ring_get(uint8_t &b)
{
    if (rx_tail == rx_head) return false;
    b = rx_buf[rx_tail];
    rx_tail = (rx_tail + 1) & (RX_SIZE - 1);
    return true;
}

int16_t receive_frame(uint8_t *dst, uint16_t max, uint8_t &seq, uint8_t &cmd)

{
    uint8_t b;
    while (ring_get(b)) {
        switch (p_state) {
        case PState::SYNC1:
            if (b == 0xAA) p_state = PState::SYNC2;
            break;
        case PState::SYNC2:
            // Step 10 Härtung: Bei erneutem 0xAA in SYNC2-ZUSTAND BLEIBEN (dieses
            // 0xAA könnte Sync-Byte 1 eines neuen Frames sein; SYNC2 heißt
            // "warte auf 0x55"). Der alte Wechsel nach SYNC1 hat das folgende
            // 0x55 verschluckt -> vorangestelltes 0xAA zerstörte den Frame.
            if (b == 0x55)      p_state = PState::CMD;
            else if (b == 0xAA) p_state = PState::SYNC2; // 0xAA 0xAA...: Sync-Jagd
            else                p_state = PState::SYNC1;
            break;
        case PState::CMD:  p_cmd = b;     p_state = PState::SEQ;  break;
        case PState::SEQ:  p_seq = b;     p_state = PState::LEN_L; break;
        case PState::LEN_L: p_len  = b;          p_state = PState::LEN_H; break;
        case PState::LEN_H:
            p_len |= (uint16_t)b << 8;
            p_got = 0;
            if (p_len > MAX_PAYLOAD) {           // LEN kaputt -> Resync auf Sync-Jagd
                p_state = PState::SYNC1;
                break;
            }
            if (p_len == 0)      { p_state = PState::u8_CRC;   break; }
            p_got = 0;
            p_payload = dst;                      // nur gesetzt, solange max passt – Caller garantiert Puffergröße!
            p_state = PState::PAYLOAD;
            break;
        case PState::PAYLOAD:
            if (p_got < max) dst[p_got] = b;      // zu langes Payload: überzählige Bytes verwerfen
            p_got++;
            if (p_got >= p_len) p_state = PState::u8_CRC;
            break;
        case PState::u8_CRC: {
            p_state = PState::SYNC1;               // Zustand zurücksetzen, egal ob Frame gut ist
            // Step 10 Härtung (LEN-Lüge): deklariertes LEN > Caller-Puffer ->
            // Frame VERWERFEN statt kürzen. Ohne diesen Guard würde der CRC
            // über min(p_got,max) gerechnet; ein passend gebastelter zu langer
            // Frame könnte durchrutschen (Truncated-CRC-Akzeptanz).
            if (p_got > max) break;
            uint8_t crc_src[6 + MAX_PAYLOAD];
            crc_src[0] = 0xAA; crc_src[1] = 0x55;
            crc_src[2] = p_cmd; crc_src[3] = p_seq;
            crc_src[4] = (uint8_t)(p_len & 0xFF); crc_src[5] = (uint8_t)(p_len >> 8);
            uint16_t n = p_got;
            for (uint16_t i = 0; i < n; i++) crc_src[6 + i] = dst[i];
            if (crc8_atm(crc_src, 6 + n) != b) break;   // CRC falsch -> Frame verwerfen

            seq = p_seq;                                   // SEQ des Frames für den Dispatcher
            cmd = p_cmd;                                     // CMD-Byte des Headers (Dispatch in app.cpp)
            return (int16_t)n;                               // gültiger Frame: Payload zurückgeben (0 möglich bei LEN=0)

        }
        default: p_state = PState::SYNC1; break;
        }
    }
    return -1;                                               // kein vollständiger gültiger Frame

}

} // namespace connect
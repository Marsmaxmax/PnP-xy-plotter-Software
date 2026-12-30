#include "app.h"
#include "connect.hpp"
#include "steppers.hpp"

// ---------------------------------------------------------------------------
// Protokoll (siehe NOTES.md):
//   Frame: AA 55 | CMD u8 | SEQ u8 | LEN u16 LE | PAYLOAD[len] | CRC u8
//   Antworten tragen dieselbe SEQ wie die Anfrage (SEQ-Spiegelung).
//
// Wo wird LEN geprüft? (Designentscheidung Step 1)
//   - LEN > MAX_PAYLOAD (512): im Parser (connect.cpp), verwirft stumm + resync.
//     Der Parser kann aus Prinzip keine Antwort senden, daher kein NACK hier.
//   - Command-spezifische Payload-Längen (BAD_LEN 0x02): prüfen die jeweiligen
//     Handler im Dispatcher, sobald die Commands implementiert werden (Step 2+).
// ---------------------------------------------------------------------------

// Kommandos Host -> Board (NOTES.md-Kommandotabelle)
enum Cmd : uint8_t {
  CMD_ECHO       = 0x01,
  CMD_LOAD_MOTOR = 0x02,
  CMD_QUERY      = 0x03,
  CMD_MOTOR_ON   = 0x04,
  CMD_MOTOR_OFF  = 0x05,
  CMD_SET_HOMING = 0x06,
  CMD_START      = 0x07,
  CMD_STOP       = 0x08,
};

// Antworten Board -> Host
enum Resp : uint8_t {
  RESP_ACK    = 0x80,
  RESP_NACK   = 0x81,
  RESP_STATUS = 0x82,
  RESP_DONE   = 0x83,
};

// NACK-Gründe: exakt wie NACK-Tabelle in NOTES.md (fest, nicht ändern)
enum NackReason : uint8_t {
  UNKNOWN_CMD = 0x01,
  BAD_LEN     = 0x02,
  BAD_MOTOR   = 0x03,
  BUSY        = 0x04,
  NO_MOVE     = 0x05,
  BAD_PARAM   = 0x06,
};

static void send_nack(uint8_t seq, NackReason reason) {
  uint8_t r = static_cast<uint8_t>(reason);
  connect::send_frame(static_cast<uint8_t>(RESP_NACK), &r, 1, seq);
}

void app_init(void) {
  connect::init();
  stepper_init();
}

void app_loop(void) {
  // Designentscheidung Step 1: Bekannte, aber noch nicht implementierte Commands
  // (0x02..0x08) werden vorerst IGNORIERT (keine Antwort), bis die folgenden
  // Steps sie implementieren. Unbekannte Commands -> NACK(UNKNOWN_CMD).
  static uint8_t payload[512];
  uint8_t seq = 0, cmd = 0;
  const int16_t n = connect::receive_frame(payload, sizeof(payload), seq, cmd);
  if (n < 0) return;  // kein vollständiger Frame; n==0 ist ein gültiges LEN=0-Payload

  switch (static_cast<Cmd>(cmd)) {
    case CMD_ECHO:
      // ECHO-Antwort: CMD 0x01, gleiches Payload, gespiegelte SEQ (NOTES.md).
      connect::send_frame(static_cast<uint8_t>(CMD_ECHO), payload, n, seq);
      break;

    case CMD_LOAD_MOTOR:
    case CMD_QUERY:
    case CMD_MOTOR_ON:
    case CMD_MOTOR_OFF:
    case CMD_SET_HOMING:
    case CMD_START:
    case CMD_STOP:
      // TODO(Step 2+): implementieren. Vorerst bewusst keine Antwort (ignoriert),
      // damit der Host bei unbearbeiteten Commands nicht mit einem falschen
      // NACK-Grund missverstanden wird.
      break;

    default:
      send_nack(seq, UNKNOWN_CMD);
      break;
  }
}
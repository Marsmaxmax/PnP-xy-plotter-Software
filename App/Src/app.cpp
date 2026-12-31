#include "app.h"
#include "connect.hpp"
#include "motion.h"   // Motor, Segment, move_busy() (Step 3)
#include "steppers.hpp"
#include "tmc2209.hpp" // TMC2209::enable()/disable() für MOTOR_ON/OFF (Step 5)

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

// Step 3: LOAD_MOTOR (0x02).
// Payload: motor u8, dir u8, n_seg u8, n_seg×Segment (count u32 LE + delta i32 LE).
// Prüf-Reihenfolge (Step 7 festgelegt): Struktur-Prüfungen ERST (Mindestlänge ->
// motor -> n_seg -> exakte LEN), dann BUSY-ZULEST vor dem Side-Effect.
// Begründung Step 7: Ein falscher Motor soll auch bei laufendem Move als
// BAD_MOTOR antworten, nicht als BUSY.
// n_seg=0 ist erlaubt (segmentloser Motor; motion.cpp behandelt seg[0]==nullptr als done).
static void handle_load_motor(const uint8_t* payload, uint16_t n, uint8_t seq) {
  if (n < 3) { send_nack(seq, BAD_LEN); return; }

  const uint8_t motor_idx = payload[0];
  if (motor_idx > 4) { send_nack(seq, BAD_MOTOR); return; }

  const uint8_t n_seg = payload[2];
  if (n_seg > 8) { send_nack(seq, BAD_PARAM); return; }

  if ((uint32_t)n != 3u + 8u * (uint32_t)n_seg) { send_nack(seq, BAD_LEN); return; }

  // Step 7: Busy-Guard ZULEST nach allen Struktur-Prüfungen, VOR dem Side-Effect.
  if (move_busy()) { send_nack(seq, BUSY); return; }

  Segment segs[8];
  for (uint8_t i = 0; i < n_seg; i++) {
    const uint8_t* p = payload + 3 + 8u * i;
    segs[i].count = (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
                    ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
    const uint32_t d = (uint32_t)p[4] | ((uint32_t)p[5] << 8) |
                       ((uint32_t)p[6] << 16) | ((uint32_t)p[7] << 24);
    segs[i].delta = static_cast<int32_t>(d);
  }

  Motor* m = motor_at(motor_idx);
  m->dir = (payload[1] != 0);            // dir: 0=false, ungleich 0=true
  set_motor_segments(motor_idx, segs, n_seg);
  connect::send_frame(static_cast<uint8_t>(RESP_ACK), nullptr, 0, seq);
}

// Step 5: MOTOR_ON (0x04) / MOTOR_OFF (0x05). Payload = motor u8 (exakt 1 Byte).
// ON -> TMC2209::enable() (EN-Pin LOW, active low); OFF -> disable() (HIGH).
// Prüf-Reihenfolge (Step 7 festgelegt): Struktur ERST (LEN != 1 -> BAD_LEN,
// motor>4 -> BAD_MOTOR), dann BUSY-ZULEST vor dem Side-Effect.
// Hinweis (Step-5-Spec): MOTOR_OFF stoppt einen laufenden Move NICHT (TIM2/toggleStep
// laufen weiter); die Busy-Ablehnung kommt ausschließlich aus der Spec-Busy-Regel.
static void handle_motor_on_off(const uint8_t* payload, uint16_t n, uint8_t seq, bool on) {
  if (n != 1) { send_nack(seq, BAD_LEN); return; }   // Payload muss exakt 1 Byte sein

  const uint8_t motor_idx = payload[0];
  if (motor_idx > 4) { send_nack(seq, BAD_MOTOR); return; }

  // Step 7: Busy-Guard ZULEST nach allen Struktur-Prüfungen, VOR dem Side-Effect.
  if (move_busy()) { send_nack(seq, BUSY); return; }

  TMC2209* drv = motor_at(motor_idx)->driver;
  if (on) drv->enable(); else drv->disable();

  connect::send_frame(static_cast<uint8_t>(RESP_ACK), nullptr, 0, seq);
}

// Step 4: QUERY (0x03, LEN=0) -> STATUS (0x82), fest 42 Bytes.
// Format (NOTES.md): [state u8][homing u8] + 5×(n_seg u8, step_summe u32 LE).
//   state = MoveResult als u8 (0=Running, 1=Done/Idle, 2=Homed). last_result
//     startet auf Done(1) -> "kein Move gelaufen" meldet 1; nach einem Move den
//     letzten MoveResult (läuft gerade: Running).
//   homing = persistierendes Homing-Flag (Step 6, motion.cpp). Es ist global,
//     nicht an einen laufenden Move gebunden, und überlebt DONE/STOP.
//   n_seg = Anzahl nicht-nuller Einträge in Motor::seg[] bis nullptr;
//     step_summe = Summe der count-Felder der geladenen Segmente.
static void handle_query(uint16_t n, uint8_t seq) {
  if (n != 0) { send_nack(seq, BAD_LEN); return; }  // QUERY hat leeres Payload

  uint8_t status[42];
  status[0] = static_cast<uint8_t>(last_result);
  // Step 6: persistentes Homing-Flag (SET_HOMING), unabhängig vom laufenden Move.
  status[1] = homing_enabled() ? 1 : 0;

  uint8_t off = 2;
  for (uint8_t i = 0; i < 5; i++) {
    Motor* m = motor_at(i);
    uint32_t n_seg = 0, step_summe = 0;
    while (n_seg < 8 && m->seg[n_seg] != nullptr) {   // Storage ist kompakt (Step 3)
      step_summe += m->seg[n_seg]->count;
      n_seg++;
    }
    status[off++] = static_cast<uint8_t>(n_seg);
    status[off++] = static_cast<uint8_t>(step_summe & 0xFF);
    status[off++] = static_cast<uint8_t>((step_summe >> 8) & 0xFF);
    status[off++] = static_cast<uint8_t>((step_summe >> 16) & 0xFF);
    status[off++] = static_cast<uint8_t>((step_summe >> 24) & 0xFF);
  }
  connect::send_frame(static_cast<uint8_t>(RESP_STATUS), status, sizeof(status), seq);
}

// Step 6: SET_HOMING (0x06). Payload = 1 Byte (0x01 an / 0x00 aus).
// Prüf-Reihenfolge (Step 7 festgelegt): Struktur ERST (LEN != 1 -> BAD_LEN,
// Wert nicht 0/1 -> BAD_PARAM), dann BUSY-ZULEST vor dem Side-Effect.
// Busy während Move → NACK 0x04 (Spec; ein Flag-Wechsel mitten im Move wäre
// sonst wirkungslos/race, weil movement_start() das Flag kopiert).
// Das Flag ist persistent (motion.cpp) und wird von movement_start() in den
// laufenden Move übernommen; der IRQ endet dann bei getDiag() mit Homed.
static void handle_set_homing(const uint8_t* payload, uint16_t n, uint8_t seq) {
  if (n != 1) { send_nack(seq, BAD_LEN); return; }   // Payload muss exakt 1 Byte sein

  const uint8_t value = payload[0];
  if (value != 0 && value != 1) { send_nack(seq, BAD_PARAM); return; }

  // Step 7: Busy-Guard ZULEST nach allen Struktur-Prüfungen, VOR dem Side-Effect.
  if (move_busy()) { send_nack(seq, BUSY); return; }

  set_homing_enabled(value != 0);
  connect::send_frame(static_cast<uint8_t>(RESP_ACK), nullptr, 0, seq);
}

void app_init(void) {
  connect::init();
  stepper_init();
}

void app_loop(void) {
  // Designentscheidung Step 1: Bekannte, aber noch nicht implementierte Commands
  // (0x04..0x08) werden vorerst IGNORIERT (keine Antwort), bis die folgenden
  // Steps sie implementieren. Unbekannte Commands -> NACK(UNKNOWN_CMD).
  // Implementiert: ECHO (Step 2), LOAD_MOTOR (Step 3), QUERY (Step 4),
  // MOTOR_ON/OFF (Step 5), SET_HOMING (Step 6). Offen: START, STOP.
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
      handle_load_motor(payload, static_cast<uint16_t>(n), seq);
      break;

    case CMD_QUERY:
      // Step 4: QUERY (LEN=0) -> STATUS; LEN>0 -> NACK BAD_LEN.
      handle_query(static_cast<uint16_t>(n), seq);
      break;

    case CMD_MOTOR_ON:
      handle_motor_on_off(payload, static_cast<uint16_t>(n), seq, true);
      break;

    case CMD_MOTOR_OFF:
      handle_motor_on_off(payload, static_cast<uint16_t>(n), seq, false);
      break;

    case CMD_SET_HOMING:
      // Step 6: SET_HOMING (LEN=1, Wert 0/1) -> persistentes Homing-Flag.
      handle_set_homing(payload, static_cast<uint16_t>(n), seq);
      break;

    case CMD_START:
    case CMD_STOP:
      // TODO(Step 2+): implementieren. Vorerst bewusst keine Antwort (ignoriert),
      // damit der Host bei unbearbeiteten Commands nicht mit einem falschen
      // NACK-Grund missverstanden wird.
      // Step 7: START bekommt seinen Busy-Guard (move_busy() -> NACK BUSY) in
      // Stufe 8, wenn der START-Zweig implementiert wird. Guard-Punkt: direkt
      // nach der LEN-Prüfung, VOR movement_start().
      break;

    default:
      send_nack(seq, UNKNOWN_CMD);
      break;
  }
}
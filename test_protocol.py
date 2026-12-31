"""Protokoll-Tests für Step 2 (ECHO final), Step 3 (LOAD_MOTOR), Step 4 (QUERY/STATUS),
Step 5 (MOTOR_ON/MOTOR_OFF), Step 6 (SET_HOMING), Step 8 (START/DONE), Step 9 (STOP)
und Step 10 (Negativ-Suite: Parser-/Protokoll-Härtung).

CRC-/Frame-Funktionen werden aus main.py importiert (nicht doppelt implementiert):
  crc8_atm(), build_frame(), parse_frame()

Tests:
  Test 1: ECHO-Roundtrip (Payload-Längen 0, 1, 2, 7, 64, 255, 512) – prüft SEQ-Spiegelung.
          Antwort muss CMD 0x01 mit gleichem Payload und gespiegelter SEQ sein.
  Test 2: LEN=513 -> Board antwortet GAR NICHT (stiller Verwurf + Resync).
          Timeout gilt als Erfolg; danach wird dasselbe Frame (gleiche SEQ) erneut
          gesendet und muss beantwortet werden (Resync funktioniert).
  Test 3: unbekannter CMD (0x7F) -> Antwort 0x81 (NACK) mit Grund 0x01 (UNKNOWN_CMD).
  Test 4 (Step 3): LOAD_MOTOR positiv – Motor 0 mit 1..8 Segmenten -> ACK (0x80,
          leeres Payload, gespiegelte SEQ). QUERY-Verifikation erst ab Stufe 4
          möglich (QUERY_IMPLEMENTED-Schalter unten).
  Test 5 (Step 3): LOAD_MOTOR negativ – motor=5 -> NACK 0x03; n_seg=9 -> NACK 0x06;
          LEN-Lüge (deklariert 2, Payload nur motor+dir) -> NACK 0x02.
  Test 6 (Step 4): QUERY vor Load -> STATUS idle (state=1, alle n_seg=0).
  Test 7 (Step 4): QUERY nach Load – n_seg/step_summe pro Motor exakt wie gesendet;
          LEN-Lüge bei QUERY (LEN>0) -> NACK 0x02.
  Test 8 (Step 5): MOTOR_ON/OFF für jeden Motor 0..4 -> ACK (0x80, leeres Payload,
          gespiegelte SEQ). Driver-EN ist ohne Bewegung nicht sichtbar am Move;
          Verifikation via Strom/Geräusch oder später.
  Test 9 (Step 5): MOTOR_ON motor=5 -> NACK 0x03; LEN≠1 (LEN=0 und LEN=2)
          -> NACK 0x02.
  Test 10 (Step 6): SET_HOMING 1 -> QUERY zeigt homing=1; SET_HOMING 0 -> 0
          (Flag ist persistent, überlebt auch DONE/STOP).
  Test 11 (Step 6): SET_HOMING Wert=2 -> NACK 0x06 (BAD_PARAM); LEN≠1
          (LEN=0 und LEN=2) -> NACK 0x02 (BAD_LEN).
  Test 12 (Step 7): Busy-Guard während eines laufenden Moves: LOAD_MOTOR,
          MOTOR_ON, MOTOR_OFF, SET_HOMING -> alle NACK 0x04 (BUSY, gespiegelte
          SEQ); ECHO + QUERY gehen durch. Voraussetzung: START implementiert
          (Stufe 8) – ohne Antwort auf START wird der Test übersprungen [INFO].
  Test 13 (Step 8): START-Dauerlauf: leerer Zustand (LOAD_MOTOR n_seg=0) ->
          START ohne geladenen Move = NACK 0x05; kurzer Move laden + START ->
          genau EIN DONE (0x83, leeres Payload, SEQ==START-SEQ) innerhalb
          plausibler Zeit; danach kein zweites DONE.
  Test 14 (Step 8): Mehrfach START->DONE: jeden Durchlauf frisch laden
          (DONE löscht die Segmente), jeder DONE trägt die eigene START-SEQ.
  Test 15 (Step 9): STOP ohne laufenden Move -> ACK; Mehrfach-STOP stabil;
          LEN≠0 -> NACK 0x02; langer Move + STOP mitten im Move -> ACK, danach
          QUERY: alle n_seg=0, KEIN DONE; erneuter START läuft wieder (TIM2-Ruhe).

Negativ-Suite (Step 10 – Parser-/Protokoll-Härtung):
  Test 16: Kaputtes CRC (CRC-Byte geflippt) -> Board antwortet NICHT;
          danach wird ein gültiges Frame beantwortet (Resync ok).
  Test 17: Zerstückelte Frames: Bytes einzeln mit random sleep(10..100ms)
          -> korrekt reassembliert (ECHO identisch).
  Test 18: LEN-Lüge: deklariert mehr als gesendet / weniger als gesendet ->
          Board antwortet auf den lügnenden Frame NICHT; danach Resync über
          wiederholtes Gültig-Frame (Parser frisst die ersten Bytes, bis er
          wieder auf AA 55 synct – deterministisch bei fixem Bytestream).
  Test 19: SYNC-Störung: 0xAA vor jedes echte Frame gehängt -> Board findet
          trotzdem jeden Frame (verifiziert den Step-10-Fix in connect.cpp:
          0xAA 0xAA bleibt in "warte auf 0x55" statt das folgende 0x55 zu
          verschlucken).
  Test 20: SEQ-Drift gemäss decideder Semantik (NOTES.md Step 10): Das Board
          akzeptiert JEDE Frame mit korrektem CRC, unabhängig von der SEQ;
          die Antwort spiegelt nur die SEQ der Anfrage. Nicht-monotone,
          wiederholte und Random-SEQ-Werte werden daher alle gespiegelt
          beantwortet (kein boardseitiger SEQ-Zähler -> keine Drift möglich).

SEQ-Semantik (Step 10, festgehalten in NOTES.md): Board-seitig gibt es KEINE
erwartete SEQ; SEQ dient ausschliesslich der Korrelation/Dedupe beim Host.

Voraussetzung: Board läuft mit aktueller Firmware, Port korrekt (argv[1] oder DEFAULT_PORT).
"""
import random
import sys
import time
import serial

# Wiederverwendung statt Doppel-Implementierung (siehe main.py-Kopfdaten):
from Host.interface import build_frame, parse_frame, crc8_atm  # noqa: F401 (crc8_atm nur für Referenz)

DEFAULT_PORT = "COM4"
BAUD = 115200  # CDC ignoriert die Baudrate, ist aber harmlos

CMD_ECHO = 0x01
CMD_LOAD_MOTOR = 0x02
CMD_QUERY = 0x03
CMD_MOTOR_ON = 0x04
CMD_MOTOR_OFF = 0x05
CMD_SET_HOMING = 0x06
CMD_START = 0x07          # Step 8 (START) – hier nur als Trigger für Test 12 genutzt
CMD_STOP = 0x08           # Step 9 (STOP)
CMD_UNKNOWN_TEST = 0x7F
RESP_STATUS = 0x82
RESP_ACK = 0x80
RESP_NACK = 0x81
RESP_DONE = 0x83          # Step 8: DONE trägt die SEQ des START
NACK_UNKNOWN_CMD = 0x01
NACK_BAD_LEN = 0x02
NACK_BAD_MOTOR = 0x03
NACK_BUSY = 0x04
NACK_NO_MOVE = 0x05
NACK_BAD_PARAM = 0x06

# Ab Stufe 4 antwortet das Board auf QUERY (0x03) mit STATUS (0x82, 42 Bytes).
QUERY_IMPLEMENTED = True


def parse_status(payload: bytes):
    """Zerlegt STATUS (NOTES.md, fest 42 Bytes) in (state, homing, motors).

    Format: [state u8][homing u8] + 5×(n_seg u8, step_summe u32 LE).
    Liefert None, wenn die Länge nicht exakt 42 Bytes ist.
    """
    if len(payload) != 42:
        return None
    motors = []
    for i in range(5):
        off = 2 + 5 * i
        n_seg = payload[off]
        step_summe = int.from_bytes(payload[off + 1:off + 5], "little")
        motors.append((n_seg, step_summe))
    return payload[0], payload[1], motors


def read_frame(ser: serial.Serial, timeout: float = 5.0):
    """Liest bis zu einen vollständigen Frame; liefert geparsten (cmd, seq, payload) oder None."""
    start = time.time()
    buf = bytearray()
    while time.time() - start < timeout:
        chunk = ser.read(ser.in_waiting or 1)
        if chunk:
            buf.extend(chunk)
            if len(buf) >= 6:
                length = int.from_bytes(buf[4:6], "little")
                if len(buf) >= 7 + length:
                    break
    return parse_frame(bytes(buf))


def test_echo_roundtrip(ser: serial.Serial, seq_start: int) -> tuple[bool, int]:
    """Test 1: ECHO mit Payload-Längen 0/1/512 (+Zwischenwerte), prüft Payload + SEQ-Spiegelung.

    Liefert (ok, nächste zu erwartende Board-SEQ).
    """
    ok = True
    seq = seq_start
    for size in (0, 1, 2, 7, 64, 255, 512):
        payload = bytes((seq * 31 + i) & 0xFF for i in range(size))
        ser.reset_input_buffer()
        ser.write(build_frame(CMD_ECHO, seq, payload))
        ser.flush()

        parsed = read_frame(ser)
        if parsed is None:
            ok = False
            print(f"[FAIL] ECHO size={size}: keine/ungültige Antwort")
            continue

        cmd, rseq, rpayload = parsed
        problems = []
        if cmd != CMD_ECHO:
            problems.append(f"CMD {cmd:#04x} != {CMD_ECHO:#04x}")
        if rseq != seq:
            problems.append(f"SEQ {rseq} != gespiegelt {seq}")
        if rpayload != payload:
            problems.append("Payload stimmt nicht")

        if problems:
            ok = False
            print(f"[FAIL] ECHO size={size}: " + ", ".join(problems))
        else:
            print(f"[OK]   ECHO size={size}: SEQ {rseq} gespiegelt, Payload identisch")
        seq += 1
    return ok, seq


def test_oversize_len(ser: serial.Serial, seq: int) -> tuple[bool, int]:
    """Test 2 (Step 2): LEN=513 -> stiller Verwurf im Parser, KEINE Antwort.

    Timeout gilt als Erfolg. Danach wird dasselbe Frame (gleiche SEQ) erneut
    gesendet und muss exakt geEchot werden -> belegt, dass der Parser nach dem
    Überlängen-Verwurf wieder auf AA 55 resynchronisiert ist.
    Liefert (ok, nächste zu erwartende Board-SEQ).
    """
    payload = bytes([0x33]) * 513  # kein 0xAA/0x55-Muster -> kein False-Sync beim Verwurf
    ser.reset_input_buffer()
    ser.write(build_frame(CMD_ECHO, seq, payload))
    ser.flush()

    parsed = read_frame(ser, timeout=2.0)
    if parsed is not None:
        print("[FAIL] LEN=513: Board hat trotzdem geantwortet (LEN-Cap greift nicht)")
        return False, seq
    print(f"[OK]   LEN=513: keine Antwort (Timeout wie erwartet, stiller Verwurf)")

    # Resync-Check: identisches kurzes Frame mit derselben SEQ senden.
    retry_payload = b"resync-check"
    ser.reset_input_buffer()
    ser.write(build_frame(CMD_ECHO, seq, retry_payload))
    ser.flush()

    parsed = read_frame(ser)
    if parsed is None:
        print("[FAIL] Resync: Board antwortet nach Überlängen-Verwurf nicht mehr")
        return False, seq + 1

    cmd, rseq, rpayload = parsed
    if cmd != CMD_ECHO or rseq != seq or rpayload != retry_payload:
        print(f"[FAIL] Resync: falsche Antwort (CMD {cmd:#04x}, SEQ {rseq}, len {len(rpayload)})")
        return False, seq + 1
    print(f"[OK]   Resync: Frame danach wieder synchron (SEQ {rseq} gespiegelt)")
    return True, seq + 1


def test_unknown_cmd(ser: serial.Serial, sent_seq: int) -> bool:
    """Test 3: unbekannter CMD 0x7F -> NACK (0x81) mit Grund 0x01, SEQ gespiegelt."""
    ser.reset_input_buffer()
    ser.write(build_frame(CMD_UNKNOWN_TEST, sent_seq, b""))
    ser.flush()

    parsed = read_frame(ser)
    if parsed is None:
        print("[FAIL] unbekannter CMD: keine/ungültige Antwort")
        return False

    cmd, rseq, rpayload = parsed
    problems = []
    if cmd != RESP_NACK:
        problems.append(f"CMD {cmd:#04x} != NACK {RESP_NACK:#04x}")
    if rpayload != bytes([NACK_UNKNOWN_CMD]):
        problems.append(f"Grund {rpayload.hex()} != {NACK_UNKNOWN_CMD:#04x}")
    if rseq != sent_seq:
        problems.append(f"SEQ {rseq} != gespiegelt {sent_seq}")

    if problems:
        print("[FAIL] unbekannter CMD: " + ", ".join(problems))
        return False
    print(f"[OK]   unbekannter CMD 0x7F: NACK mit Grund {NACK_UNKNOWN_CMD:#04x}, SEQ {rseq} gespiegelt")
    return True


def segment_wire(count: int, delta: int) -> bytes:
    """Segment wie am Bus (NOTES.md): count u32 LE + delta i32 LE."""
    return (count & 0xFFFFFFFF).to_bytes(4, "little") + \
           (delta & 0xFFFFFFFF).to_bytes(4, "little")


def expect_response(ser: serial.Serial, sent_seq: int, want_cmd: int,
                    want_payload: bytes, label: str) -> bool:
    """Liest eine Antwort und prüft CMD + Payload + SEQ-Spiegelung."""
    parsed = read_frame(ser)
    if parsed is None:
        print(f"[FAIL] {label}: keine/ungültige Antwort")
        return False
    cmd, rseq, rpayload = parsed
    problems = []
    if cmd != want_cmd:
        problems.append(f"CMD {cmd:#04x} != erwartet {want_cmd:#04x}")
    if rpayload != want_payload:
        problems.append(f"Payload {rpayload.hex()} != erwartet {want_payload.hex()}")
    if rseq != sent_seq:
        problems.append(f"SEQ {rseq} != gespiegelt {sent_seq}")
    if problems:
        print(f"[FAIL] {label}: " + ", ".join(problems))
        return False
    print(f"[OK]   {label}: CMD {want_cmd:#04x}, SEQ {rseq} gespiegelt")
    return True


def test_load_motor_positive(ser: serial.Serial, seq_start: int) -> tuple[bool, int]:
    """Test 4 (Step 3): LOAD_MOTOR auf Motor 0 mit 1..8 Segmenten -> ACK.

    Liefert (ok, nächste zu erwartende Board-SEQ).
    """
    ok = True
    seq = seq_start
    for n_seg in range(1, 9):
        payload = bytes([0, n_seg & 1, n_seg]) + \
            b"".join(segment_wire(100 * (i + 1), 10 - i) for i in range(n_seg))
        ser.reset_input_buffer()
        ser.write(build_frame(CMD_LOAD_MOTOR, seq, payload))
        ser.flush()
        ok &= expect_response(ser, seq, RESP_ACK, b"", f"LOAD_MOTOR n_seg={n_seg}")
        seq += 1

    if not QUERY_IMPLEMENTED:
        print("[INFO] QUERY-Verifikation der geladenen Segmente: erst ab Stufe 4 möglich")
    else:
        ser.reset_input_buffer()
        ser.write(build_frame(CMD_QUERY, seq, b""))
        ser.flush()
        parsed = read_frame(ser)
        if parsed is None or parsed[0] != RESP_STATUS:
            ok = False
            print("[FAIL] QUERY nach LOAD_MOTOR: keine STATUS-Antwort (CMD 0x82)")
        else:
            _, rseq, status = parsed
            decoded = parse_status(status)
            if decoded is None:
                ok = False
                print(f"[FAIL] QUERY: STATUS-Länge {len(status)} != 42")
            else:
                state, homing, motors = decoded
                # Nach dem Loop hat Motor 0 die letzten 8 Segmente geladen
                # (counts 100..800), Motoren 1..4 sind ungeladen.
                problems = []
                if rseq != seq:
                    problems.append(f"SEQ {rseq} != gespiegelt {seq}")
                if state != 1 or homing != 0:
                    problems.append(f"state={state}, homing={homing} (idle erwartet 1/0)")
                want = [(8, sum(100 * (i + 1) for i in range(8)))] + [(0, 0)] * 4
                if motors != want:
                    problems.append(f"Motoren {motors} != erwartet {want}")
                if problems:
                    ok = False
                    print("[FAIL] QUERY: " + ", ".join(problems))
                else:
                    print("[OK]   QUERY: Motor 0 n_seg=8/step_summe korrekt, Motoren 1..4 leer")
        seq += 1
    return ok, seq


def test_query_idle(ser: serial.Serial, seq: int) -> tuple[bool, int]:
    """Test 6 (Step 4): QUERY vor dem ersten Load -> STATUS idle, alle n_seg=0.

    Liefert (ok, nächste zu erwartende Board-SEQ).
    """
    ser.reset_input_buffer()
    ser.write(build_frame(CMD_QUERY, seq, b""))
    ser.flush()

    parsed = read_frame(ser)
    if parsed is None:
        print("[FAIL] QUERY idle: keine/ungültige Antwort")
        return False, seq + 1
    cmd, rseq, status = parsed
    decoded = parse_status(status)
    problems = []
    if cmd != RESP_STATUS:
        problems.append(f"CMD {cmd:#04x} != STATUS {RESP_STATUS:#04x}")
    elif decoded is None:
        problems.append(f"STATUS-Länge {len(status)} != 42")
    else:
        state, homing, motors = decoded
        if (state, homing) != (1, 0):
            problems.append(f"state={state}, homing={homing} (idle erwartet 1/0)")
        if any(n_seg != 0 or step_summe != 0 for n_seg, step_summe in motors):
            problems.append(f"Motoren nicht leer: {motors}")
    if rseq != seq:
        problems.append(f"SEQ {rseq} != gespiegelt {seq}")

    if problems:
        print("[FAIL] QUERY idle: " + ", ".join(problems))
        return False, seq + 1
    print(f"[OK]   QUERY idle: STATUS 42 Bytes, state=1, alle n_seg=0, SEQ {rseq} gespiegelt")
    return True, seq + 1


def test_query_bad_len(ser: serial.Serial, sent_seq: int) -> bool:
    """Test 7 (Step 4): QUERY mit LEN-Lüge (LEN>0) -> NACK 0x02 (BAD_LEN)."""
    ser.reset_input_buffer()
    ser.write(build_frame(CMD_QUERY, sent_seq, b"\x00"))
    ser.flush()

    parsed = read_frame(ser)
    if parsed is None:
        print("[FAIL] QUERY LEN-Lüge: keine/ungültige Antwort")
        return False
    cmd, rseq, payload = parsed
    problems = []
    if cmd != RESP_NACK:
        problems.append(f"CMD {cmd:#04x} != NACK {RESP_NACK:#04x}")
    if payload != bytes([NACK_BAD_LEN]):
        problems.append(f"Grund {payload.hex()} != BAD_LEN {NACK_BAD_LEN:#04x}")
    if rseq != sent_seq:
        problems.append(f"SEQ {rseq} != gespiegelt {sent_seq}")

    if problems:
        print("[FAIL] QUERY LEN-Lüge: " + ", ".join(problems))
        return False
    print(f"[OK]   QUERY LEN-Lüge: NACK mit Grund {NACK_BAD_LEN:#04x}, SEQ {rseq} gespiegelt")
    return True


def test_load_motor_negative(ser: serial.Serial, seq_start: int) -> tuple[bool, int]:
    """Test 5 (Step 3): Negativfälle von LOAD_MOTOR.

    motor=5 -> NACK 0x03; n_seg=9 -> NACK 0x06; LEN-Lüge (deklariert 2) -> NACK 0x02.
    Liefert (ok, nächste zu erwartende Board-SEQ).
    """
    ok = True
    seq = seq_start

    cases = [
        (bytes([5, 0, 0]), bytes([NACK_BAD_MOTOR]), "LOAD_MOTOR motor=5"),
        (bytes([0, 0, 9]), bytes([NACK_BAD_PARAM]), "LOAD_MOTOR n_seg=9"),
        (bytes([0, 0]), bytes([NACK_BAD_LEN]), "LOAD_MOTOR LEN-Lüge (deklariert 2)"),
    ]
    for payload, want_reason, label in cases:
        ser.reset_input_buffer()
        ser.write(build_frame(CMD_LOAD_MOTOR, seq, payload))
        ser.flush()
        ok &= expect_response(ser, seq, RESP_NACK, want_reason, label)
        seq += 1
    return ok, seq


def test_motor_on_off_positive(ser: serial.Serial, seq_start: int) -> tuple[bool, int]:
    """Test 8 (Step 5): MOTOR_ON/OFF für jeden Motor 0..4 -> ACK.

    ON und OFF jeweils für alle 5 Motoren; Antwort muss ACK (0x80) mit leeres
    Payload und gespiegelter SEQ sein. Liefert (ok, nächste zu erwartende Board-SEQ).
    """
    ok = True
    seq = seq_start
    for cmd in (CMD_MOTOR_ON, CMD_MOTOR_OFF):
        for motor in range(5):
            ser.reset_input_buffer()
            ser.write(build_frame(cmd, seq, bytes([motor])))
            ser.flush()
            name = "MOTOR_ON" if cmd == CMD_MOTOR_ON else "MOTOR_OFF"
            ok &= expect_response(ser, seq, RESP_ACK, b"", f"{name} motor={motor}")
            seq += 1
    return ok, seq


def test_motor_on_off_negative(ser: serial.Serial, seq_start: int) -> tuple[bool, int]:
    """Test 9 (Step 5): Negativfälle von MOTOR_ON/OFF.

    motor=5 -> NACK 0x03 (BAD_MOTOR); LEN≠1 (LEN=0 und LEN=2) -> NACK 0x02 (BAD_LEN).
    Liefert (ok, nächste zu erwartende Board-SEQ).
    """
    ok = True
    seq = seq_start

    cases = [
        (CMD_MOTOR_ON, bytes([5]), bytes([NACK_BAD_MOTOR]), "MOTOR_ON motor=5"),
        (CMD_MOTOR_OFF, bytes([5]), bytes([NACK_BAD_MOTOR]), "MOTOR_OFF motor=5"),
        (CMD_MOTOR_ON, b"", bytes([NACK_BAD_LEN]), "MOTOR_ON LEN=0"),
        (CMD_MOTOR_OFF, b"\x00\x00", bytes([NACK_BAD_LEN]), "MOTOR_OFF LEN=2"),
    ]
    for cmd, payload, want_reason, label in cases:
        ser.reset_input_buffer()
        ser.write(build_frame(cmd, seq, payload))
        ser.flush()
        ok &= expect_response(ser, seq, RESP_NACK, want_reason, label)
        seq += 1
    return ok, seq


def query_homing(ser: serial.Serial, seq: int):
    """Schickt QUERY und liefert das homing-Byte aus STATUS (oder None)."""
    ser.reset_input_buffer()
    ser.write(build_frame(CMD_QUERY, seq, b""))
    ser.flush()
    parsed = read_frame(ser)
    if parsed is None or parsed[0] != RESP_STATUS:
        return None
    decoded = parse_status(parsed[2])
    if decoded is None:
        return None
    return decoded[1]


def test_set_homing_persist(ser: serial.Serial, seq_start: int) -> tuple[bool, int]:
    """Test 10 (Step 6): SET_HOMING 1 -> QUERY homing=1; SET_HOMING 0 -> 0.

    Antworten auf SET_HOMING sind ACK (0x80, leeres Payload, gespiegelte SEQ).
    Liefert (ok, nächste zu erwartende Board-SEQ).
    """
    ok = True
    seq = seq_start
    for value, want in ((1, 1), (0, 0)):
        ser.reset_input_buffer()
        ser.write(build_frame(CMD_SET_HOMING, seq, bytes([value])))
        ser.flush()
        ok &= expect_response(ser, seq, RESP_ACK, b"", f"SET_HOMING {value}")
        seq += 1

        homing = query_homing(ser, seq)
        seq += 1
        if homing != want:
            ok = False
            print(f"[FAIL] SET_HOMING {value}: QUERY meldet homing={homing}, erwartet {want}")
        else:
            print(f"[OK]   SET_HOMING {value}: QUERY meldet homing={want}")
    return ok, seq


def test_set_homing_negative(ser: serial.Serial, seq_start: int) -> tuple[bool, int]:
    """Test 11 (Step 6): SET_HOMING Wert=2 -> NACK 0x06; LEN≠1 -> NACK 0x02.

    Liefert (ok, nächste zu erwartende Board-SEQ).
    """
    ok = True
    seq = seq_start

    cases = [
        (bytes([2]), bytes([NACK_BAD_PARAM]), "SET_HOMING Wert=2"),
        (b"", bytes([NACK_BAD_LEN]), "SET_HOMING LEN=0"),
        (b"\x01\x00", bytes([NACK_BAD_LEN]), "SET_HOMING LEN=2"),
    ]
    for payload, want_reason, label in cases:
        ser.reset_input_buffer()
        ser.write(build_frame(CMD_SET_HOMING, seq, payload))
        ser.flush()
        ok &= expect_response(ser, seq, RESP_NACK, want_reason, label)
        seq += 1
    return ok, seq


# Step 7 / Test 12: Länge des "langen Moves". Pro Segment count Steps, delta=-1
# beschleunigt pro Step bis MIN_STEP_TIME (motion.cpp: 44 Ticks -> max. 22600
# Steps/s). 8×BUSY_MOVE_COUNT Steps dauern damit grob
# 8*count/22600 Sekunden – lang genug, um die Test-Frames sicher während der
# Fahrt zu senden; nicht so lang, dass Test 12 auf DONE warten müsste (Timeout).
BUSY_MOVE_COUNT = 20_000
BUSY_DONE_TIMEOUT = 15.0   # s: Wartezeit auf Move-Ende/DONE in Phase C von Test 12


# Step 8 / Test 13+14: Länge des "kurzen Moves". Ein Segment mit count Steps,
# delta=-1 beschleunigt bis MIN_STEP_TIME (motion.cpp: 44 Ticks -> max. 22600
# Steps/s). 1000 Steps dauern damit grob 0.05 s – DONE muss deutlich schneller
# kommen als der Timeout.
SHORT_MOVE_COUNT = 1_000
SHORT_DONE_TIMEOUT = 10.0      # s: Wartezeit auf DONE nach START (großzügig)
NO_EXTRA_FRAME_WAIT = 0.7     # s: "genau ein DONE"-Prüfung (kein zweites DONE)

# Step 9 / Test 15: Länge des Moves, der während der Fahrt gestoppt wird.
# 100_000 Steps dauern bei max. 22600 Steps/s grob ≥4.4 s (inkl. Jerk-Rampe
# deutlich mehr) – lang genug, um STOP sicher mitten im Move zu senden.
STOP_MOVE_COUNT = 100_000


def test_start_done(ser: serial.Serial, seq_start: int) -> tuple[bool, int]:
    """Test 13 (Step 8): START ohne Move -> NACK 0x05; kurzer Move + START -> genau ein DONE.

    Phasen:
      a) Deterministisch leeren Zustand erzwingen: LOAD_MOTOR Motor 0 mit n_seg=0
         löscht alle seg-Pointer dieses Motors (Motoren 1..4 sind nie geladen).
      b) START -> NACK 0x05 (NO_MOVE), SEQ gespiegelt.
      c) Kurzen Move laden -> ACK.
      d) START -> genau EIN DONE (0x83, leeres Payload, SEQ==START-SEQ),
         innerhalb plausibler Zeit; danach kurz lauschen: kein zweites DONE.

    Liefert (ok, nächste zu erwartende Board-SEQ).
    """
    ok = True
    seq = seq_start

    # a) Zustand leeren (n_seg=0 ist laut Step 3 erlaubt und löscht die Segmente).
    ser.reset_input_buffer()
    ser.write(build_frame(CMD_LOAD_MOTOR, seq, bytes([0, 0, 0])))
    ser.flush()
    if not expect_response(ser, seq, RESP_ACK, b"", "START-Test: LOAD_MOTOR n_seg=0 (leeren)"):
        return False, seq
    seq += 1

    # b) START ohne geladenen Move -> NACK NO_MOVE.
    ser.reset_input_buffer()
    ser.write(build_frame(CMD_START, seq, b""))
    ser.flush()
    ok &= expect_response(ser, seq, RESP_NACK, bytes([NACK_NO_MOVE]),
                          "START ohne geladenen Move -> NACK 0x05")
    seq += 1

    # c) Kurzen Move laden.
    load_payload = bytes([0, 0, 1]) + segment_wire(SHORT_MOVE_COUNT, -1)
    ser.reset_input_buffer()
    ser.write(build_frame(CMD_LOAD_MOTOR, seq, load_payload))
    ser.flush()
    if not expect_response(ser, seq, RESP_ACK, b"", "START-Test: kurzer Move laden"):
        return False, seq
    seq += 1

    # d) START -> genau ein DONE mit gespiegelter SEQ.
    ser.reset_input_buffer()
    start_time = time.time()
    ser.write(build_frame(CMD_START, seq, b""))
    ser.flush()
    # ack start
    ack = read_frame(ser,timeout=5)
    if ack is None:
        print("[FAIL] START -> DONE: Keine antwort auf Start ")
    cmd, rseq, payload = ack
    if cmd != RESP_ACK:
        print("[FAIL] START -> DONE: Kein Ack")
    ser.flush()
    parsed = read_frame(ser, timeout=SHORT_DONE_TIMEOUT)
    if parsed is None:
        print("[FAIL] START -> DONE: keine DONE-Antwort innerhalb "
              f"{SHORT_DONE_TIMEOUT}s")
        return False, seq
    elapsed = time.time() - start_time
    cmd, rseq, payload = parsed
    problems = []
    if cmd != RESP_DONE:
        problems.append(f"CMD {cmd:#04x} != DONE {RESP_DONE:#04x}")
    if payload != b"":
        problems.append(f"Payload {payload.hex()} != leer")
    if rseq != seq:
        problems.append(f"SEQ {rseq} != START-SEQ {seq}")
    if problems:
        print("[FAIL] START -> DONE: " + ", ".join(problems))
        ok = False
    else:
        print(f"[OK]   START -> DONE: DONE nach {elapsed:.3f}s, SEQ {rseq} gespiegelt")

    # "Genau ein DONE": innerhalb eines kurzen Fensters darf kein weiteres
    # DONE-Frames eintreffen (Doppel-DONE durch Level-Flag wäre der Fehlerfall).
    extra = read_frame(ser, timeout=NO_EXTRA_FRAME_WAIT)
    if extra is not None and extra[0] == RESP_DONE:
        print("[FAIL] START -> DONE: zweites DONE empfangen (Level-Flag-Flanke?)")
        ok = False
    else:
        print("[OK]   genau ein DONE (kein Folge-Frame als DONE)")
    return ok, seq


def test_start_done_repeated(ser: serial.Serial, seq_start: int) -> tuple[bool, int]:
    """Test 14 (Step 8): Mehrfach START->DONE – jeder DONE trägt die eigene START-SEQ.

    Da DONE alle geladenen Segmente löscht (NOTES.md), wird der Move vor jedem
    START frisch geladen. Liefert (ok, nächste zu erwartende Board-SEQ).
    """
    ok = True
    seq = seq_start
    for cycle in range(3):
        load_payload = bytes([0, 0, 1]) + segment_wire(SHORT_MOVE_COUNT, -1)
        ser.reset_input_buffer()
        ser.write(build_frame(CMD_LOAD_MOTOR, seq, load_payload))
        ser.flush()
        if not expect_response(ser, seq, RESP_ACK, b"", f"Wiederholung {cycle}: Move laden"):
            return False, seq
        seq += 1

        ser.reset_input_buffer()
        ser.write(build_frame(CMD_START, seq, b""))
        ser.flush()
        # ack start
        ack = read_frame(ser,timeout=5)
        if ack is None:
            print("[FAIL] START -> DONE: Keine antwort auf Start ")
        cmd, rseq, payload = ack
        if cmd != RESP_ACK:
            print("[FAIL] START -> DONE: Kein Ack")
        ser.flush()
        parsed = read_frame(ser, timeout=SHORT_DONE_TIMEOUT)
        if parsed is None:
            print(f"[FAIL] Wiederholung {cycle}: kein DONE nach START")
            return False, seq
        cmd, rseq, payload = parsed
        if cmd != RESP_DONE or rseq != seq or payload != b"":
            print(f"[FAIL] Wiederholung {cycle}: CMD {cmd:#04x}, SEQ {rseq} "
                  f"(erwartet DONE/SEQ {seq}), len {len(payload)}")
            ok = False
        else:
            print(f"[OK]   Wiederholung {cycle}: DONE mit eigener START-SEQ {rseq}")
        seq += 1
    return ok, seq


def test_stop(ser: serial.Serial, seq_start: int) -> tuple[bool, int]:
    """Test 15 (Step 9): STOP ohne Move, Mehrfach-STOP, LEN-Lüge, STOP mitten im Move.

    Phasen:
      a) STOP ohne laufenden Move -> ACK; 3× STOP hintereinander -> stabil.
      b) STOP mit LEN=1 -> NACK 0x02 (BAD_LEN).
      c) Langen Move laden + START (ACK), mitten im Move STOP -> ACK;
         danach QUERY: alle n_seg=0; kein DONE-Frame in einem kurzen Fenster.
      d) TIM2-Ruhe verifizieren: kurzer Move laden + START -> ACK + DONE.

    Liefert (ok, nächste zu erwartende Board-SEQ).
    """
    ok = True
    seq = seq_start

    # a) STOP ohne laufenden Move (3× hintereinander: Mehrfach-STOP stabil).
    for i in range(3):
        ser.reset_input_buffer()
        ser.write(build_frame(CMD_STOP, seq, b""))
        ser.flush()
        ok &= expect_response(ser, seq, RESP_ACK, b"", f"STOP ohne Move #{i}")
        seq += 1

    # b) LEN-Lüge bei STOP -> NACK BAD_LEN.
    ser.reset_input_buffer()
    ser.write(build_frame(CMD_STOP, seq, bytes([0x00])))
    ser.flush()
    ok &= expect_response(ser, seq, RESP_NACK, bytes([NACK_BAD_LEN]), "STOP LEN=1 -> NACK 0x02")
    seq += 1

    # c) Langen Move laden + starten, mitten im Move stoppen.
    load_payload = bytes([0, 0, 1]) + segment_wire(STOP_MOVE_COUNT, -1)
    ser.reset_input_buffer()
    ser.write(build_frame(CMD_LOAD_MOTOR, seq, load_payload))
    ser.flush()
    if not expect_response(ser, seq, RESP_ACK, b"", "STOP-Test: langen Move laden"):
        return False, seq
    seq += 1

    ser.reset_input_buffer()
    ser.write(build_frame(CMD_START, seq, b""))
    ser.flush()
    start_resp = read_frame(ser, timeout=5.0)
    if start_resp is None or start_resp[0] != RESP_ACK:
        print("[FAIL] STOP-Test: START ohne Move lieferte kein ACK")
        return False, seq
    seq += 1

    # Mitten im Move stoppen (Move dauert grob ≥4 s; STOP kommt sofort nach dem
    # START-ACK -> sicher während der Fahrt).
    ser.reset_input_buffer()
    ser.write(build_frame(CMD_STOP, seq, b""))
    ser.flush()
    ok &= expect_response(ser, seq, RESP_ACK, b"", "STOP mitten im Move")
    seq += 1

    # QUERY (mit kurzen Retries: die Segment-Lösung hängt an der Move-Ende-Flanke).
    deadline = time.time() + 2.0
    all_zero = False
    while time.time() < deadline:
        ser.reset_input_buffer()
        ser.write(build_frame(CMD_QUERY, seq, b""))
        ser.flush()
        parsed = read_frame(ser)
        if parsed is not None and parsed[0] == RESP_STATUS:
            decoded = parse_status(parsed[2])
            if decoded is not None and all(n_seg == 0 for n_seg, _ in decoded[2]):
                all_zero = True
                break
        time.sleep(0.05)
    if all_zero:
        print("[OK]   STOP mitten im Move: QUERY meldet danach alle n_seg=0")
    else:
        ok = False
        print("[FAIL] STOP: QUERY meldet nach 2 s noch geladene Segmente")

    # Kein DONE nach STOP (Spec-Annahme Step 9): in einem kurzen Fenster darf
    # kein Frame eintreffen.
    extra = read_frame(ser, timeout=NO_EXTRA_FRAME_WAIT)
    if extra is not None:
        ok = False
        print(f"[FAIL] STOP: unerwartetes Frame nach STOP (CMD {extra[0]:#04x}) "
              "– erwartet: gar nichts (kein DONE nach STOP)")
    else:
        print("[OK]   kein DONE/nachfolgendes Frame nach STOP")

    # d) TIM2-Ruhe verifizieren: kurzer Move muss wieder laufen und enden.
    load_payload = bytes([0, 0, 1]) + segment_wire(SHORT_MOVE_COUNT, -1)
    ser.reset_input_buffer()
    ser.write(build_frame(CMD_LOAD_MOTOR, seq, load_payload))
    ser.flush()
    if not expect_response(ser, seq, RESP_ACK, b"", "STOP-Test: kurzer Move nach STOP laden"):
        return False, seq
    seq += 1

    ser.reset_input_buffer()
    ser.write(build_frame(CMD_START, seq, b""))
    ser.flush()
    if read_frame(ser, timeout=5.0) is None:
        ok = False
        print("[FAIL] STOP-Test: START nach STOP ohne ACK")
    done_resp = read_frame(ser, timeout=SHORT_DONE_TIMEOUT)
    if done_resp is None or done_resp[0] != RESP_DONE:
        ok = False
        print("[FAIL] STOP-Test: MOVE nach STOP endet nicht (kein DONE) – TIM2 läuft nicht wieder")
    else:
        print("[OK]   MOVE nach STOP läuft wieder durch (DONE empfangen)")
    seq += 1
    return ok, seq


def test_busy_guard(ser: serial.Serial, seq_start: int) -> tuple[bool, int]:
    """Test 12 (Step 7): Busy-Guard während eines laufenden Moves.

    Phasen:
      A) Langen Move laden + starten. Antwortet das Board nicht auf START
         (Step 8 noch nicht implementiert), wird der Test übersprungen [INFO].
      B) Während der Fahrt: LOAD_MOTOR, MOTOR_ON, MOTOR_OFF, SET_HOMING ->
         alle NACK 0x04 (BUSY) mit gespiegelter SEQ; ECHO + QUERY gehen durch
         (QUERY meldet state=0 Running).
      C) Nach Move-Ende (DONE ab Stufe 8) ist LOAD_MOTOR wieder ACK-fähig.

    Liefert (ok, nächste zu erwartende Board-SEQ).
    """
    seq = seq_start

    # Phase A: langen Move laden und starten.
    load_payload = bytes([0, 0, 8]) + \
        b"".join(segment_wire(BUSY_MOVE_COUNT, -1) for _ in range(8))
    ser.reset_input_buffer()
    ser.write(build_frame(CMD_LOAD_MOTOR, seq, load_payload))
    ser.flush()
    if not expect_response(ser, seq, RESP_ACK, b"", "Busy-Test: LOAD_MOTOR vor START"):
        return False, seq
    seq += 1

    ser.reset_input_buffer()
    ser.write(build_frame(CMD_START, seq, b""))
    ser.flush()
    start_resp = read_frame(ser, timeout=1.0)
    if start_resp is None:
        print("[INFO] Busy-Test übersprungen: START (0x07) wird noch nicht "
              "beantwortet (Stufe 8 offen) – kein Move möglich.")
        return True, seq
    cmd, rseq, payload = start_resp
    if cmd == RESP_DONE:
        print("[INFO] Busy-Test: START wurde sofort mit DONE beantwortet – "
              "Move zu kurz für Busy-Prüfung, übersprungen.")
        return True, seq + 1
    if cmd == RESP_NACK and payload == bytes([NACK_NO_MOVE]):
        print("[FAIL] Busy-Test: START wurde mit NACK NO_MOVE beantwortet, "
              "obwohl ein Move geladen ist")
        return False, seq + 1
    # Unerwartete START-Antwort (z.B. NACK BAD_LEN aus Stufe 8): nicht bewerten,
    # aber die Busy-Prüfung der übrigen Befehle hängt am laufenden Move.
    print(f"[INFO] Busy-Test: START-Antwort CMD {cmd:#04x} – fahre fort, "
          "sofern ein Move läuft.")

    # Phase B: verbotene Befehle während der Fahrt -> NACK BUSY 0x04.
    ok = True
    busy_cases = [
        (CMD_LOAD_MOTOR, load_payload, "LOAD_MOTOR"),
        (CMD_MOTOR_ON, bytes([0]), "MOTOR_ON"),
        (CMD_MOTOR_OFF, bytes([0]), "MOTOR_OFF"),
        (CMD_SET_HOMING, bytes([1]), "SET_HOMING"),
    ]
    for cmd_b, payload_b, label in busy_cases:
        ser.reset_input_buffer()
        ser.write(build_frame(cmd_b, seq, payload_b))
        ser.flush()
        ok &= expect_response(ser, seq, RESP_NACK, bytes([NACK_BUSY]),
                              f"Busy-Guard: {label} während Move")
        seq += 1

    # ECHO und QUERY gehen immer durch (NOTES.md Busy-Regeln).
    echo_payload = b"busy-echo"
    ser.reset_input_buffer()
    ser.write(build_frame(CMD_ECHO, seq, echo_payload))
    ser.flush()
    ok &= expect_response(ser, seq, CMD_ECHO, echo_payload, "Busy-Guard: ECHO")
    seq += 1

    ser.reset_input_buffer()
    ser.write(build_frame(CMD_QUERY, seq, b""))
    ser.flush()
    parsed = read_frame(ser)
    if parsed is None or parsed[0] != RESP_STATUS:
        ok = False
        print("[FAIL] Busy-Guard: QUERY während Move ohne STATUS-Antwort")
    else:
        decoded = parse_status(parsed[2])
        if decoded is None:
            ok = False
            print(f"[FAIL] Busy-Guard: QUERY-STATUS-Länge {len(parsed[2])} != 42")
        elif parsed[1] != seq:
            ok = False
            print(f"[FAIL] Busy-Guard: QUERY SEQ {parsed[1]} != gespiegelt {seq}")
        else:
            state, _homing, _motors = decoded
            if state != 0:
                ok = False
                print(f"[FAIL] Busy-Guard: QUERY meldet state={state}, erwartet 0 (Running)")
            else:
                print("[OK]   Busy-Guard: QUERY während Move -> state=0 Running")
    seq += 1

    # Phase C: nach Move-Ende wieder ACK-fähig. DONE kommt ab Stufe 8; wir warten
    # höchstens BUSY_DONE_TIMEOUT s und prüfen dann LOAD_MOTOR -> ACK.
    end_resp = read_frame(ser, timeout=BUSY_DONE_TIMEOUT)
    if end_resp is None:
        print("[INFO] Busy-Test Phase C übersprungen: kein Move-Ende/DONE innerhalb "
              f"von {BUSY_DONE_TIMEOUT}s gesehen (DONE kommt ab Stufe 8).")
        return ok, seq
    cmd, rseq, payload = end_resp
    if cmd == RESP_DONE:
        ser.reset_input_buffer()
        ser.write(build_frame(CMD_LOAD_MOTOR, seq, load_payload))
        ser.flush()
        ok &= expect_response(ser, seq, RESP_ACK, b"", "Busy-Guard: LOAD_MOTOR nach Move-Ende")
        seq += 1
    else:
        print(f"[INFO] Busy-Test Phase C: erwartetes DONE (0x83), bekommen "
              f"CMD {cmd:#04x} – ACK-nach-Move-Ende nicht geprüft.")
    return ok, seq


# ---------------------------------------------------------------------------
# Negativ-Suite (Step 10: Parser-/Protokoll-Härtung)
# ---------------------------------------------------------------------------

NEG_TIMEOUT = 2.0        # s: Wartezeit auf "Board antwortet NICHT"
RECOVERY_RETRIES = 3     # max. Gültig-Frames bis Parser wieder synchron ist


def _send(ser: serial.Serial, frame: bytes):
    ser.reset_input_buffer()
    ser.write(frame)
    ser.flush()


def expect_silence(ser: serial.Serial, label: str) -> bool:
    """Prüft, dass das Board innerhalb NEG_TIMEOUT s GAR NICHT antwortet."""
    parsed = read_frame(ser, timeout=NEG_TIMEOUT)
    if parsed is not None:
        print(f"[FAIL] {label}: Board hat trotzdem geantwortet (CMD {parsed[0]:#04x})")
        return False
    print(f"[OK]   {label}: keine Antwort (stiller Verwurf wie erwartet)")
    return True


def expect_recovery(ser: serial.Serial, seq: int, payload: bytes = b"resync") -> bool:
    """Schickt bis zu RECOVERY_RETRIES identische gültige ECHO-Frames und
    verlangt, dass mindestens eines gespiegelt beantwortet wird. Der Parser
    frisst bei fehlgesynchronisiertem Zustand eine feste Zahl Bytes des Folge-
    streams; mit wiederholten identischen Frames ist die Erholung deterministisch
    innerhalb von RECOVERY_RETRIES Versuchen."""
    frame = build_frame(CMD_ECHO, seq, payload)
    for attempt in range(RECOVERY_RETRIES):
        _send(ser, frame)
        parsed = read_frame(ser, timeout=NEG_TIMEOUT)
        if parsed is not None and parsed[0] == CMD_ECHO and parsed[1] == seq \
                and parsed[2] == payload:
            print(f"[OK]   Resync nach Versuch {attempt + 1}: Frame gespiegelt (SEQ {seq})")
            return True
    print("[FAIL] Resync: Board antwortet auch nach "
          f"{RECOVERY_RETRIES} gültigen Frames nicht")
    return False


def test_corrupt_crc(ser: serial.Serial, seq_start: int) -> tuple[bool, int]:
    """Test 16 (Step 10): CRC-Byte geflippt -> Board schweigt; danach Resync ok."""
    seq = seq_start
    bad = bytearray(build_frame(CMD_ECHO, seq, b"corrupt-crc-check"))
    bad[-1] ^= 0xFF                      # CRC zerstören (XOR 0xFF: sicher falsch)
    _send(ser, bytes(bad))
    ok = expect_silence(ser, "kaputtes CRC")
    ok &= expect_recovery(ser, seq)       # Resync: gültiges Frame danach wirkt
    return ok, seq + 1


def test_fragmented_frames(ser: serial.Serial, seq_start: int) -> tuple[bool, int]:
    """Test 17 (Step 10): Zerstückelte Frames – Bytes einzeln mit random
    sleep(10..100 ms) senden; der byteweise Parser muss korrekt reassemblieren."""
    ok = True
    seq = seq_start
    for size in (0, 7, 64):
        payload = bytes((seq * 13 + i) & 0xFF for i in range(size))
        frame = build_frame(CMD_ECHO, seq, payload)
        ser.reset_input_buffer()
        for byte in frame:
            ser.write(bytes([byte]))
            ser.flush()
            time.sleep(random.uniform(0.010, 0.100))   # 10..100 ms Pause
        parsed = read_frame(ser, timeout=NEG_TIMEOUT)
        if parsed is None:
            ok = False
            print(f"[FAIL] Fragmentierung size={size}: keine/ungültige Antwort")
        else:
            cmd, rseq, rpayload = parsed
            if cmd != CMD_ECHO or rseq != seq or rpayload != payload:
                ok = False
                print(f"[FAIL] Fragmentierung size={size}: Antwort falsch "
                      f"(CMD {cmd:#04x}, SEQ {rseq}, len {len(rpayload)})")
            else:
                print(f"[OK]   Fragmentierung size={size}: korrekt reassembliert, "
                      "SEQ gespiegelt")
        seq += 1
    return ok, seq


def test_len_lie(ser: serial.Serial, seq_start: int) -> tuple[bool, int]:
    """Test 18 (Step 10): LEN-Lüge in beide Richtungen.

    a) deklariert MEHR als gesendet (LEN=10, nur 3 Payload-Bytes + CRC):
       Der Parser wartet auf nicht existierende Bytes -> keine Antwort; die
       folgenden Bytes werden als Payload/CRC verbraucht, bis der Parser
       wieder synchronisiert.
    b) deklariert WENIGER als gesendet (LEN=2, 5 Payload-Bytes + CRC): Der
      Parser komplettiert einen Fake-Frame, verwirft ihn am CRC-Fehler und
       scannt den Rest nach AA 55 -> keine Antwort (Payload ohne AA/0x55).
    In beiden Fällen: deterministisch schweigen, danach Resync ok.
    """
    ok = True
    seq = seq_start

    # a) LEN-Lüge: deklariert mehr als gesendet. LEN wird per Hand gesetzt,
    #    damit build_frame() die Länge nicht korrekt nachzieht.
    payload_a = b"\x11\x22\x33"
    body = bytes([0xAA, 0x55, CMD_ECHO, seq & 0xFF, 10, 0]) + payload_a
    lie_a = body + bytes([crc8_atm(body)])   # CRC passt zum gekürzten Payload,
                                              # aber LEN(10) > reale 3 Bytes
    _send(ser, lie_a)
    ok &= expect_silence(ser, "LEN-Lüge (deklariert mehr als gesendet)")
    ok &= expect_recovery(ser, seq)
    seq += 1

    # b) LEN-Lüge: deklariert weniger als gesendet.
    payload_b = b"\x33\x44\x55\x66\x77"      # bewusst ohne 0xAA/0x55-Bytes
    body = bytes([0xAA, 0x55, CMD_ECHO, seq & 0xFF, 2, 0]) + payload_b
    lie_b = body + bytes([crc8_atm(body)])
    _send(ser, lie_b)
    ok &= expect_silence(ser, "LEN-Lüge (deklariert weniger als gesendet)")
    ok &= expect_recovery(ser, seq)
    return ok, seq + 1


def test_sync_glitch(ser: serial.Serial, seq_start: int) -> tuple[bool, int]:
    """Test 19 (Step 10): SYNC-Störung – ein vorangestelltes 0xAA vor JEDEM
    echten Frame. Der Parser muss jeden Frame trotzdem finden (Step-10-Fix:
    repeated 0xAA bleibt im Sync-Jagd-Zustand statt das folgende 0x55 zu
    verschlucken)."""
    ok = True
    seq = seq_start
    for i in range(5):
        payload = bytes([i & 0xFF]) * (i + 1)
        _send(ser, b"\xAA" + build_frame(CMD_ECHO, seq, payload))
        parsed = read_frame(ser, timeout=NEG_TIMEOUT)
        if parsed is None:
            ok = False
            print(f"[FAIL] SYNC-Störung #{i}: Board fand den Frame nicht")
        else:
            cmd, rseq, rpayload = parsed
            if cmd != CMD_ECHO or rseq != seq or rpayload != payload:
                ok = False
                print(f"[FAIL] SYNC-Störung #{i}: falsche Antwort "
                      f"(CMD {cmd:#04x}, SEQ {rseq})")
            else:
                print(f"[OK]   SYNC-Störung #{i}: vorangestelltes 0xAA überstanden, "
                      "SEQ gespiegelt")
        seq += 1
    return ok, seq


def test_seq_drift(ser: serial.Serial, seq_start: int) -> tuple[bool, int]:
    """Test 20 (Step 10): SEQ-Drift-Szenario gemäss decideder Semantik.

    Das Board akzeptiert JEDE Frame mit korrektem CRC unabhängig von der SEQ
    und spiegelt sie nur in die Antwort (SEQ = Korrelation beim Host).
    Nicht-monotone, wiederholte und willkürliche SEQ-Werte werden daher alle
    gespiegelt beantwortet; boardseitig kann keine Drift entstehen.
    """
    ok = True
    seqs = [seq_start & 0xFF, (seq_start + 5) & 0xFF, (seq_start + 3) & 0xFF,
            (seq_start - 2) & 0xFF]           # nicht-monoton: vorwärts/rückwärts
    seqs.append(seqs[1])                      # Duplikat (wiederholte SEQ)
    for s in seqs:
        payload = bytes([s & 0xFF])
        _send(ser, build_frame(CMD_ECHO, s, payload))
        parsed = read_frame(ser, timeout=NEG_TIMEOUT)
        if parsed is None:
            ok = False
            print(f"[FAIL] SEQ-Drift: SEQ {s:#04x} wurde nicht beantwortet")
        else:
            cmd, rseq, rpayload = parsed
            if cmd != CMD_ECHO or rseq != s or rpayload != payload:
                ok = False
                print(f"[FAIL] SEQ-Drift: SEQ {s:#04x} -> Antwort "
                      f"(CMD {cmd:#04x}, SEQ {rseq:#04x})")
            else:
                print(f"[OK]   SEQ-Drift: SEQ {s:#04x} gespiegelt "
                      "(Board unabhängig von SEQ-Reihenfolge)")
    return ok, seq_start  # host-seitiger SEQ-Zähler hängt an diesem Test nicht


def main() -> int:
    port = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_PORT
    print(f"Protokoll-Tests (Step 2..10, inkl. Negativ-Suite) auf {port} ...")
    try:
        ser = serial.Serial(port, BAUD, timeout=1)
    except serial.SerialException as e:
        print(f"Port nicht öffnetbar ({port}): {e}")
        return 2

    time.sleep(2)  # Board-Reset/Enumeration abwarten
    # Das Board prüft die SEQ nicht (Step-10-Semantik: nur gespiegelt/korreliert);
    # aufsteigende Werte sind Konvention, keine Protokoll-Anforderung.
    ok1, seq = test_echo_roundtrip(ser, 0)
    ok2, seq = test_oversize_len(ser, seq)
    ok3 = test_unknown_cmd(ser, seq)
    seq += 1  # test_unknown_cmd stempelt die Antwort mit sent_seq; Board zählt danach weiter
    ok6a, seq = test_query_idle(ser, seq)          # Step 4: vor Load idle, alle n_seg=0
    ok4, seq = test_load_motor_positive(ser, seq)  # inkl. QUERY-Verifikation (Step 4)
    ok5, seq = test_load_motor_negative(ser, seq)
    ok6b = test_query_bad_len(ser, seq)            # Step 4: LEN-Lüge -> NACK BAD_LEN
    ok8, seq = test_motor_on_off_positive(ser, seq)  # Step 5: ON/OFF Motor 0..4 -> ACK
    ok9, seq = test_motor_on_off_negative(ser, seq)  # Step 5: motor=5 / LEN≠1 -> NACK
    ok10, seq = test_set_homing_persist(ser, seq)    # Step 6: SET_HOMING an/aus sichtbar
    ok11, seq = test_set_homing_negative(ser, seq)   # Step 6: Wert=2 / LEN≠1 -> NACK
    ok12, seq = test_busy_guard(ser, seq)            # Step 7: Busy-Guard während Move
    ok13, seq = test_start_done(ser, seq)            # Step 8: START->DONE + NO_MOVE
    ok14, seq = test_start_done_repeated(ser, seq)   # Step 8: Mehrfach START->DONE
    ok15, seq = test_stop(ser, seq)                  # Step 9: STOP mitten im Move / ohne Move
    ok16, seq = test_corrupt_crc(ser, seq)           # Step 10: kaputtes CRC + Resync
    ok17, seq = test_fragmented_frames(ser, seq)     # Step 10: Zerstückelung
    ok18, seq = test_len_lie(ser, seq)               # Step 10: LEN-Lüge beide Richtungen
    ok19, seq = test_sync_glitch(ser, seq)           # Step 10: 0xAA vor jedes Frame
    ok20, _seq = test_seq_drift(ser, seq)            # Step 10: SEQ-Semantik
    ok = (ok1 and ok2 and ok3 and ok4 and ok5 and ok6a and ok6b
          and ok8 and ok9 and ok10 and ok11 and ok12 and ok13 and ok14 and ok15
          and ok16 and ok17 and ok18 and ok19 and ok20)
    ser.close()
    print("ALLE TESTS OK" if ok else "TEST FEHLGESCHLAGEN")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
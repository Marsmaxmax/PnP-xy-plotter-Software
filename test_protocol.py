"""Protokoll-Tests für Step 2 (ECHO final).

CRC-/Frame-Funktionen werden aus main.py importiert (nicht doppelt implementiert):
  crc8_atm(), build_frame(), parse_frame()

Tests:
  Test 1: ECHO-Roundtrip (Payload-Längen 0, 1, 2, 7, 64, 255, 512) – prüft SEQ-Spiegelung.
          Antwort muss CMD 0x01 mit gleichem Payload und gespiegelter SEQ sein.
  Test 2: LEN=513 -> Board antwortet GAR NICHT (stiller Verwurf + Resync).
          Timeout gilt als Erfolg; danach wird dasselbe Frame (gleiche SEQ) erneut
          gesendet und muss beantwortet werden (Resync funktioniert).
  Test 3: unbekannter CMD (0x7F) -> Antwort 0x81 (NACK) mit Grund 0x01 (UNKNOWN_CMD).

SEQ-Consistency: Das Board verwirft Frames mit falschem SEQ (rx_expected zählt
sequenziell ab 0). Alle Tests verwenden daher durchgereichte, aufsteigende SEQ-Werte.

Voraussetzung: Board läuft mit aktueller Firmware, Port korrekt (argv[1] oder DEFAULT_PORT).
"""
import sys
import time
import serial

# Wiederverwendung statt Doppel-Implementierung (siehe main.py-Kopfdaten):
from main import build_frame, parse_frame, crc8_atm  # noqa: F401 (crc8_atm nur für Referenz)

DEFAULT_PORT = "COM4"
BAUD = 115200  # CDC ignoriert die Baudrate, ist aber harmlos

CMD_ECHO = 0x01
CMD_UNKNOWN_TEST = 0x7F
RESP_NACK = 0x81
NACK_UNKNOWN_CMD = 0x01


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


def main() -> int:
    port = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_PORT
    print(f"Protokoll-Tests (Step 1) auf {port} ...")
    try:
        ser = serial.Serial(port, BAUD, timeout=1)
    except serial.SerialException as e:
        print(f"Port nicht öffnetbar ({port}): {e}")
        return 2

    time.sleep(2)  # Board-Reset/Enumeration abwarten
    # SEQ-Werte müssen sequenziell sein (Board erwartet aufsteigende SEQ ab 0).
    ok1, seq = test_echo_roundtrip(ser, 0)
    ok2, seq = test_oversize_len(ser, seq)
    ok3 = test_unknown_cmd(ser, seq)
    ok = ok1 and ok2 and ok3
    ser.close()
    print("ALLE TESTS OK" if ok else "TEST FEHLGESCHLAGEN")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
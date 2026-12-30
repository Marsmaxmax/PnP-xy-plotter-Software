"""Protokoll-Tests für Step 1 (CMD-Dispatch-Gerüst).

CRC-/Frame-Funktionen werden aus main.py importiert (nicht doppelt implementiert):
  crc8_atm(), build_frame(), parse_frame()

Tests:
  Test 1: ECHO-Roundtrip (Payload-Längen 1..512) – prüft SEQ-Spiegelung.
          Antwort muss CMD 0x01 mit gleichem Payload und gespiegelter SEQ sein.
  Test 2: unbekannter CMD (0x7F) -> Antwort 0x81 (NACK) mit Grund 0x01 (UNKNOWN_CMD).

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


def test_echo_roundtrip(ser: serial.Serial) -> bool:
    """Test 1: ECHO mit Payload-Längen 1..n, prüft Payload + SEQ-Spiegelung."""
    ok = True
    seq = 0
    for size in (1, 2, 7, 64, 255, 512):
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
    return ok


def test_unknown_cmd(ser: serial.Serial) -> bool:
    """Test 2: unbekannter CMD 0x7F -> NACK (0x81) mit Grund 0x01, SEQ gespiegelt."""
    ser.reset_input_buffer()
    sent_seq = 42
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
    ok = test_echo_roundtrip(ser) and test_unknown_cmd(ser)
    ser.close()
    print("ALLE TESTS OK" if ok else "TEST FEHLGESCHLAGEN")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
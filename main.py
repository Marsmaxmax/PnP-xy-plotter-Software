"""Protokoll-Test für USB-CDC Framing.

Frame: 0xAA 0x55 | cmd u8 | seq u8 | len u16 LE | payload[len] | crc u8
CRC:   Poly 0x07, Init 0, Bits LSB-first (identisch zu App/Src/frame_crc.cpp).

Nutzung:
    python main.py            # nutzt DEFAULT_PORT unten
    python main.py COM3
"""
import sys
import time
import serial

DEFAULT_PORT = "COM4"
BAUD = 115200  # CDC ignoriert die Baudrate, ist aber harmlos

CMD_ECHO = 0x01
CMD_ECHO_REPLY = 0x81


def crc8_atm(data: bytes) -> int:
    """Identische Logik wie crc8_atm() in frame_crc.cpp."""
    crc = 0
    for byte in data:
        for _ in range(8):
            if ((crc >> 7) ^ (byte & 0x01)) != 0:
                crc = ((crc << 1) ^ 0x07) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
            byte >>= 1
    return crc


def build_frame(cmd: int, seq: int, payload: bytes) -> bytes:
    body = bytes([0xAA, 0x55, cmd, seq & 0xFF,
                  len(payload) & 0xFF, (len(payload) >> 8) & 0xFF]) + payload
    return body + bytes([crc8_atm(body)])


def parse_frame(frame: bytes):
    """Liefert (cmd, seq, payload) oder None bei CRC-Fehler."""
    if len(frame) < 7 or frame[0] != 0xAA or frame[1] != 0x55:
        return None
    body_len = 6 + int.from_bytes(frame[4:6], "little")
    if len(frame) < body_len + 1:
        return None
    crc = crc8_atm(frame[:body_len])
    if crc != frame[body_len]:
        return None
    length = int.from_bytes(frame[4:6], "little")
    return frame[2], frame[3], frame[6:6 + length]


def run_test(port: str) -> bool:
    ser = serial.Serial(port, BAUD, timeout=1)
    time.sleep(2)

    tests = {
        "einfach":     b"Hello STM32",
        "alle Bytes":  bytes(range(256)),
        "Nullen":      b"\x00" * 64,
        "max payload": bytes((i % 251) for i in range(512)),
    }

    ok = True
    seq = 0
    for name, payload in tests.items():
        ser.reset_input_buffer()
        ser.write(build_frame(CMD_ECHO, seq, payload))
        ser.flush()

        start = time.time()
        received = bytearray()
        # Antwort einlesen bis Frame komplett (mind. Header+Payload+CRC) oder Timeout
        while time.time() - start < 5.0:
            chunk = ser.read(ser.in_waiting or 1)
            if chunk:
                received.extend(chunk)
                # Prüfen ob ein vollständiger Frame drin ist
                if len(received) >= 7:
                    length = int.from_bytes(received[4:6], "little")
                    if len(received) >= 7 + length:
                        break

        parsed = parse_frame(bytes(received[:7 + (int.from_bytes(received[4:6], "little") if len(received) >= 6 else 0)]))
        if parsed is None:
            ok = False
            print(f"[FAIL] {name}: kein gültiger Frame ({len(received)} Bytes erhalten)")
            continue

        cmd, rseq, rpayload = parsed
        if rpayload != payload:
            ok = False
            print(f"[FAIL] {name}: Payload stimmt nicht (gesendet {len(payload)}, empfangen {len(rpayload)})")
        elif rseq != seq:
            ok = False
            print(f"[FAIL] {name}: SEQ falsch (erwartet {seq}, erhalten {rseq})")
        else:
            print(f"[OK]   {name}: {len(payload)} Bytes, SEQ {rseq}, CRC ok")
        seq += 1

    # Negativtest: kaputtes CRC muss verworfen werden (keine Antwort)
    ser.reset_input_buffer()
    bad = bytearray(build_frame(CMD_ECHO, seq, b"corrupt test"))
    bad[-1] ^= 0xFF                      # CRC zerstören
    ser.write(bytes(bad))
    ser.flush()
    time.sleep(0.5)
    resp = ser.in_waiting
    if resp == 0:
        print("[OK]   kaputtes CRC: Board hat Frame verworfen (keine Antwort)")
    else:
        ok = False
        print(f"[FAIL] kaputtes CRC: Board antwortete trotzdem ({resp} Bytes)")

    ser.close()
    return ok


if __name__ == "__main__":
    port = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_PORT
    print(f"Framing-Test auf {port} ...")
    try:
        success = run_test(port)
    except serial.SerialException as e:
        print(f"Port nicht öffnetbar ({port}): {e}")
        sys.exit(2)
    print("ALLE TESTS OK" if success else "TEST FEHLGESCHLAGEN")
    sys.exit(0 if success else 1)
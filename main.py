"""Echo-Test für USB-CDC: sendet Bytes, prüft ob das Board sie zurückspiegelt.

Nutzung:
    python main.py            # nutzt DEFAULT_PORT unten
    python main.py COM3       # Port als Argument
"""
import sys
import time
import serial

DEFAULT_PORT = "COM4"
BAUD = 115200  # CDC ignoriert die Baudrate, ist aber harmlos


def run_test(port: str) -> bool:
    ser = serial.Serial(port, BAUD, timeout=1)
    time.sleep(2)  # Board hat Zeit, sich zu setzen

    tests = {
        "einfach":       b"Hello STM32",
        "alle Bytes":    bytes(range(256)),
        "Nullen":        b"\x00" * 64,
        "groesser RX":   bytes((i % 251) for i in range(2000)),  # > Ringpuffer-Antwortpfad
    }

    ok = True
    for name, data in tests.items():
        ser.reset_input_buffer()
        ser.write(data)
        ser.flush()

        start = time.time()
        received = bytearray()
        while len(received) < len(data) and time.time() - start < 5.0:
            chunk = ser.read(ser.in_waiting or 1)
            if chunk:
                received.extend(chunk)

        if bytes(received[:len(data)]) == data:
            print(f"[OK]   {name}: {len(data)} Bytes echoen korrekt")
        else:
            ok = False
            print(f"[FAIL] {name}: gesendet {len(data)}, erhalten {len(received)}"
                  + ("" if len(received) < len(data) else f", erste Abweichung bei {next(i for i,(a,b) in enumerate(zip(bytes(received),data)) if a!=b)}"))

    ser.close()
    return ok


if __name__ == "__main__":
    port = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_PORT
    print(f"Echo-Test auf {port} ...")
    try:
        success = run_test(port)
    except serial.SerialException as e:
        print(f"Port nicht oeffnetbar ({port}): {e}")
        sys.exit(2)
    print("ALLE TESTS OK" if success else "TEST FEHLGESCHLAGEN")
    sys.exit(0 if success else 1)
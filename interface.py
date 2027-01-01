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
CMD_LOAD_MOTOR = 0x02
CMD_QUERY = 0x03
CMD_MOTOR_ON = 0x04
CMD_MOTOR_OFF = 0x05
CMD_SET_HOMING = 0x06
CMD_START = 0x07          # Step 8 (START) – hier nur als Trigger für Test 12 genutzt
CMD_STOP = 0x08           # Step 9 (STOP)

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

def build_frame(cmd: int, seq: int, payload: bytes = b"") -> bytes:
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



class usb_interface:
    def __init__(self, PORT = DEFAULT_PORT, BAUDRATE = BAUD):
        self.port = PORT
        self.baud = BAUDRATE
        self.ser = serial.Serial(self.port, self.baud)
        self.seq = 0
        self.move_done = True
        self.move_seq = None   # None = kein Move pending (nicht 0! seq wrappt auf 0)

    def sendFrame(self, cmd, payload=b""):
        self.waitForDone()
        self.seq = (self.seq + 1) & 0xFF 
        self.ser.reset_input_buffer()
        self.ser.write(build_frame(cmd, self.seq, payload or b""))
        self.ser.flush()
    

    def waitForDone(self):
        if not self.ser.in_waiting: return False
        data = read_frame(self.ser)
        if data == None: return
        cmd, seq, payload = data
        if seq == self.move_seq:
            self.move_done = True
            self.move_seq = None
    
    def waitForACK(self) -> bool:
        if self.checkAnswer(RESP_ACK) == None: return False
        return True
    
    def checkAnswer(self, expectedAnswer)-> bytes:
        data = self.waitForData()
        if data == None: return False
        cmd, payload = data
        
        if cmd != expectedAnswer:
            return None
        return payload

    def waitForData(self) -> tuple[int, bytes]:
        """Wartet auf den Frame mit SEQ == self.seq (die Antwort auf die letzte Anfrage).

        DONE-Frames (SEQ == move_seq) werden konsumiert (move_done=True), aber
        NICHT zurückgegeben – sie sind keine Antwort. Stale/andere Frames werden
        verworfen, bis TIMEOUT abläuft. Liefert (cmd, payload) oder None.
        """
        deadline = time.time() + 5.0
        while time.time() < deadline:
            data = read_frame(self.ser)
            if data == None: continue          # Timeout -> neu versuchen bis Deadline
            cmd, seq, payload = data
            if seq == self.move_seq:
                self.move_done = True
                self.move_seq = None
                continue                        # DONE konsumiert, weiterwarten
            if seq != self.seq:
                continue                          # Stale Frame -> ignorieren
            return cmd, payload
        return None


    def echo(self, payload) -> bool:
        self.sendFrame(CMD_ECHO, bytes([payload]))

    @staticmethod
    def _seg_payload(segments) -> bytes:
        """Baut LOAD_MOTOR-Payload-Ende: n_seg u8 + je Segment count u32 LE + delta i32 LE.

        segments: Liste/Tuple von (count, delta)-Paaren, z.B. [(1000, -1), ...]
        """
        out = bytearray([len(segments) & 0xFF])
        for count, delta in segments:
            out += int(count).to_bytes(4, "little", signed=False)
            out += int(delta).to_bytes(4, "little", signed=True)
        return bytes(out)

    def loadMotor(self, idx: int, dir: int = 0, segments=()) -> bool:
        """LOAD_MOTOR (0x02): motor u8, dir u8, n_seg u8, n_seg x Segment.

        segments: Python-Liste von (count, delta)-Tupeln, z.B. [(1000, -1), (500, 1)]
        Wire-Format siehe NOTES.md (Segment = count u32 LE + delta i32 LE).
        """
        if idx > 4:
            return False
        payload = bytes([idx, dir & 0xFF]) + self._seg_payload(segments)
        self.sendFrame(CMD_LOAD_MOTOR, payload)
        return self.waitForACK()

    def query(self):
        """QUERY (0x03) -> STATUS-Payload oder None bei Timeout.

        Payload-Layout (siehe NOTES.md, feste 42 Bytes):
          [state u8][homing u8] + 5x(n_seg u8, step_summe u32 LE)
        Liefert dict: {"state": int, "homing": int,
                       "n_seg": [..5], "step_summen": [..5]} oder None.
        """
        self.sendFrame(CMD_QUERY)
        payload = self.waitForData()
        if payload is None:
            return None
        cmd, data = payload
        if cmd != RESP_STATUS or len(data) < 42:
            return None
        state, homing = data[0], data[1]
        n_seg, step_summen = [], []
        for i in range(5):
            off = 2 + i * 5
            n_seg.append(data[off])
            step_summen.append(int.from_bytes(data[off + 1:off + 5], "little"))
        return {"state": state, "homing": homing,
                "n_seg": n_seg, "step_summen": step_summen}

    def isBusy(self) -> bool:
        """True wenn ein Move aktiv ist (state==0 Running), False wenn ready.

        Nutzt QUERY/STATUS. Bei Timeout/keinem STATUS-Frame: True (vorsichtig –
        lieber busy als kaputt-fahrr). state-Semantik siehe NOTES.md:
        0=Running, 1=Done/Idle, 2=Homed.
        """
        status = self.query()
        if status is None:
            return True
        return status["state"] == 0

    def awaitMoveEnd(self, timeout: float = 30.0) -> bool:
        """Blockiert bis ein DONE-Frame (SEQ == move_seq) ankommt.

        True = DONE gesehen (move_done=True, move_seq=None).
        False = Timeout abgelaufen ohne DONE.
        """
        if self.move_seq is None:      # kein Move pending -> nichts zu erwarten
            return True
        deadline = time.time() + timeout
        while time.time() < deadline:
            data = read_frame(self.ser)
            if data == None: continue          # Timeout -> weiter bis Deadline
            cmd, seq, payload = data
            if seq == self.move_seq:
                self.move_done = True
                self.move_seq = None
                return True
            # andere Frames (z.B. späte ACKs) verwerfen
        return False

    def enableMotor(self, idx:int) -> bool:
        if idx > 4: return False
        self.sendFrame(CMD_MOTOR_ON, bytes([idx]))
        return self.waitForACK()

    def disableMotor(self, idx:int) -> bool:
        if idx > 4: return False
        self.sendFrame(CMD_MOTOR_OFF, bytes([idx]))
        return self.waitForACK()

    def setHoming(self, enabled: int) -> bool:
        """SET_HOMING (0x06): Payload = 1 Byte (0x01 an / 0x00 aus)."""
        self.sendFrame(CMD_SET_HOMING, bytes([enabled & 0xFF]))
        return self.waitForACK()

    def startMove(self) -> bool:
        """START (0x07): sendet und registriert die MOVE-SEQ für DONE-Korrelation.

        Rückgabe True = Frame gesendet (keine Antwort erwartet – erste Antwort ist
        erst der DONE, wenn alle Motoren fertig sind). False = idx/seq ungültig.
        """
        self.seq = (self.seq + 1) & 0xFF
        self.ser.reset_input_buffer()
        self.ser.write(build_frame(CMD_START, self.seq, b""))
        self.ser.flush()
        self.move_seq = self.seq      # DONE wird über diese SEQ identifiziert
        return self.waitForACK()

    def stopMove(self) -> bool:
        """STOP (0x08): bricht laufenden Move ab und löscht geladene Segmente.

        geht immer durch (kein Busy-Guard). Pendentes DONE-Flag wird verworfen,
        da nach STOP kein DONE kommt.
        """
        self.seq = (self.seq + 1) & 0xFF
        self.ser.reset_input_buffer()
        self.ser.write(build_frame(CMD_STOP, self.seq, b""))
        self.ser.flush()
        self.move_seq = None           # kein DONE nach STOP erwartet
        return self.waitForACK()

    def emptyMoveQueue(self):
        """Löscht geladene Segmente: LOAD_MOTOR mit n_seg=0 für alle 5 Motoren.

        Kein eigenes Protokoll-Kommando – nutzt LOAD_MOTOR (0x02) mit dir=0,
        segments=[] -> Board legt keine Segmente ab (motion.cpp: seg[0]==nullptr
        => Motor sofort done)."""
        for idx in range(5):
            self.loadMotor(idx, 0, [])
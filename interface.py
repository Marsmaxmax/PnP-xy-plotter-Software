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

    def sendFrame(self, cmd, payload=b""):
        self.seq = (self.seq + 1) & 0xFF 
        self.ser.reset_input_buffer()
        self.ser.write(build_frame(cmd, self.seq, payload))
        self.ser.flush()
    
        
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
        data = read_frame(self.ser)
        if data == None: return False
        cmd, seq, payload = data
        if seq != self.seq:
            return None        
        return cmd, payload


    def echo(self, payload) -> bool:
        self.sendFrame(CMD_ECHO, bytes([payload]))

    # def loadMotor(self, idx, seq): #TODO

    # def query(self): #TODO

    def enableMotor(self, idx:int) -> bool:
        if idx > 4: return False
        self.sendFrame(CMD_MOTOR_ON, bytes([idx]))
        return self.waitForACK()

    def disableMotor(self, idx:int) -> bool:
        if idx > 4: return False
        self.sendFrame(CMD_MOTOR_OFF, bytes([idx]))
        return self.waitForACK()

    # def setHoming(self, homing): #TODO

    # def startMove(self): #TODO

    # def stopMove(self): #TODO

    # def emptyMoveQueue(self) #TODO
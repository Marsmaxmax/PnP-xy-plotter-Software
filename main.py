import serial
import struct
import time

# --- Konfiguration & Protokoll ---
HEADER = b'\xAA\x55'
CMD_MOVE = 1
CMD_CAN_FORWARD = 2
CMD_ACK = 3
CMD_NACK = 4

TIMER_HZ = 100000  # TIM7 @ 100 kHz
MAX_STEP_RATE = 22600
MIN_STEP_TIME = TIMER_HZ // MAX_STEP_RATE  # Ganzzahlig: 4 ticks

# --- S-Kurve Generator (Host) ---
def generate_s_curve(total_steps, max_speed, accel, jerk):
    """
    Generiert ein S-Kurven-Profil mit maximal 8 Segmenten.
    Alle Werte in Festkomma-Arithmetik passend zur Firmware.
    
    delta > 0 = bremsen (längeres Intervall)
    delta < 0 = beschleunigen (kürzeres Intervall)
    """
    if total_steps <= 0:
        return []

    # Analytische Berechnung der Phasenlängen
    # t_acc = accel / jerk (Zeit bis zur ersten Stützstelle)
    # v_max_reach = max_speed
    # d_acc = 0.5 * accel * t_acc^2 + accel * t_acc * t_ramp? 
    # Einfacher: Wir berechnen die Schritte für eine perfekte S-Kurve.
    
    # Phasen: j (Jerk) -> a (Accel) -> j (-j) -> v_const -> j (j) -> a (Accel) -> j (-j)
    # Aber wir haben max 8 Segmente. Wir vereinfachen auf:
    # A1, A2, C, D1, D2. Max 5 Segmente pro Motor.
    
    t_ramp = accel / jerk
    d_ramp = 0.5 * accel * t_ramp**2
    
    # Prüfen ob max_speed erreicht wird
    if d_ramp * 2 > total_steps:
        # Dreiecksprofil (max speed nicht erreichbar)
        t_total = (2 * total_steps / accel)**0.5
        t_half = t_total / 2
        
        segs = []
        # Beschleunigen
        v_end = accel * t_half
        segs.append(_make_segment(total_steps // 2, 0, v_end))
        # Abbremsen
        segs.append(_make_segment(total_steps - (total_steps // 2), v_end, 0))
        return segs

    # Normale S-Kurve (Trapez mit Rampen)
    t_const = (total_steps - d_ramp * 2) / max_speed
    
    segs = []
    
    # 1. A1: Jerk + -> Accel aufsteigend
    segs.append(_make_segment(int(round(d_ramp)), 0, accel * t_ramp))
    
    # 2. A2: Jerk 0 -> Accel konstant bis max_speed
    d_const = 0.5 * (accel * t_ramp + max_speed) * t_ramp - d_ramp # Falsch. 
    # Korrektur: Schritte in A2 = v_mid * t_ramp? Nein.
    # Wir nutzen die Geschwindigkeit am Ende von A1 als Start für A2.
    v1 = accel * t_ramp
    v2 = max_speed
    
    # Schritte in konstanter Beschleunigung: (v2^2 - v1^2) / (2 * accel)
    d_const_acc = (v2**2 - v1**2) / (2 * accel)
    
    if d_const_acc > 0:
        segs.append(_make_segment(int(round(d_const_acc)), v1, v2))
        
    # 3. C: Konstante Geschwindigkeit
    if t_const > 0:
        segs.append(_make_segment(int(round(t_const * max_speed)), max_speed, max_speed))
        
    # 4. D1: Jerk + -> Accel absteigend
    v3 = max_speed
    v4 = accel * t_ramp
    segs.append(_make_segment(int(round(d_const_acc)), v3, v4))
    
    # 5. D2: Jerk - -> Speed auf 0
    segs.append(_make_segment(total_steps - sum(s['steps'] for s in segs), v4, 0))
    
    return segs

def _make_segment(steps, v_start, v_end):
    """Berechnet das feste Delta für ein Segment basierend auf Start/End-Geschwindigkeit."""
    if steps <= 0: steps = 1
    
    # t_step = TIMER_HZ / speed
    # delta = t_step_end - t_step_start
    # Aber: Firmware addiert delta *schrittweise*. 
    # Wenn wir ein konstantes Delta pro Segment senden, approximieren wir die Kurve.
    # Das beste konstante Delta ist der Unterschied der Intervalle am Anfang und Ende des Segments?
    # Nein, besser: Wir nutzen das Delta, das nötig ist, um von v_start auf v_end zu kommen.
    
    t_start = TIMER_HZ / max(v_start, 0.1)
    t_end = TIMER_HZ / max(v_end, MIN_STEP_RATE)
    
    delta = int(round(t_end - t_start))
    
    return {'steps': steps, 'delta': delta}

def pack_move(motors):
    """
    motors: list of dicts { 'id': int, 'dir': bool, 'steps': int, 'max_speed': float, 'accel': float, 'jerk': float }
    """
    payload = bytes([len(motors)])
    
    for m in motors:
        segs = generate_s_curve(m['steps'], m['max_speed'], m['accel'], m['jerk'])
        
        payload += struct.pack('<B B', m['id'], 1 if m['dir'] else 0)
        payload += struct.pack('<B', len(segs))
        
        for s in segs:
            # steps (int32), delta (int16)
            payload += struct.pack('<i h', s['steps'], s['delta'])
            
    return HEADER + bytes([CMD_MOVE]) + payload

# --- Test & Kommunikation ---
if __name__ == "__main__":
    port = "COM4"  # Anpassen!
    ser = serial.Serial(port, 115200, timeout=1)
    time.sleep(2)
    
    print("Warte auf Board...")
    while not ser.in_waiting:
        time.sleep(0.1)
        
    # Test Move: 1000 Steps, Motor 0
    motors = [
        { 'id': 0, 'dir': True, 'steps': 1000, 'max_speed': 200.0, 'accel': 500.0, 'jerk': 1000.0 }
    ]
    
    pkt = pack_move(motors)
    print(f"Sende Move: {len(pkt)} Byte")
    ser.write(pkt)
    
    # Antwort lesen
    resp = ser.read(ser.in_waiting or 64)
    if resp:
        print(f"Aktuelle Antwort: {resp.hex()}")
    else:
        print("Keine Antwort.")

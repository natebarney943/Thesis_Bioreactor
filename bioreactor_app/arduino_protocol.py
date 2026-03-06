def _actuator_prefix(actuator_idx: int)->bytes:
    return f"A{actuator_idx + 1}".encode("ascii", errors="ignore")

def send_single(ser, actuator_idx: int, cmd: str)->None:
    if not ser or not getattr(ser, "is_open", False): return
    ser.write(_actuator_prefix(actuator_idx))
    ser.write(cmd.encode('ascii', errors='ignore'))

def send_distance(ser, actuator_idx: int, dist: float)->None:
    if not ser or not getattr(ser, "is_open", False): return
    ser.write(_actuator_prefix(actuator_idx))
    ser.write(b'D'); ser.write(str(dist).encode('ascii', errors='ignore'))

def send_bpm(ser, actuator_idx: int, bpm: float)->None:
    if not ser or not getattr(ser, "is_open", False): return
    ser.write(_actuator_prefix(actuator_idx))
    ser.write(b'H'); ser.write(str(bpm).encode('ascii', errors='ignore'))

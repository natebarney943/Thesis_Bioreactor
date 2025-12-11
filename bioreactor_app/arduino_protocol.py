def send_single(ser, cmd: str)->None:
    if not ser or not getattr(ser, "is_open", False): return
    ser.write(cmd.encode('ascii', errors='ignore'))

def send_distance(ser, dist: float)->None:
    if not ser or not getattr(ser, "is_open", False): return
    ser.write(b'D'); ser.write(str(dist).encode('ascii', errors='ignore'))

def send_bpm(ser, bpm: float)->None:
    if not ser or not getattr(ser, "is_open", False): return
    ser.write(b'H'); ser.write(str(bpm).encode('ascii', errors='ignore'))

class PumpDriver:
    def __init__(self, ser=None): self.ser = ser
    def attach(self, ser): self.ser = ser
    def is_ready(self)->bool: return bool(self.ser and getattr(self.ser, "is_open", False))
    def send_raw(self, text:str):
        if not self.is_ready(): return
        self.ser.write((text+'\r').encode('ascii', errors='ignore'))
    def start_forward(self): self.send_raw('X81C+')
    def start_reverse(self): self.send_raw('X81C-')
    def stop(self): self.send_raw('X81!')
    def set_steps(self, steps:int): self.send_raw(f'X81E{int(steps)}')

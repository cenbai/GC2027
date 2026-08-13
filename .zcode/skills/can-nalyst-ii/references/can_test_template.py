"""
CAN Nalyst-II + ZDT Motor Test Template
Copy and modify this file for your tests.
Run with 32-bit Python: /tmp/python32/python.exe this_script.py
"""
import ctypes, time, sys

DLL_PATH = 'D:/USB_CAN TOOL/ControlCAN.dll'
CAN_ID = 0x0100  # (addr=1 << 8) | packet=0

# --- Structures ---
class CFG(ctypes.Structure):
    _fields_ = [('AccCode', ctypes.c_uint), ('AccMask', ctypes.c_uint),
                ('R', ctypes.c_uint), ('Filter', ctypes.c_ubyte),
                ('T0', ctypes.c_ubyte), ('T1', ctypes.c_ubyte), ('Mode', ctypes.c_ubyte)]

class OBJ(ctypes.Structure):
    _fields_ = [('ID', ctypes.c_uint), ('TS', ctypes.c_uint),
                ('TF', ctypes.c_ubyte), ('ST', ctypes.c_ubyte),
                ('RF', ctypes.c_ubyte), ('EF', ctypes.c_ubyte),
                ('DL', ctypes.c_ubyte), ('D', ctypes.c_ubyte * 8),
                ('Re', ctypes.c_ubyte * 3)]

# --- Config: default 500Kbps ---
# For 25K: T0=0x12, T1=0x1C
# For 125K: T0=0x03, T1=0x1C
INIT_CFG = CFG(0, 0xFFFFFFFF, 0, 0, 0x00, 0x1C, 0)

class CANNalyst:
    """CAN Nalyst-II controller for ZDT motors"""
    
    def __init__(self):
        self.dll = ctypes.CDLL(DLL_PATH)
    
    def open(self, dev_type=4, dev_idx=0, can_idx=0):
        self.dt = dev_type
        self.di = dev_idx
        self.ci = can_idx
        self.dll.VCI_CloseDevice(self.dt, self.di)
        time.sleep(0.2)
        ok = self.dll.VCI_OpenDevice(self.dt, self.di, 0)
        if not ok:
            raise RuntimeError("VCI_OpenDevice failed")
        self.dll.VCI_InitCAN(self.dt, self.di, self.ci, ctypes.byref(INIT_CFG))
        self.dll.VCI_StartCAN(self.dt, self.di, self.ci)
        time.sleep(0.3)
        self.dll.VCI_ClearBuffer(self.dt, self.di, self.ci)
        print(f"[CAN] Device opened, CAN ID=0x{CAN_ID:X}")
    
    def send(self, data):
        o = OBJ()
        o.ID = CAN_ID; o.EF = 1; o.DL = len(data)
        for i in range(len(data)):
            o.D[i] = data[i]
        self.dll.VCI_Transmit(self.dt, self.di, self.ci, ctypes.byref(o), 1)
    
    def recv(self, timeout_ms=300):
        r = OBJ()
        n = self.dll.VCI_Receive(self.dt, self.di, self.ci, ctypes.byref(r), 1, timeout_ms)
        if n > 0:
            return bytes(r.D[:r.DL])
        return None
    
    def txrx(self, data, delay=0.2):
        self.send(data)
        time.sleep(delay)
        return self.recv()
    
    def close(self):
        self.dll.VCI_CloseDevice(self.dt, self.di)
        print("[CAN] Device closed")
    
    def hex(self, data):
        return ' '.join(f'{b:02X}' for b in data) if data else '(无响应)'


# --- Main ---
if __name__ == '__main__':
    can = CANNalyst()
    try:
        can.open()
        
        print("\n=== ZDT电机测试 ===\n")
        
        # 1. Read voltage
        r = can.txrx(bytes([0x24, 0x6B]))
        print(f"[电压] {can.hex(r)}")
        if r and len(r) >= 3:
            v = (r[1] << 8) | r[2]
            print(f"  -> {v}mV = {v/1000:.2f}V")
        
        # 2. Read firmware version
        r = can.txrx(bytes([0x1F, 0x6B]))
        print(f"[版本] {can.hex(r)}")
        
        # 3. Read status
        r = can.txrx(bytes([0x3A, 0x6B]))
        print(f"[状态] {can.hex(r)}")
        
        # 4. Enable motor
        r = can.txrx(bytes([0xF3, 0xAB, 0x01, 0x00, 0x6B]))
        print(f"[使能] {can.hex(r)}")
        time.sleep(0.5)
        
        # 5. Speed control
        r = can.txrx(bytes([0xF6, 0x00, 0x00, 0xC8, 0x32, 0x00, 0x6B]))
        print(f"[正转200RPM] {can.hex(r)}")
        time.sleep(2)
        
        # 6. Read actual speed
        r = can.txrx(bytes([0x35, 0x6B]))
        print(f"[转速] {can.hex(r)}")
        if r and len(r) >= 4:
            speed = (r[2] << 8) | r[3]
            print(f"  -> {speed} RPM")
        
        # 7. Stop
        r = can.txrx(bytes([0xFE, 0x98, 0x00, 0x6B]))
        print(f"[停止] {can.hex(r)}")
        time.sleep(0.5)
        
        # 8. Position control: move 3200 pulses (1 rev @ 16 microsteps) CW @ 200RPM
        pulses = 3200
        r = can.txrx(bytes([0xFD, 0x00, 0x00, 0xC8, 0x32,
                          (pulses>>24)&0xFF, (pulses>>16)&0xFF,
                          (pulses>>8)&0xFF, pulses&0xFF,
                          0x01, 0x00, 0x6B]))
        print(f"[位置模式 1圈] {can.hex(r)}")
        
        # 9. Disable
        r = can.txrx(bytes([0xF3, 0xAB, 0x00, 0x00, 0x6B]))
        print(f"[失能] {can.hex(r)}")
        
    except Exception as e:
        print(f"错误: {e}")
    finally:
        can.close()

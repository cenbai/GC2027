"""Camera capability recovery and HELLO loss tests; no Maix hardware."""
import sys,types
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from app import detect_stream as mod,arm_uart,params
class Clock:
 now=100
 def monotonic(self):return self.now
class Detector:
 def __init__(self):self.calls=0;self.labels=['ring']
 def load(self):
  self.calls+=1
  if self.calls<=7:raise RuntimeError('injected model failure')
class Uart:
 calls=0
 def __init__(self,**kw):self.sent=[]
 def open(self):
  Uart.calls+=1
  if Uart.calls<=7:raise IOError('injected open failure')
 def send(self,kind,body=b''):self.sent.append(kind);return False
 def poll(self):pass
 def close(self):pass
c=Clock();old_time=mod.time;old_uart=arm_uart.ArmUart;old_det=params.DETECT_ENABLE;old_enable=params.UART_ENABLE
mod.time=c;arm_uart.ArmUart=Uart;params.DETECT_ENABLE=params.UART_ENABLE=True
try:
 d=mod.DetectOnly(show_display=False);d._detector=Detector()
 for i in range(7):d._recover_detector();c.now+=5;assert not d._detector_ready
 d._recover_detector();assert d._detector_ready and d._detector.calls==8
 for i in range(7):d._open_link();c.now+=1;assert d._uart is None
 d._open_link();assert d._uart is not None and not d._hello_acked
 for i in range(10):c.now+=1;d._hello()
 assert len(d._uart.sent)==11 # initial + retry even send false
 d._on_msg(arm_uart.MSG_HELLO_ACK,b'\x01',0);before=len(d._uart.sent);c.now+=100;d._hello();assert len(d._uart.sent)==before
 # step itself drives retries, not just standalone methods
 d._detector_ready=False;d._next_model_retry=0;d._uart=None;d._next_link_retry=0;d.step(None);assert d._detector_ready and d._uart is not None
finally:
 mod.time=old_time;arm_uart.ArmUart=old_uart;params.DETECT_ENABLE=old_det;params.UART_ENABLE=old_enable
print('PASS: model/UART >7 failures recover, retries run from step, HELLO loss retries until ACK')

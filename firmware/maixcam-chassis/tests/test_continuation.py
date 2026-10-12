"""Current-source bridge/sequence fault regressions; no hardware."""
import sys,time,threading
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from app import bridge,sequence,protocol
class Port:
 def __init__(self,fail=False,short=False):self.written=threading.Event();self.closed=False;self.fail=fail;self.short=short
 def write(self,frame):
  self.written.set()
  if self.fail:raise IOError("injected USB failure")
  return 1 if self.short else len(frame)
 def close(self):self.closed=True
for short in (False,True):
 b=bridge.Bridge();p=Port(fail=not short,short=short);b._ser=p;out=[]
 t=threading.Thread(target=lambda:out.append(b.send("MOVE",protocol.pack_move_to(1,2,10))),daemon=True);t.start();t.join(1)
 assert not t.is_alive() and out[0][0] is False and p.closed # used to deadlock
b=bridge.Bridge();p=Port();b._ser=p;out=[]
t=threading.Thread(target=lambda:out.append(b.send("CAL",protocol.pack_calibrate(1,2,0),timeout=100)),daemon=True);t.start();assert p.written.wait(1)
e=b.sequence_epoch();start=time.monotonic();b.send("STOP",protocol.pack_stop(),timeout=.05);t.join(1)
assert not t.is_alive() and time.monotonic()-start<1 and out[0][2]=="cancelled" and b.sequence_epoch()!=e
assert b.send("OLD",protocol.pack_move_to(1,2,10),expected_sequence_epoch=e)[2]=="cancelled"
class Clock:
 def __init__(self):self.now=0
 def time(self):return self.now
 def sleep(self,x):self.now+=x
class Fake:
 def __init__(self,c,change=None):self.c=c;self.epoch=0;self.change=change
 def sequence_epoch(self):return self.epoch
 def last_arrived(self):
  if self.change and self.c.now>31:self.epoch+=1
  return {"at":61,"reason":0} if self.c.now>61 and not self.change else None
old=sequence.time;c=Clock();sequence.time=c
try:
 f=Fake(c);assert sequence._wait_arrival(f,0,0)["reason"]==0 and c.now>60 # old 30s gate gone
 c.now=0;f=Fake(c,True)
 try:sequence._wait_arrival(f,0,0);raise AssertionError("STOP did not cancel")
 except sequence.SeqError:pass
finally:sequence.time=old
# BOOT clears stale arrival and invalidates accepted execution context.
b=bridge.Bridge();e=b.sequence_epoch();b.arrived={"at":1,"reason":0}
old_decode=bridge.protocol.parse_report
bridge.protocol.parse_report=lambda f:{"kind":"boot","reason":4,"seq":1}
try:b._on_report(b"")
finally:bridge.protocol.parse_report=old_decode
assert b.sequence_epoch()!=e and b.arrived is None
print("PASS: serial write failure/short write no deadlock, STOP interrupts 100s ACK wait, cancelled epoch blocks writes, >60s ARRIVED wait, explicit cancellation")

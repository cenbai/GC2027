#!/usr/bin/env python3
# 抓取任意 /dev/ttyACM* 节点，容错 USB 反复重枚举（ESP 崩溃重启循环）。
import serial, time, sys, glob

DURATION = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0
t0 = time.time()
end = t0 + DURATION
n = 0
last_open = None
while time.time() < end:
    devs = sorted(glob.glob("/dev/ttyACM*"))
    if not devs:
        time.sleep(0.1); continue
    dev = devs[0]
    if dev != last_open:
        sys.stderr.write("\n[grab] open %s\n" % dev); sys.stderr.flush()
        last_open = dev
    try:
        s = serial.Serial(dev, 115200, timeout=0.2)
        s.setDTR(False); s.setRTS(False)
    except Exception:
        time.sleep(0.1); continue
    # 这个设备存活期间持续读
    dev_end = time.time() + 3.0
    while time.time() < dev_end and time.time() < end:
        try:
            chunk = s.read(256)
        except Exception:
            break
        if chunk:
            ts = time.time() - t0
            sys.stdout.write("[%6.2fs] " % ts)
            sys.stdout.write(chunk.decode("utf-8", errors="replace"))
            if not chunk.endswith(b"\n"):
                sys.stdout.write("\n")
            sys.stdout.flush()
            n += len(chunk)
    try: s.close()
    except Exception: pass
sys.stderr.write("\n[grab] bytes=%d\n" % n)

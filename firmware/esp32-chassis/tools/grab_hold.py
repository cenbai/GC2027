#!/usr/bin/env python3
# ESP32-S3 的 USB-Serial/JTAG：主机打开串口时 DTR/RTS 跳变会触发 rst:0x15 复位。
# 本脚本只在 USB 重枚举后打开一次，之后永不关闭，避免自造复位。读错误时继续持有。
import serial, time, sys, glob

DURATION = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0
t0 = time.time()
end = t0 + DURATION
s = None
opened_dev = None
n = 0

while time.time() < end:
    if s is None:
        devs = sorted(glob.glob("/dev/ttyACM*"))
        if not devs:
            time.sleep(0.1); continue
        dev = devs[0]
        try:
            # 构造时不让 pyserial 断言 DTR/RTS：dsrdtr=None / rts=None 时
            # 默认仍会拉高。这里打开后立刻压低，仅接受这一次复位代价。
            s = serial.Serial(dev, 115200, timeout=0.3)
            s.setDTR(False); s.setRTS(False); s.setDSRDTR(False)
            opened_dev = dev
            sys.stderr.write("\n[grab] open %s (once, will hold)\n" % dev)
            sys.stderr.flush()
        except Exception:
            time.sleep(0.1); continue
    # 持有并读取，出错不关闭
    try:
        chunk = s.read(256)
    except Exception:
        time.sleep(0.05); continue
    if chunk:
        sys.stdout.write("[%6.2fs] " % (time.time() - t0))
        sys.stdout.write(chunk.decode("utf-8", errors="replace"))
        if not chunk.endswith(b"\n"):
            sys.stdout.write("\n")
        sys.stdout.flush()
        n += len(chunk)

if s:
    try: s.close()
    except Exception: pass
sys.stderr.write("\n[grab] bytes=%d dev=%s\n" % (n, opened_dev))

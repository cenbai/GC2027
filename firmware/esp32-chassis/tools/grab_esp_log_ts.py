#!/usr/bin/env python3
# 带相对时间戳抓取 ESP32-S3 /dev/ttyACM0，用于判断连接尝试后是否阻塞。
import serial, time, sys

PORT = "/dev/ttyACM0"
BAUD = 115200
DURATION = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0

for _ in range(40):
    try:
        s = serial.Serial(PORT, BAUD, timeout=0.2); break
    except Exception:
        time.sleep(0.25)
else:
    print("[grab] cannot open", PORT); sys.exit(1)

s.setDTR(False); s.setRTS(False)
t0 = time.time()
buf = b""
end = t0 + DURATION
while time.time() < end:
    try:
        chunk = s.read(256)
    except Exception:
        time.sleep(0.05); continue
    if chunk:
        buf += chunk
        # 按行输出并加相对秒戳
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            sys.stdout.write("[%6.2fs] " % (time.time() - t0))
            sys.stdout.write(line.decode("utf-8", errors="replace") + "\n")
            sys.stdout.flush()
# flush trailing
if buf:
    sys.stdout.write("[%6.2fs] " % (time.time() - t0))
    sys.stdout.write(buf.decode("utf-8", errors="replace") + "\n")
try: s.close()
except Exception: pass

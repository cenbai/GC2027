#!/usr/bin/env python3
# 通过 MaixCAM 持续读取 ESP32-S3 /dev/ttyACM0 串口输出。
# 容错：USB 重枚举、select 误报、多进程占用均忽略并继续。
import serial, time, sys, errno

PORT = "/dev/ttyACM0"
BAUD = 115200
DURATION = float(sys.argv[1]) if len(sys.argv) > 1 else 15.0

# 等待 USB 重枚举完成
for _ in range(40):
    try:
        s = serial.Serial(PORT, BAUD, timeout=0.2)
        break
    except Exception as e:
        time.sleep(0.25)
else:
    print("[grab] cannot open", PORT)
    sys.exit(1)

s.setDTR(False); s.setRTS(False)
end = time.time() + DURATION
n = 0
while time.time() < end:
    try:
        chunk = s.read(256)
    except Exception as e:
        # 多访问 / USB 暂时不可用，退避后重试
        time.sleep(0.05)
        continue
    if chunk:
        try:
            sys.stdout.write(chunk.decode("utf-8", errors="replace"))
            sys.stdout.flush()
            n += len(chunk)
        except Exception:
            pass
try:
    s.close()
except Exception:
    pass
sys.stderr.write("\n[grab] bytes=%d\n" % n)

#!/usr/bin/env python3
"""远端 ESP32 串口日志捕获脚本（由 maixcam_esp_flash.py log 上传执行）。

只读操作：打开 /dev/ttyACM0 读取串口数据并原样输出，不发送任何命令。

用法: python3 esp_log_capture.py [port] [baud] [duration]
  port      串口节点，默认 /dev/ttyACM0
  baud      波特率，默认 115200
  duration  抓取时长秒，0 = 持续监控直到被终止；默认 8
"""

import sys
import time

try:
    import serial
except ImportError:
    print("FATAL: pyserial not installed on MaixCAM", file=sys.stderr)
    sys.exit(2)

PORT = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"
BAUD = int(sys.argv[2]) if len(sys.argv) > 2 else 115200
DURATION = float(sys.argv[3]) if len(sys.argv) > 3 else 8.0

try:
    s = serial.Serial(PORT, BAUD, timeout=0.2)
except serial.SerialException as exc:
    print(f"FATAL: cannot open {PORT}: {exc}", file=sys.stderr)
    sys.exit(3)

t0 = time.time()
try:
    while DURATION <= 0 or time.time() - t0 < DURATION:
        data = s.read(4096)
        if data:
            sys.stdout.buffer.write(data)
            sys.stdout.buffer.flush()
finally:
    s.close()

print("[LOG-CAPTURE-END]")

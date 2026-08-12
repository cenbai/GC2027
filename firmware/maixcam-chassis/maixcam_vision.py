"""
MaixCAM 视觉决策 —— 红色识别 → ESP32 → CAN → 四轮驱动
======================================================

工作流：
  1. 摄像头取帧（LAB 色彩空间）
  2. find_blobs 用 LAB 阈值识别红色区域
  3. 红色像素数 > 阈值 → UART 发 FORWARD 命令给 ESP
  4. 否则 → 发 STOP 命令

UART 帧格式（与 ESP 桥接固件 v4 约定）：
  高层命令: [0xAA] [len] [0xFE] [sub] [params...]
    FORWARD: sub=0x01, params=[speedH][speedL]
    STOP:    sub=0x02
    ENABLE:  sub=0x03, params=[0/1]

接线：
  MaixCAM A19 / UART1_TX ──→ ESP GPIO18 / UART_RX
  MaixCAM A18 / UART1_RX ←── ESP GPIO17 / UART_TX
"""

from maix import uart, pinmap, err, time, image, camera, sys

# ── 配置 ─────────────────────────────────────────────────────
UART_BAUD        = 115200
SPEED_RPM        = 200       # 检测到红色时的前进速度
RED_PIXELS_TH    = 200       # 红色像素数阈值
AREA_THRESHOLD   = 50        # find_blobs 单块最小面积
SAMPLE_EVERY     = 5         # 状态不变时每几帧采一次

# LAB 红色阈值（OpenMV/MaixPy 标准）
# 红色在 a 通道（红绿轴）上 a 值很大
# 两段范围分别对应低 L（暗红）和高 L（亮红）
RED_THRESHOLDS = [
    (30, 100, 15, 127, 15, 127),    # 通用红：L任意,a正向(偏红),b任意
]

# ── 初始化 UART1 ─────────────────────────────────────────────
err.check_raise(pinmap.set_pin_function("A19", "UART1_TX"), "A19 fail")
err.check_raise(pinmap.set_pin_function("A18", "UART1_RX"), "A18 fail")
ser = uart.UART("/dev/ttyS1", UART_BAUD)
time.sleep_ms(100)
while ser.read():
    pass

# ── 初始化摄像头 ─────────────────────────────────────────────
cam = camera.Camera()
cam.open(width=320, height=240)

# ── 命令封装 ─────────────────────────────────────────────────
def send_forward(speed_rpm: int):
    s = max(0, min(0xFFFF, speed_rpm))
    ser.write(bytes([0xAA, 4, 0xFE, 0x01, (s >> 8) & 0xFF, s & 0xFF]))

def send_stop():
    ser.write(bytes([0xAA, 2, 0xFE, 0x02]))

def send_enable(en: bool):
    ser.write(bytes([0xAA, 3, 0xFE, 0x03, 0x01 if en else 0x00]))

# ── 清理函数（异常/信号退出时调用）────────────────────────
def cleanup():
    print("\n[cleanup] stopping motors...", flush=True)
    try:
        send_stop()
        time.sleep_ms(200)
        send_enable(False)
        time.sleep_ms(200)
    except Exception:
        pass
    try:
        cam.close()
        print("[cleanup] camera closed", flush=True)
    except Exception:
        pass
    try:
        ser.close()
    except Exception:
        pass
    print("[cleanup] done", flush=True)

# 信号处理：让信号能打断 Python（否则卡在 C 扩展里信号无效）
import signal as _sig
def _sig_handler(signum, frame):
    print(f"\n[signal] {signum} received, exiting...", flush=True)
    cleanup()
    sys.exit(0)

_sig.signal(_sig.SIGINT, _sig_handler)
_sig.signal(_sig.SIGTERM, _sig_handler)

# ── 主循环 ──────────────────────────────────────────────────
state = "stop"
last_state = None

print("=== 红色识别 → 前进 ===")
print(f"红色像素阈值: > {RED_PIXELS_TH}")
print(f"前进速度: {SPEED_RPM} RPM")
print("使能 4 轮 ...")
send_enable(True)
time.sleep_ms(500)

frame_count = 0

try:
    while True:
        img = cam.read()
        if img is None:
            time.sleep_ms(5)
            continue

        # find_blobs 返回红色区域的列表
        blobs = img.find_blobs(RED_THRESHOLDS,
                                area_threshold=AREA_THRESHOLD,
                                merge=True)

        total_pixels = 0
        for b in blobs:
            total_pixels += b.pixels()

        # 决策
        if total_pixels > RED_PIXELS_TH:
            state = "forward"
        else:
            state = "stop"

        # 状态变化或周期采样时发命令
        frame_count += 1
        if state != last_state or frame_count % SAMPLE_EVERY == 0:
            if state == "forward":
                send_forward(SPEED_RPM)
                print(f"[{frame_count}] RED {total_pixels} px → FORWARD {SPEED_RPM} RPM", flush=True)
            else:
                send_stop()
                print(f"[{frame_count}] RED {total_pixels} px → STOP", flush=True)

            last_state = state

            # 短暂读取 ESP ACK，避免缓冲堆积
            time.sleep_ms(20)
            ack = ser.read()
            # 不解析 ACK 内容，仅清空

        time.sleep_ms(30)

except KeyboardInterrupt:
    cleanup()
except Exception as e:
    print(f"[ERROR] {e}", flush=True)
    cleanup()

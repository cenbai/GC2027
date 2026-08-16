#!/usr/bin/env python3
"""MaixCAM 遥控桥：HTTP API ↔ ESP32 USB 串口（纯透传，无状态）。

链路：浏览器(本地 HTML) → HTTP :8080 → /dev/ttyACM0 → ESP32 → CAN → 电机

固件承担全部底盘逻辑（里程计/地图换算/标定/目标移动），本桥只做：
- 读串口状态帧（0xAA 0x0D 0xFE 0x05）→ /status JSON
- 读到位事件帧（0xAA 0x0D 0xFE 0x09）→ /status JSON 的 last_arrived
- HTTP 请求 → 组命令帧写串口

接口：
- GET  /status → {x, y, heading_deg, moving, connected, last_arrived}
- POST /move   body {"tx": mm, "ty": mm} → 0xFE 0x07 MOVE_TO（地图目标点）
- POST /turn   body {"heading_deg": deg} → 0xFE 0x08 TURN_TO（绝对航向，四点量化）
- POST /calibrate body {"x": mm, "y": mm} → 0xFE 0x06 CALIBRATE（标定位置，不移动）
- GET  /ping
"""

import argparse
import json
import struct
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

try:
    import serial
except ImportError:
    serial = None

DEFAULT_PORT = "/dev/ttyACM0"
DEFAULT_BAUD = 115200
DEFAULT_HTTP = 8080
DEFAULT_SPEED_MM_S = 250

state_lock = threading.Lock()
odom = {"x": 0.0, "y": 0.0, "yaw_deg": 0.0, "moving": False, "connected": False}
ser = None
ser_lock = threading.Lock()

# 命令 ACK 等待机制：写命令帧后等待 ESP32 的 0xAA 0x02 0x01 <status> 应答。
# status: 1=执行成功 0=被拒绝（如未标定）。此前桥只看"写串口成功"返回 ok:True，
# 固件拒绝的命令也报成功，导致上位机误以为已执行（实测：未标定跑飞根因之一）。
ack_lock = threading.Lock()
ack_status = None          # None=无待处理应答；0/1=最近一条命令的 ACK
ack_req = None             # 当前等待 ACK 的请求标识（None=不在等待）


def extract_acks(buf):
    """从串口缓冲中提取 ACK 帧（0xAA 0x02 0x01 <status>，4 字节），
    更新 ack_status 并唤醒等待者。返回剩余缓冲。"""
    global ack_status
    while True:
        i = buf.find(b"\xAA\x02\x01")
        if i < 0 or i + 4 > len(buf):
            break
        status = buf[i + 3]
        buf = buf[:i] + buf[i + 4:]
        with ack_lock:
            ack_status = status
        # 不在这里 notify——由等待线程轮询 ack_status（简单可靠，避免锁时序问题）
    return buf


def write_frame_ack(payload, timeout=1.5):
    """写命令帧并等待 ESP32 ACK。
    返回 (written, ack_received, status)：
      written=True 帧已写入串口；
      ack_received=True 收到了固件 ACK；
      status: 1=执行成功 0=被拒绝 None=超时未应答。"""
    global ack_status
    frame = bytearray([0xAA, len(payload)]) + payload
    with ser_lock:
        if ser is None:
            return False, False, None
        with ack_lock:
            ack_status = None  # 清旧应答
        ser.write(bytes(frame))
    # 轮询等待 ACK（serial_reader 线程持续解析）
    t0 = time.time()
    while time.time() - t0 < timeout:
        with ack_lock:
            st = ack_status
        if st is not None:
            return True, True, st
        time.sleep(0.02)
    return True, False, None


def find_esp_port():
    """自动发现 ESP32 串口：ESP32 USB 重枚举后可能是 ttyACM0/1/...（实测）。"""
    import glob
    ports = sorted(glob.glob("/dev/ttyACM*"))
    return ports[0] if ports else None


def serial_reader():
    """读 ESP 串口，解析状态帧 0xAA 0x0D 0xFE 0x05 与到位帧 0xAA 0x0D 0xFE 0x09。
    串口断开/重枚举时自动重连（find_esp_port 优先）；持续失败则退出进程，
    由 chassis_bridge 守护自动重启并重新发现端口。"""
    global ser
    buf = b""
    while True:
        try:
            if ser is None or not ser.is_open:
                try:
                    p = find_esp_port() or PORT
                    ser = serial.Serial(p, BAUD, timeout=0.1)
                    buf = b""
                    print(f"[bridge] serial reopened {p}")
                except Exception:
                    pass  # 设备还没回来，等下轮
                time.sleep(1)
                continue
            d = ser.read(4096)
        except Exception:
            # 串口断开（USB 重枚举/掉线）：关闭句柄，下轮重连
            try:
                if ser is not None:
                    ser.close()
            except Exception:
                pass
            ser = None
            time.sleep(1)
            continue
        if not d:
            continue
        buf += d
        buf = extract_acks(buf)  # 先提取 ACK 帧（4 字节，独立于 15 字节帧）
        while True:
            # 三种帧都是 15 字节，按最早出现的帧头切（0x0A=BOOT 事件）
            i = min([j for j in (buf.find(b"\xAA\x0D\xFE\x05"),
                                 buf.find(b"\xAA\x0D\xFE\x09"),
                                 buf.find(b"\xAA\x0D\xFE\x0A")) if j >= 0] or [-1])
            if i < 0:
                if len(buf) > 128:
                    buf = buf[-128:]
                break
            if len(buf) < i + 15:
                break
            f = buf[i:i + 15]
            buf = buf[i + 15:]
            if f[3] == 0x05:  # 周期状态帧
                x, y = struct.unpack(">ii", f[4:12])
                yaw_c = struct.unpack(">h", f[12:14])[0]
                flags = f[14]
                with state_lock:
                    odom["x"] = x
                    odom["y"] = y
                    odom["yaw_deg"] = yaw_c / 100.0
                    odom["moving"] = bool(flags & 0x01)
                    odom["calibrated"] = bool(flags & 0x02)  # ESP32 标定真相
                    odom["connected"] = True
            elif f[3] == 0x0A:  # BOOT 事件帧 [reason][seq_i32]：ESP32 刚启动/复位
                boot_reason = f[4]
                boot_seq = struct.unpack(">i", f[5:9])[0]
                with state_lock:
                    odom["boot"] = {
                        "reason": boot_reason,
                        "seq": boot_seq,
                        "at": time.time(),
                    }
                    # 复位后坐标系/标定全部丢失，强制标记未标定
                    odom["calibrated"] = False
            else:  # 0x09 到位事件帧 [reason][x_i32][y_i32][yaw_i16]
                reason = f[4]
                x, y = struct.unpack(">ii", f[5:13])
                yaw_c = struct.unpack(">h", f[13:15])[0]
                with state_lock:
                    odom["last_arrived"] = {
                        "reason": reason,
                        "x": x,
                        "y": y,
                        "yaw_deg": yaw_c / 100.0,
                        "at": time.time(),
                    }


def write_frame(payload):
    """组 0xAA 帧写串口：payload 不含帧头/长度。"""
    frame = bytearray([0xAA, len(payload)]) + payload
    with ser_lock:
        if ser is None:
            return False
        ser.write(bytes(frame))
    return True


class Handler(BaseHTTPRequestHandler):
    def _cors(self):
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")

    def _json(self, obj, code=200):
        body = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self._cors()
        self.end_headers()
        self.wfile.write(body)

    def do_OPTIONS(self):
        self.send_response(204)
        self._cors()
        self.end_headers()

    def do_GET(self):
        if self.path.startswith("/status"):
            with state_lock:
                self._json({"x": odom["x"], "y": odom["y"],
                            "heading_deg": odom["yaw_deg"],
                            "moving": odom["moving"],
                            "connected": odom["connected"],
                            "calibrated": odom.get("calibrated", False),
                            "boot": odom.get("boot"),
                            "last_arrived": odom.get("last_arrived")})
        elif self.path.startswith("/ping"):
            self._json({"ok": True})
        else:
            self._json({"error": "not found"}, 404)

    def do_POST(self):
        try:
            n = int(self.headers.get("Content-Length", 0))
            body = json.loads(self.rfile.read(n) or b"{}")
        except Exception:
            self._json({"error": "bad JSON body"}, 400)
            return

        if self.path.startswith("/calibrate"):
            try:
                x, y = int(body["x"]), int(body["y"])
            except Exception:
                self._json({"error": "bad body: {\"x\": mm, \"y\": mm}"}, 400)
                return
            if "heading_deg" in body:
                # 带航向标定：14 字节帧，固件 map_calibrate_heading 同步重置世界系旋转基准
                try:
                    h = int(round(float(body["heading_deg"]) * 100))
                except Exception:
                    self._json({"error": "bad heading_deg"}, 400)
                    return
                written, acked, st = write_frame_ack(struct.pack(">BBiii", 0xFE, 0x06, x, y, h))
            else:
                written, acked, st = write_frame_ack(struct.pack(">BBii", 0xFE, 0x06, x, y))
            if not written:
                self._json({"ok": False, "error": "serial not connected"}, 503)
            elif not acked:
                self._json({"ok": False, "error": "ESP32 无应答（超时）"}, 504)
            elif st == 1:
                self._json({"ok": True, "calibrated": True})
            else:
                self._json({"ok": False, "error": "ESP32 拒绝标定（帧格式错误？）"}, 400)
            return

        if self.path.startswith("/move"):
            try:
                tx, ty = int(body["tx"]), int(body["ty"])
                speed = int(body.get("speed", DEFAULT_SPEED_MM_S))
            except Exception:
                self._json({"error": "bad body: {\"tx\": mm, \"ty\": mm}"}, 400)
                return
            written, acked, st = write_frame_ack(struct.pack(">BBiiH", 0xFE, 0x07, tx, ty, speed))
            if not written:
                self._json({"ok": False, "error": "serial not connected"}, 503)
            elif not acked:
                self._json({"ok": False, "error": "ESP32 无应答（超时）"}, 504)
            elif st == 1:
                self._json({"ok": True, "tx": tx, "ty": ty, "speed": speed})
            else:
                self._json({"ok": False, "error": "ESP32 拒绝移动（未标定？）",
                            "hint": "先 POST /calibrate 建立坐标系"}, 403)
            return

        if self.path.startswith("/turn"):
            try:
                heading_deg = float(body["heading_deg"])
            except Exception:
                self._json({"error": "bad body: {\"heading_deg\": deg}"}, 400)
                return
            c = int(round(heading_deg * 100))  # 0.01°
            written, acked, st = write_frame_ack(struct.pack(">BBi", 0xFE, 0x08, c))
            if not written:
                self._json({"ok": False, "error": "serial not connected"}, 503)
            elif not acked:
                self._json({"ok": False, "error": "ESP32 无应答（超时）"}, 504)
            elif st == 1:
                self._json({"ok": True, "heading_deg": heading_deg})
            else:
                self._json({"ok": False, "error": "ESP32 拒绝转向（未标定？）",
                            "hint": "先 POST /calibrate 建立坐标系"}, 403)
            return

        self._json({"error": "not found"}, 404)

    def log_message(self, fmt, *args):
        print("[http]", fmt % args)


def main():
    global ser, PORT, BAUD, DEFAULT_SPEED_MM_S
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=DEFAULT_PORT)
    ap.add_argument("--baud", type=int, default=DEFAULT_BAUD)
    ap.add_argument("--http", type=int, default=DEFAULT_HTTP)
    ap.add_argument("--speed", type=int, default=DEFAULT_SPEED_MM_S)
    args = ap.parse_args()
    PORT, BAUD = args.port, args.baud
    DEFAULT_SPEED_MM_S = args.speed

    if serial is None:
        print("FATAL: pyserial not installed")
        return
    # 初始打开：优先自动发现端口，失败重试（ESP32 可能正在枚举）
    port = find_esp_port() or args.port
    ser = None
    for _attempt in range(20):
        try:
            ser = serial.Serial(port, args.baud, timeout=0.1)
            break
        except Exception:
            port = find_esp_port() or args.port
            time.sleep(1)
    if ser is None:
        print(f"FATAL: cannot open {port}")
        return
    threading.Thread(target=serial_reader, daemon=True).start()

    srv = ThreadingHTTPServer(("0.0.0.0", args.http), Handler)
    print(f"[bridge] http://0.0.0.0:{args.http} serial={args.port} speed={DEFAULT_SPEED_MM_S}")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()

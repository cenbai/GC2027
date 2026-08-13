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


def serial_reader():
    """读 /dev/ttyACM0，解析状态帧 0xAA 0x0D 0xFE 0x05 与到位帧 0xAA 0x0D 0xFE 0x09。"""
    buf = b""
    while True:
        try:
            if ser is None or not ser.is_open:
                time.sleep(1)
                continue
            d = ser.read(4096)
        except Exception:
            time.sleep(1)
            continue
        if not d:
            continue
        buf += d
        while True:
            # 两种帧都是 15 字节，按最早出现的帧头切
            i = min([j for j in (buf.find(b"\xAA\x0D\xFE\x05"),
                                 buf.find(b"\xAA\x0D\xFE\x09")) if j >= 0] or [-1])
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
                    odom["connected"] = True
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
            ok = write_frame(struct.pack(">BBii", 0xFE, 0x06, x, y))
            self._json({"ok": ok} if ok else {"error": "serial not connected"}, 200 if ok else 503)
            return

        if self.path.startswith("/move"):
            try:
                tx, ty = int(body["tx"]), int(body["ty"])
                speed = int(body.get("speed", DEFAULT_SPEED_MM_S))
            except Exception:
                self._json({"error": "bad body: {\"tx\": mm, \"ty\": mm}"}, 400)
                return
            ok = write_frame(struct.pack(">BBiiH", 0xFE, 0x07, tx, ty, speed))
            self._json({"ok": ok, "tx": tx, "ty": ty, "speed": speed} if ok
                       else {"error": "serial not connected"}, 200 if ok else 503)
            return

        if self.path.startswith("/turn"):
            try:
                heading_deg = float(body["heading_deg"])
            except Exception:
                self._json({"error": "bad body: {\"heading_deg\": deg}"}, 400)
                return
            c = int(round(heading_deg * 100))  # 0.01°
            ok = write_frame(struct.pack(">BBi", 0xFE, 0x08, c))
            self._json({"ok": ok, "heading_deg": heading_deg} if ok
                       else {"error": "serial not connected"}, 200 if ok else 503)
            return

        self._json({"error": "not found"}, 404)

    def log_message(self, fmt, *args):
        print("[http]", fmt % args)


def main():
    global ser, DEFAULT_SPEED_MM_S
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=DEFAULT_PORT)
    ap.add_argument("--baud", type=int, default=DEFAULT_BAUD)
    ap.add_argument("--http", type=int, default=DEFAULT_HTTP)
    ap.add_argument("--speed", type=int, default=DEFAULT_SPEED_MM_S)
    args = ap.parse_args()
    DEFAULT_SPEED_MM_S = args.speed

    if serial is None:
        print("FATAL: pyserial not installed")
        return
    ser = serial.Serial(args.port, args.baud, timeout=0.1)
    threading.Thread(target=serial_reader, daemon=True).start()

    srv = ThreadingHTTPServer(("0.0.0.0", args.http), Handler)
    print(f"[bridge] http://0.0.0.0:{args.http} serial={args.port} speed={DEFAULT_SPEED_MM_S}")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()

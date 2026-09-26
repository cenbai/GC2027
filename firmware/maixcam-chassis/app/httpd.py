# -*- coding: utf-8 -*-
"""HTTP API：浏览器调试台 / 脚本调用的入口（跑在独立线程里）。

接口（与旧桥保持一致，index.html 与 script/*.py 无需改）：
  GET  /status                      → 位置/航向/标定/连接 + 桥自诊断
  GET  /ping                        → {"ok": true}
  GET  /                            → 接口清单
  GET  /screenshot                  → 让界面线程把当前帧落盘，返回路径（deploy.py 拉图用）
  POST /calibrate {x,y[,heading_deg]}
  POST /move      {tx,ty[,speed]}
  POST /turn      {heading_deg}
  POST /stop                        → 0x02 停机（清队列，不发 ARRIVED）

只有收到 ESP32 ACK 才回 ok:true；ACK=0（如未标定被拒）返回 403 —— 不允许
"写串口成功就算成功"（旧桥这一条曾让上位机误判，实机跑飞）。
"""

import json
import struct
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from . import params, protocol


def make_server(bridge, panel):
    class Handler(BaseHTTPRequestHandler):
        server_version = "ChassisBridge/2.0"

        # ── 工具 ──────────────────────────────────────────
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

        def _body(self):
            try:
                n = int(self.headers.get("Content-Length", 0))
                return json.loads(self.rfile.read(n) or b"{}")
            except Exception:
                return None

        def _reply_cmd(self, name, written, acked, status, ok_body, reject_msg):
            """统一处理"写-ACK"三态，避免每个接口各写一遍。"""
            if not written:
                self._json({"ok": False, "error": "串口未连接（ESP32 未接入或被占用）"}, 503)
            elif not acked:
                self._json({"ok": False, "error": "ESP32 无应答（超时）"}, 504)
            elif status == 1:
                body = {"ok": True}
                body.update(ok_body)
                self._json(body)
            else:
                self._json({"ok": False, "error": reject_msg,
                            "hint": "先 POST /calibrate 建立坐标系"}, 403)

        # ── 路由 ──────────────────────────────────────────
        def do_OPTIONS(self):
            self.send_response(204)
            self._cors()
            self.end_headers()

        def do_GET(self):
            bridge.count_http()
            if self.path.startswith("/status"):
                self._json(bridge.snapshot())
            elif self.path.startswith("/ping"):
                self._json({"ok": True})
            elif self.path.startswith("/rawlog"):
                # ESP32 串口文字日志（printf）：命令 ACK 了但底盘不动时看这里
                snap = bridge.snapshot()
                self._json({"ok": True, "bytes": snap["raw"]["bytes"],
                            "lines": snap["raw"]["lines"]})
            elif self.path.startswith("/screenshot"):
                path = panel.request_shot() if panel else None
                if path:
                    self._json({"ok": True, "path": path})
                else:
                    self._json({"ok": False, "error": "无界面或截图失败"}, 503)
            elif self.path == "/" or self.path.startswith("/?"):
                self._json({"ok": True, "app": params.APP_NAME,
                            "version": params.APP_VERSION,
                            "endpoints": ["GET /status", "GET /ping", "GET /rawlog",
                                          "GET /screenshot",
                                          "POST /calibrate", "POST /move",
                                          "POST /turn", "POST /stop",
                                          "POST /imu_calib"]})
            else:
                self._json({"error": "not found"}, 404)

        def do_POST(self):
            bridge.count_http()
            body = self._body()
            if body is None:
                self._json({"error": "bad JSON body"}, 400)
                return

            if self.path.startswith("/calibrate"):
                try:
                    x, y = int(body["x"]), int(body["y"])
                except Exception:
                    self._json({"error": 'bad body: {"x": mm, "y": mm}'}, 400)
                    return
                heading_c = None
                if "heading_deg" in body:
                    try:
                        heading_c = int(round(float(body["heading_deg"]) * 100))
                    except Exception:
                        self._json({"error": "bad heading_deg"}, 400)
                        return
                payload = protocol.pack_calibrate(x, y, heading_c)
                written, acked, status = bridge.send("CALIBRATE(%d,%d)" % (x, y), payload)
                self._reply_cmd("calibrate", written, acked, status,
                                {"calibrated": True}, "ESP32 拒绝标定（帧格式错误？）")
                return

            if self.path.startswith("/move"):
                try:
                    tx, ty = int(body["tx"]), int(body["ty"])
                    speed = int(body.get("speed", params.DEFAULT_SPEED_MM_S))
                    if not 0 < speed <= 65535:
                        raise ValueError("speed 越界")
                except Exception:
                    self._json({"error": 'bad body: {"tx": mm, "ty": mm, "speed": mm_s}'}, 400)
                    return
                payload = protocol.pack_move_to(tx, ty, speed)
                written, acked, status = bridge.send("MOVE_TO(%d,%d)@%d" % (tx, ty, speed), payload)
                self._reply_cmd("move", written, acked, status,
                                {"tx": tx, "ty": ty, "speed": speed},
                                "ESP32 拒绝移动（未标定？）")
                return

            if self.path.startswith("/turn"):
                try:
                    heading_deg = float(body["heading_deg"])
                except Exception:
                    self._json({"error": 'bad body: {"heading_deg": deg}'}, 400)
                    return
                heading_c = int(round(heading_deg * 100))
                payload = protocol.pack_turn_to(heading_c)
                written, acked, status = bridge.send("TURN_TO(%.2f°)" % heading_deg, payload)
                self._reply_cmd("turn", written, acked, status,
                                {"heading_deg": heading_deg},
                                "ESP32 拒绝转向（未标定？）")
                return

            if self.path.startswith("/imu_calib"):
                # 0x11 陀螺校准：ACK=1 只说明帧已发出，IMU 在不在线看 /rawlog 的
                # "[I] calib resp cmd=0x70 status=1 OK"。车必须完全静止！
                written, acked, status = bridge.send("IMU_GYRO_CALIB", protocol.pack_imu_calib())
                if not written:
                    self._json({"ok": False, "error": "串口未连接"}, 503)
                elif not acked:
                    self._json({"ok": False, "error": "ESP32 无应答（超时）"}, 504)
                else:
                    self._json({"ok": True,
                                "note": "命令已下发；IMU 是否在线请看 GET /rawlog 的 "
                                        "[I] calib resp cmd=0x70 status=1 OK"})
                return

            if self.path.startswith("/stop"):
                written, acked, status = bridge.send("STOP", protocol.pack_stop())
                if not written:
                    self._json({"ok": False, "error": "串口未连接"}, 503)
                elif not acked:
                    self._json({"ok": False, "error": "ESP32 无应答（超时）"}, 504)
                elif status == 1:
                    self._json({"ok": True})
                else:
                    self._json({"ok": False, "error": "ESP32 拒绝 STOP"}, 403)
                return

            self._json({"error": "not found"}, 404)

        # /status 是 5Hz 轮询接口，逐条打印会把串口日志刷爆（旧桥 server.log
        # 就是这么涨到 3MB 的）。只记非常规请求与错误。
        def log_message(self, fmt, *args):
            msg = fmt % args
            if '"GET /status' in msg or '"GET /ping' in msg:
                return
            print("[http] %s" % msg, flush=True)

    srv = ThreadingHTTPServer((params.HTTP_BIND, params.HTTP_PORT), Handler)
    srv.daemon_threads = True
    return srv

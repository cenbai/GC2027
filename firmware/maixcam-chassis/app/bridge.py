# -*- coding: utf-8 -*-
"""桥核心：ESP32 串口链路 + 状态快照（HTTP 与屏幕界面共用的唯一真相）。

线程模型：
  串口线程（daemon）  发现/重连串口，解析上报帧，维护快照
  HTTP 线程           只读快照；命令一律经 send()（内部串行化）
  界面主线程          只读快照

并发约定：
  _lock      状态快照（RLock：log() 可能在持锁路径里被调用）
  _ser_lock  串口句柄读写
  _ack_lock  最近一条 ACK
  _cmd_lock  一次只允许一条命令在飞 —— 否则并发 /move + /turn 会互相抢 ACK，
             把别人的应答当成自己的结果（旧桥的 ack_req 定义了却没用，属此类隐患）
"""

import glob
import threading
import time
from collections import deque

try:
    import serial
except ImportError:      # 桌面上没有 pyserial 也能起 HTTP（纯离线模式）
    serial = None

from . import params, protocol


class Bridge:
    def __init__(self):
        self._lock = threading.RLock()
        self._ser_lock = threading.Lock()
        self._ack_lock = threading.Lock()
        self._cmd_lock = threading.Lock()
        self._stop = threading.Event()
        self._ser = None
        self._ack = None
        self._thread = None
        self.started_at = time.time()
        self.status = {"x": 0, "y": 0, "heading_deg": 0.0,
                       "moving": False, "calibrated": False}
        self.link = {"open": False, "port": None, "hint": None,
                     "baud": params.SERIAL_BAUD, "frames": 0, "last_frame_ts": 0.0,
                     "reopens": 0, "last_error": None,
                     "driver": (serial is not None)}
        self.boot = None
        self.arrived = None
        self.cmds = {"sent": 0, "acked": 0, "timeouts": 0, "rejected": 0,
                     "last": None, "last_ts": 0.0}
        self.http_requests = 0
        self.events = deque(maxlen=params.EVENT_KEEP)
        # ESP32 用同一个 USB CDC 打印文字日志，混在帧流里。以前被当噪声丢弃，
        # 结果是"命令 ACK=1 但底盘不动"时无处可查；现在收集起来给 /rawlog 与屏幕。
        self.raw_lines = deque(maxlen=params.RAWLOG_LINES)
        self.raw_bytes = 0
        self._raw_text = ""

    # ── 生命周期 ──────────────────────────────────────────
    def start(self):
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()
        self.log("桥启动：HTTP :%d，串口 %d baud" % (params.HTTP_PORT, params.SERIAL_BAUD))

    def stop(self):
        self._stop.set()
        self._drop_serial()

    # ── 日志/事件 ─────────────────────────────────────────
    def log(self, text):
        """写入内存事件环 + stdout（stdout 由 launcher 收进 last_run.log）。"""
        with self._lock:
            self.events.appendleft((time.time(), text))
        print("[bridge] %s" % text, flush=True)

    def count_http(self):
        with self._lock:
            self.http_requests += 1

    # ── 串口 ──────────────────────────────────────────────
    def find_port(self):
        for pattern in params.SERIAL_GLOBS:
            ports = sorted(glob.glob(pattern))
            if ports:
                return ports[0]
        return None

    def _try_open(self):
        if serial is None:
            return
        port = self.find_port()
        with self._lock:
            self.link["hint"] = port
        if port is None:
            return
        try:
            ser = serial.Serial(port, params.SERIAL_BAUD, timeout=0.1)
        except Exception as exc:
            with self._lock:
                self.link["last_error"] = repr(exc)
            return
        with self._ser_lock:
            self._ser = ser
        with self._lock:
            self.link["open"] = True
            self.link["port"] = port
            self.link["reopens"] += 1
            self.link["last_error"] = None
        self.log("串口已连接 %s @%d" % (port, params.SERIAL_BAUD))

    def _drop_serial(self):
        with self._ser_lock:
            ser, self._ser = self._ser, None
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass
        with self._lock:
            self.link["open"] = False
            self.link["port"] = None

    def _reader(self):
        buf = b""
        while not self._stop.is_set():
            with self._ser_lock:
                ser = self._ser
            if ser is None:
                if self.find_port() is None:
                    with self._lock:
                        self.link["hint"] = None
                self._try_open()
                self._stop.wait(params.SERIAL_RETRY_S)
                continue
            try:
                data = ser.read(4096)
            except Exception as exc:
                with self._lock:
                    self.link["last_error"] = repr(exc)
                self.log("串口读失败，准备重连：%r" % (exc,))
                self._drop_serial()
                self._stop.wait(params.SERIAL_RETRY_S)
                continue
            if not data:
                continue
            buf += data
            while True:
                status, buf = protocol.extract_ack(buf)
                if status is None:
                    break
                with self._ack_lock:
                    self._ack = status
            frames, buf, junk = protocol.split_reports_ex(buf)
            if junk:
                self._note_raw(junk)
            for frame in frames:
                self._on_report(frame)

    def _note_raw(self, data):
        """把帧流里的非帧字节当 ESP32 的文字日志收下来（按行切，环形保留）。"""
        with self._lock:
            self.raw_bytes += len(data)
        text = self._raw_text + data.decode("utf-8", errors="replace")
        lines = text.split("\n")
        self._raw_text = lines.pop()[-params.RAWLOG_TEXT_MAX:]
        if not lines:
            return
        now = time.time()
        with self._lock:
            for line in lines:
                line = line.rstrip("\r").rstrip()
                if line:
                    self.raw_lines.append((now, line[:params.RAWLOG_LINE_MAX]))

    def _on_report(self, frame):
        r = protocol.parse_report(frame)
        now = time.time()
        with self._lock:
            self.link["frames"] += 1
            self.link["last_frame_ts"] = now
            if r["kind"] == "status":
                self.status.update(x=r["x"], y=r["y"], heading_deg=r["yaw_deg"],
                                   moving=r["moving"], calibrated=r["calibrated"])
            elif r["kind"] == "boot":
                self.boot = {"reason": r["reason"], "seq": r["seq"], "at": now}
                self.status["calibrated"] = False   # 复位后坐标系/标定全丢
                self.log("ESP32 BOOT 事件 reason=%d seq=%d（需重新标定）"
                         % (r["reason"], r["seq"]))
            else:
                self.arrived = {"reason": r["reason"], "x": r["x"], "y": r["y"],
                                "yaw_deg": r["yaw_deg"], "at": now}
                self.log("到位事件 %s (%d,%d) %.2f°" % (
                    protocol.ARRIVED_REASON.get(r["reason"], "?"),
                    r["x"], r["y"], r["yaw_deg"]))

    # ── 命令 ──────────────────────────────────────────────
    def send(self, name, payload, timeout=None):
        """写命令并等 ACK。返回 (written, acked, status)；status 1=执行 0=拒绝。"""
        timeout = params.CMD_TIMEOUT_S if timeout is None else timeout
        with self._cmd_lock:
            with self._ser_lock:
                ser = self._ser
                if ser is None:
                    with self._lock:
                        self.cmds["last"] = "%s → 串口未连接" % name
                        self.cmds["last_ts"] = time.time()
                    return False, False, None
                with self._ack_lock:
                    self._ack = None
                try:
                    ser.write(protocol.wrap(payload))
                except Exception as exc:
                    with self._lock:
                        self.link["last_error"] = repr(exc)
                    self.log("写串口失败：%r" % (exc,))
                    self._drop_serial()
                    return False, False, None
            with self._lock:
                self.cmds["sent"] += 1

            t0 = time.time()
            status = None
            while time.time() - t0 < timeout:
                with self._ack_lock:
                    status = self._ack
                if status is not None:
                    break
                time.sleep(0.02)

            with self._lock:
                self.cmds["last_ts"] = time.time()
                if status is None:
                    self.cmds["timeouts"] += 1
                    self.cmds["last"] = "%s → 无应答" % name
                    self.log("命令 %s 超时未获 ACK（%.1fs）" % (name, timeout))
                elif status == 1:
                    self.cmds["acked"] += 1
                    self.cmds["last"] = "%s → 已执行" % name
                else:
                    self.cmds["rejected"] += 1
                    self.cmds["last"] = "%s → 被拒绝" % name
                    self.log("命令 %s 被 ESP32 拒绝（ACK=0）" % name)
            return True, status is not None, status

    # ── 快照 ──────────────────────────────────────────────
    def snapshot(self):
        """一次性读走当前状态（含派生字段：帧龄、connected、运行时长）。"""
        now = time.time()
        with self._lock:
            snap = {k: v for k, v in self.status.items()}
            link = dict(self.link)
            cmds = dict(self.cmds)
            boot = dict(self.boot) if self.boot else None
            arrived = dict(self.arrived) if self.arrived else None
            events = [{"age_s": now - ts, "text": text} for ts, text in self.events]
            raw = [{"age_s": now - ts, "text": text} for ts, text in self.raw_lines]
            raw_bytes = self.raw_bytes
            requests = self.http_requests

        age = (now - link["last_frame_ts"]) if link["last_frame_ts"] else None
        link["frame_age_s"] = age
        snap["connected"] = bool(link["open"] and age is not None
                                 and age <= params.STATUS_TTL_S)
        snap["serial"] = link
        snap["cmds"] = cmds
        snap["http"] = {"bind": params.HTTP_BIND, "port": params.HTTP_PORT,
                        "requests": requests}
        snap["boot"] = boot
        snap["last_arrived"] = arrived
        snap["events"] = events
        snap["raw"] = {"lines": raw, "bytes": raw_bytes}
        snap["uptime_s"] = now - self.started_at
        return snap

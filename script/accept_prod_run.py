#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""过渡期 /run 连续运行证据采集（0x0C 坐标 legs，调试/历史工具）—— 只用既有 HTTP 接口，stdlib-only。

⚠ 非生产、非验收：生产/验收通路 = 站级 0x1A（POST /goto_station + 到站后 0x16），
  验收工具见 script/accept_prod_1a.py 与 temp/design/PROD_ACCEPTANCE.md（0x1A 站级验收）。
  本工具的 POST /run（含 body.legs → 0x0C PATH_LEG）只能作为调试/对照，不得用于站间任务或验收。

三种模式（脚本自身稳定性证明 → 只读预检 → 实跑）：
  --selftest   内置 mock bridge（http.server 线程）跑 12 个场景，全部 PASS 才退出 0。
                这是脚本自身的稳定性证明，不依赖真机。
  --dry-run    只读访问真机（GET /status /esp/state /plan /rawlog），跑完整预检 + 证据骨架，
                不发送任何 POST；--repeat N 连续跑，验证 schema 一致、plan_id 变化被记录。
  默认         实跑（必须显式 --yes，表示已获动车授权）：
                预检 → 同一进程内 GET /plan → 单次 POST /run {zone,reset:true,plan_id,legs}
                → 响应 + post /status + /rawlog → 写证据 JSON → 判定 → 人读表 + 退出码。

硬约束：
  * 除 POST /run 外不发送任何运动/标定命令（不 /calibrate、不 /goto_station、不 /move、不 /turn、不逐段下发）。
  * 无固定 sleep；等待均有界：preflight 单请求 10s、run 请求 180s（可 --run-timeout 改）。
  * 409 plan_id 只重取 plan 一次并重试一次；超时/SIGINT 写部分证据、退出码 2/130、不重发。
  * 不默认走 .local 域名（避免每次请求 +2.3s 的 IPv6 回退）；--host 或 MAIXCAM_HOST 必填。

证据：temp/landing/evidence/accept_<UTC+8>_<plan_id>.json（--out-dir 可改），
      含脚本 sha256 / 主机 / 固件身份比对 / plan 哈希与 legs / 请求与响应 / 逐腿数据 /
      post status / rawlog 摘要 / 判定结果（violations）。所有数字可复核。

退出码：0=PASS，1=FAIL（判定违例/预检不过/409 非 plan_id/409 重试后仍失败），
        2=运行不确定（超时/断连/非 JSON/意外异常），130=用户中断（已写部分证据）。
"""
from __future__ import print_function

import argparse
import hashlib
import http.client
import ipaddress
import itertools
import json
import os
import platform
import socket
import sys
import tempfile
import threading
import time
import traceback
import urllib.error
import urllib.request
from datetime import datetime, timedelta, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

try:  # Windows 控制台默认 gbk，中文/表格会炸；能改就改
    sys.stdout.reconfigure(encoding="utf-8")
    sys.stderr.reconfigure(encoding="utf-8")
except Exception:
    pass

VERSION = "1.0.0"
SCHEMA = "accept_prod_run/1"
EXIT_PASS, EXIT_FAIL, EXIT_RUNTIME, EXIT_INTERRUPT = 0, 1, 2, 130
CST = timezone(timedelta(hours=8))
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
EVIDENCE_DIR = os.path.join(ROOT, "temp", "landing", "evidence")
DEFAULT_FW_BIN = os.path.join(ROOT, "firmware", "esp32-chassis", ".pio", "build",
                              "esp32-s3-devkitc-1", "firmware.bin")
ZONES = {1: (2250.0, 150.0), 2: (2250.0, 2250.0)}
DOCK_HEADING_DEG = 180.0
HEADING_TOL_DEG = 1.0
# ── 时长分解口径（与桥/固件协议常量同源，不在这里改数值）──
#   elapsed = Σlegs.dt_s + Σturns.dt_s + 入口重置等待 + 残差
#   * 每腿 dt_s 已含固件 MOVE_SETTLE_MS=100 的腿末停稳（ARRIVED 前），0.1×legs 不重复扣；
#   * 入口重置等待 = 桥 params.SEQ_RESET_WAIT_S=0.4s（reset=true 时 0x06 后等状态帧再回读）；
#   * 残差上限 0.5s 覆盖每腿 ARRIVED 有界轮询（_wait_arrival 0.05s 步进）+ snapshot/串口开销
#     （8 腿 × ≈0.06s + 余量），语义是"不得有未解释时间"。
PRODUCTION_SPEED_MM_S = 1000     # planner ROUTE_SPEED：生产腿速硬判据
RESET_WAIT_S = 0.4
ELAPSED_RESIDUAL_RANGE = (0.0, 0.5)
SETTLE_PER_LEG_S = 0.1          # 固件 Chassis_Config.h MOVE_SETTLE_MS=100，仅记录（已含在 dt_s 内）
LIMITS = {"preflight_s": 10.0, "run_s": 180.0}
RAWLOG_MATCH = ("[B]", "[M] FW build", "[R]", "[I]", "[KF] 零偏", "calibrate", "Map ",
                "[C!]", "[Z] A5", "[Z] A6", "[C] ")   # 含 CAN 错误/ZDT 状态：事故取证需要


# ── 基础工具 ───────────────────────────────────────────────────────────────
def now_cst():
    return datetime.now(CST)


def iso_cst(dt=None):
    return (dt or now_cst()).isoformat(timespec="milliseconds")


def sha256_bytes(data):
    return hashlib.sha256(data).hexdigest()


def sha256_text(text):
    return sha256_bytes(text.encode("utf-8"))


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 16), b""):
            h.update(chunk)
    return h.hexdigest()


def json_canonical(obj):
    return json.dumps(obj, ensure_ascii=False, sort_keys=True, separators=(",", ":"))


def wrap180(deg):
    return (float(deg) + 180.0) % 360.0 - 180.0


def heading_of(a, b):
    """场地系 0/90/180/270：0=东(x+)，90=南(y+)，180=西(x-)，270=北(y-)。"""
    dx, dy = float(b[0]) - float(a[0]), float(b[1]) - float(a[1])
    if abs(dx) >= abs(dy):
        return 0.0 if dx >= 0 else 180.0
    return 90.0 if dy >= 0 else 270.0


def is_direct_ip(host):
    h = host.strip().strip("[]")
    try:
        ipaddress.ip_address(h)
        return True
    except ValueError:
        return False


def split_host_port(arg, default_port=8080):
    """'192.168.1.2' / '192.168.1.2:8080' / '[fe80::1]:8080' → (host, port)。"""
    s = (arg or "").strip()
    if s.startswith("["):
        end = s.find("]")
        host = s[1:end]
        rest = s[end + 1:]
        port = int(rest[1:]) if rest.startswith(":") and rest[1:] else default_port
        return host, port
    if s.count(":") == 1:
        h, p = s.split(":", 1)
        if p.isdigit():
            return h, int(p)
    return s, default_port


# ── HTTP 客户端 ────────────────────────────────────────────────────────────
class BridgeClient(object):
    """既有 HTTP 接口的最小客户端；记录每次请求（method/path/status/dt），供'无额外命令'证据。"""

    def __init__(self, host, port=8080, http_timeout=LIMITS["preflight_s"]):
        self.host = host
        self.port = int(port)
        self.base = "http://%s:%d" % (host, self.port)
        self.http_timeout = float(http_timeout)
        self.opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
        self.requests = []

    def request(self, method, path, body=None, timeout=None):
        """返回 dict(status, json, text, raw_sha256, dt_s)。HTTP 4xx/5xx 不抛，交给调用方判定。"""
        data = None
        headers = {}
        if body is not None:
            data = json.dumps(body, ensure_ascii=False).encode("utf-8")
            headers["Content-Type"] = "application/json"
        req = urllib.request.Request(self.base + path, data=data, headers=headers,
                                     method=method)
        t0 = time.time()
        status, raw = None, b""
        try:
            with self.opener.open(req, timeout=timeout or self.http_timeout) as resp:
                status = resp.status
                raw = resp.read()
            err = None
        except urllib.error.HTTPError as exc:            # 4xx/5xx：仍是有效响应
            status = exc.code
            try:
                raw = exc.read()
            except Exception:
                raw = b""
            err = None
        except Exception as exc:                          # 超时/断连/协议错：调用方按"不确定"处理
            self.requests.append({"method": method, "path": path, "status": None,
                                  "dt_s": round(time.time() - t0, 4),
                                  "error": repr(exc)[:200]})
            raise
        dt = time.time() - t0
        text = raw.decode("utf-8", "replace")
        try:
            obj = json.loads(text)
            parsed = True
        except Exception:
            obj, parsed = None, False
        self.requests.append({"method": method, "path": path, "status": status,
                              "dt_s": round(dt, 4), "error": err})
        return {"status": status, "json": obj, "text": text,
                "raw_sha256": sha256_bytes(raw), "dt_s": round(dt, 4),
                "json_parsed": parsed}

    def get(self, path, timeout=None):
        return self.request("GET", path, timeout=timeout)

    def post_json(self, path, body, timeout=None):
        return self.request("POST", path, body=body, timeout=timeout)

    def motion_commands(self):
        """除 POST /run 之外的写命令（用于证据：应为空）。"""
        bad = []
        for r in self.requests:
            if r["method"] != "GET" and r["path"].split("?")[0] != "/run":
                bad.append("%s %s" % (r["method"], r["path"]))
        return bad


class _InterruptClient(BridgeClient):
    """selftest 用：POST /run 时抛 KeyboardInterrupt（验证 SIGINT 落盘路径）。"""

    def post_json(self, path, body, timeout=None):
        self.requests.append({"method": "POST", "path": path, "status": None,
                              "dt_s": 0.0, "error": "KeyboardInterrupt(injected)"})
        raise KeyboardInterrupt()


# ── mock bridge（仅 --selftest；stdout 场景证明脚本自身稳定） ──────────────
class MockState(object):
    def __init__(self, cfg):
        self.cfg = cfg
        self.lock = threading.Lock()
        self.counts = {"status": 0, "plan": 0, "rawlog": 0, "esp": 0, "run": 0}

    def bump(self, key):
        with self.lock:
            self.counts[key] += 1
            return self.counts[key]


def _mock_handler(state):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.0"

        def log_message(self, *_args):
            pass

        def _send(self, code, obj):
            raw = json.dumps(obj, ensure_ascii=False).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            try:                                   # 客户端超时/主动断开时不要刷 traceback
                self.wfile.write(raw)
            except Exception:
                self.close_connection = True

        def _send_raw(self, code, raw):
            self.send_response(code)
            self.send_header("Content-Type", "text/plain")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            try:
                self.wfile.write(raw)
            except Exception:
                self.close_connection = True

        def do_GET(self):
            path = self.path.split("?")[0]
            cfg = state.cfg
            if path == "/ping":
                self._send(200, {"ok": True})
            elif path == "/status":
                state.bump("status")
                # 跑完后 /status 用 post_status（验证末腿转向后的航向复核）
                post = cfg.get("post_status")
                if post and state.counts.get("run", 0) > 0:
                    self._send(200, post)
                else:
                    self._send(200, cfg["status"])
            elif path == "/plan":
                idx = state.bump("plan") - 1
                seq = cfg.get("plan_seq")
                self._send(200, seq[min(idx, len(seq) - 1)] if seq else cfg["plan"])
            elif path == "/rawlog":
                state.bump("rawlog")
                self._send(200, cfg.get("rawlog") or {"ok": True, "bytes": 0, "lines": []})
            elif path == "/esp/state":
                state.bump("esp")
                if cfg.get("esp_state") is None:
                    self._send(404, {"error": "not found"})
                else:
                    self._send(200, cfg["esp_state"])
            else:
                self._send(404, {"error": "not found", "path": path})

        def do_POST(self):
            path = self.path.split("?")[0]
            try:                                   # 先把请求体读完，避免 HTTP/1.0 提前回包导致连接复位
                n = int(self.headers.get("Content-Length") or 0)
                if n > 0:
                    self.rfile.read(n)
            except Exception:
                pass
            if path != "/run":
                self._send(404, {"error": "not found"})
                return
            idx = state.bump("run") - 1
            seq = state.cfg.get("run_seq") or [{"kind": "ok"}]
            beh = seq[min(idx, len(seq) - 1)]
            kind = beh.get("kind", "ok")
            if kind == "timeout":
                time.sleep(float(beh.get("sleep", 3.0)))
                self._send(200, {"ok": True, "mode": "continuous", "legs_done": 0,
                                 "legs_total": 0, "elapsed_s": 0.0, "legs": []})
            elif kind == "drop":
                self.close_connection = True
            elif kind == "malformed":
                self._send_raw(200, b"this-is-not-json")
            elif kind == "http409":
                self._send(409, {"ok": False, "error": beh.get("error", "plan_id 不匹配"),
                                 "rejected_by": beh.get("rejected_by", "plan_id")})
            else:
                self._send(200, beh.get("result") or _ok_run_result())

    return Handler


class MockBridge(object):
    def __init__(self, cfg):
        self.state = MockState(cfg)
        self.httpd = ThreadingHTTPServer(("127.0.0.1", 0), _mock_handler(self.state))
        self.httpd.daemon_threads = True
        self.thread = threading.Thread(target=self.httpd.serve_forever, kwargs={"poll_interval": 0.02})
        self.thread.daemon = True

    def __enter__(self):
        self.thread.start()
        return self

    def __exit__(self, *_exc):
        try:
            self.httpd.shutdown()
            self.httpd.server_close()
        except Exception:
            pass
        self.thread.join(timeout=2.0)
        return False

    @property
    def host(self):
        return "127.0.0.1"

    @property
    def port(self):
        return self.httpd.server_address[1]


# ── 默认 fixtures（selftest 用） ───────────────────────────────────────────
def _default_status(calibrated=True, moving=False):
    return {
        "x": 2250, "y": 150, "heading_deg": -179.9,
        "calibrated": calibrated, "moving": moving,
        "serial": {"open": True, "frames": 1000, "frame_age_s": 0.05},
        "boot": {"reason": 4, "seq": 1, "age_s": 100.0},
        "radar": {"complete": True, "age_s": 0.1, "obstacle_count": 3,
                  "obstacles": [], "truncated": False},
        "events": [{"age_s": 1.2, "text": "到位事件 平移完成 (2050,1200) 90.00°"},
                   {"age_s": 0.4, "text": "真实运行完成"}],
        "last_arrived": {"reason": 0, "x": 2050, "y": 1200, "yaw_deg": 90.0,
                         "at": time.time() - 1.0},
        "connected": True,
    }


def _default_plan(zone=1, plan_id="selftestplan1", feasible=True, legs=None):
    if legs is None:
        legs = [
            {"label": "L1", "steps": [{"move": [2050, 150], "speed": 1000},
                                      {"turn": 90},
                                      {"move": [2050, 1200], "speed": 1000}]},
            {"label": "L2", "steps": [{"move": [1200, 1200], "speed": 1000},
                                      {"turn": 180}]},
        ]
    return {
        "ok": True, "feasible": feasible, "reason": None if feasible else "NO_PATH",
        "plan_id": plan_id, "steps": [],
        "legs": legs,
        "inputs": {"zone": zone, "graph_version": 6, "corner_r_mm": 94.0,
                   "blocked_nodes": [], "cut_edges": [],
                   "obstacles_used": [], "obstacles_deduped": [],
                   "route": [], "car": {"x": 2250.0, "y": 150.0, "heading_deg": 180.0}},
    }


def _default_post_status(heading_deg=0.0):
    """mock 的 post /status（末腿 trailing turn 之后）：heading 与 turns.target 对齐=0°。"""
    st = _default_status()
    st.update({"x": 1200.0, "y": 1200.0, "heading_deg": heading_deg,
               "last_arrived": {"reason": 1, "x": 1200, "y": 1200,
                                "yaw_deg": heading_deg, "at": time.time() - 0.2}})
    return st


def _ok_run_result(legs_total=2, elapsed_s=8.9):
    # elapsed = Σdt(2.9+4.0) + Σturn(1.4) + entry_reset(0.4) + residual(0.2) = 8.9
    return {
        "ok": True, "mode": "continuous", "zone": 1,
        "legs_total": legs_total, "legs_done": legs_total, "elapsed_s": elapsed_s,
        "reset": {"zone_x": 2250, "zone_y": 150, "heading_deg": 180.0,
                  "readback": {"x": 2250, "y": 150, "heading_deg": -179.99,
                               "calibrated": True},
                  "heading_err_deg": 0.01},
        "legs": [
            {"i": 1, "label": "L1", "points": 2, "speed": 1000, "last": [2050, 1200],
             "x": 2050, "y": 1200, "heading_deg": 90.0, "err_mm": 1.2, "dt_s": 2.9, "reason": 0},
            {"i": 2, "label": "L2", "points": 1, "speed": 1000, "last": [1200, 1200],
             "x": 1200, "y": 1200, "heading_deg": 180.0, "err_mm": 2.0, "dt_s": 4.0,
             "reason": 0,
             "turns": [{"target": 0.0, "rel_sum": 180.0, "reason": 1, "dt_s": 1.4}]},
        ],
        "failed_leg": None, "error": None, "plan_id": "selftestplan1",
    }


def _default_rawlog():
    return {"ok": True, "bytes": 1234, "lines": [
        {"age_s": 30.0, "text": "[M] FW build 2026-10-23 chassis_plus rewrite=linear-actions "
                               "map=field-pose cmdq=16 path=0x0C kf=on stn=0x17 turnmeas=0x18 imu=bias2"},
        {"age_s": 20.0, "text": "[R] Route task OK (core0)"},
        {"age_s": 10.0, "text": "[B] BOOT reason=4 seq=1"},
        {"age_s": 2.0, "text": "[I] gyro bias = -0.0500 deg/s"},
    ]}


def _make_fw_like(sha=None, nbytes=4096):
    """生成一个"本地固件 bin"（selftest 里与 mock /esp/state 对齐）。"""
    data = (b"GC2027-SELFTEST-FW\x00" * (nbytes // 20 + 1))[:nbytes]
    if sha is not None:                       # 只校验身份口径：直接构造 mock 记录即可
        return data, sha
    return data, sha256_bytes(data)


# ── 证据与分析 ─────────────────────────────────────────────────────────────
def _leg_points(leg):
    pts = []
    for st in (leg.get("steps") or ()):
        if isinstance(st, dict) and "move" in st:
            mv = st["move"]
            pts.append((float(mv[0]), float(mv[1])))
    return pts


def _leg_trailing_turns(leg):
    turns, seen_move = [], False
    for st in (leg.get("steps") or ()):
        if not isinstance(st, dict):
            continue
        if "move" in st:
            seen_move = True
            turns = []
        elif "turn" in st and seen_move:
            turns.append(float(st["turn"]))
    return turns


def _leg_speed(leg):
    speeds = [int(st.get("speed", 1000)) for st in (leg.get("steps") or ())
              if isinstance(st, dict) and "move" in st]
    return min(speeds) if speeds else None


def analyze_run(plan, run_json, post_status=None):
    """按 PROD_ACCEPTANCE §5.1 判定；返回 (violations, per_leg, summary, checks)。

    协议语义（与桥 sequence.py 一致，不改阈值）：
    * legs[i].heading_deg = **该腿 move 到位后、trailing turn 之前**的实测航向；
      §5.1.5 的对照 = plan 该腿**末段 move 的方向**（0x0C 无 end_h：到站航向=末段切线方向）。
    * legs[i].turns[] = 腿末 trailing turn 记录：reason 0=平移完成、1=转向完成（**1 属成功**），
      target = 桥用"当时 /status 航向 + 相对角和"算出的绝对目标（Map 累计，不是场地标称 180）。
      §5.1.2 对 trailing turn 的判据 = reason∈{0,1} 且 target 与 (pre-turns 实测航向+rel_sum) 一致（≤1°）。
    * post-turn 航向：只有末腿的 trailing turn 是整趟最后一动作，用 post /status 的 heading_deg
      与 turns[].target 比较（≤1°）。
    * §5.1.4 时长分解：elapsed = Σlegs.dt_s + Σturns.dt_s + 入口重置等待 + 残差；
      每腿 dt_s 已含 MOVE_SETTLE_MS=100 腿末停稳，0.1×legs **不重复扣**；残差∈[0,0.5]s。
    每条判据产出 check：{criterion,name,pass,field,value}，失败同时进 violations，便于复算。
    """
    violations = []
    checks = []

    def check(cid, name, ok, field, value):
        ok = bool(ok)
        checks.append({"criterion": cid, "name": name, "pass": ok,
                       "field": field, "value": value})
        if not ok:
            violations.append("%s %s（field=%s value=%r）" % (cid, name, field, value))
        return ok

    per_leg = []
    legs_plan = plan.get("legs") or []
    inputs = plan.get("inputs") or {}
    zone = inputs.get("zone")
    start = ZONES.get(int(zone)) if zone in (1, 2) else None
    prev = start
    resp_legs = (run_json or {}).get("legs") or []
    by_i = {}
    for rec in resp_legs:
        try:
            by_i[int(rec.get("i"))] = rec
        except Exception:
            pass
    post_heading = None
    if isinstance(post_status, dict):
        try:
            post_heading = float(post_status.get("heading_deg"))
        except (TypeError, ValueError):
            post_heading = None

    for idx, leg in enumerate(legs_plan, 1):
        pts = _leg_points(leg)
        trailing_plan = _leg_trailing_turns(leg)
        if not pts:
            per_leg.append({"i": idx, "label": leg.get("label"), "ok": False,
                            "note": "plan_leg_without_move"})
            violations.append("leg%d: plan 腿没有 move 点" % idx)
            continue
        chain = ([prev] if prev is not None else []) + pts
        pre_expected = heading_of(chain[-2], chain[-1]) if len(chain) >= 2 else DOCK_HEADING_DEG
        rec = by_i.get(idx)
        row = {"i": idx, "label": leg.get("label"), "points_plan": len(pts),
               "points_resp": None, "speed_plan": _leg_speed(leg), "speed_resp": None,
               "dt_s": None, "x": None, "y": None, "err_mm": None,
               "heading_pre_deg": None, "heading_pre_expected": round(pre_expected, 3),
               "heading_pre_err": None,
               "heading_post_deg": None, "heading_post_expected": None,
               "heading_post_err": None,
               "turns_reason": None, "turns_target": None, "turns_rel_sum": None,
               "speed_is_production_1000": None,
               "reason": None, "ok": False, "note": ""}
        if rec is None:
            row["note"] = "missing_in_response"
            violations.append("leg%d: 响应缺少该腿" % idx)
        elif rec.get("skipped"):
            row["note"] = "skipped"
            violations.append("leg%d: 响应标记 skipped" % idx)
        else:
            row["points_resp"] = rec.get("points")
            row["speed_resp"] = rec.get("speed")
            row["dt_s"] = rec.get("dt_s")
            row["x"], row["y"] = rec.get("x"), rec.get("y")
            row["err_mm"] = rec.get("err_mm")
            row["reason"] = rec.get("reason")
            reasons = []
            # §5.1.2：四腿 move 到位 reason==0（转向腿的 reason 由 turns[] 单独判）
            if not check("5.1.2", "leg%d.move_reason==0" % idx, rec.get("reason") == 0,
                         "response.legs[i].reason", rec.get("reason")):
                reasons.append("move reason=%r" % (rec.get("reason"),))
            # §5.1.3：点数/速度
            if row["points_plan"] is not None and row["points_resp"] is not None:
                check("5.1.3", "leg%d.points==plan_moves" % idx,
                      int(row["points_resp"]) == int(row["points_plan"]),
                      "response.legs[i].points vs plan leg moves",
                      [row["points_resp"], row["points_plan"]])
            # 速度判据 = 响应速度 vs 生产 planner 给出的该腿速度（planner.ROUTE_SPEED=1000）。
            # 生产配置下等价于 1000；若 plan 被改配置，这里按 plan 判，同时记 is_production_1000 供人工看。
            row["speed_is_production_1000"] = (int(row["speed_resp"]) == PRODUCTION_SPEED_MM_S
                                               if row["speed_resp"] is not None else None)
            if row["speed_plan"] is not None and row["speed_resp"] is not None:
                check("5.1.3", "leg%d.speed==plan_speed" % idx,
                      int(row["speed_resp"]) == int(row["speed_plan"]),
                      "response.legs[i].speed vs plan leg speed",
                      [row["speed_resp"], row["speed_plan"]])
            if row["dt_s"] is None:
                reasons.append("dt_s missing")
                violations.append("5.1.3 leg%d.dt_s 缺失" % idx)
            # §5.1.5 转向前：move 到位航向 vs plan 末段 move 方向（绝对场地方向）
            hdg = rec.get("heading_deg")
            if hdg is None:
                reasons.append("heading missing")
                violations.append("5.1.5 leg%d.heading_deg 缺失" % idx)
            else:
                pre_err = wrap180(float(hdg) - pre_expected)
                row["heading_pre_deg"] = hdg
                row["heading_pre_err"] = round(pre_err, 3)
                if not check("5.1.5", "leg%d.pre_turn_heading<=%.1fdeg" % (idx, HEADING_TOL_DEG),
                             abs(pre_err) <= HEADING_TOL_DEG,
                             "response.legs[i].heading_deg vs plan last-move 方向",
                             round(pre_err, 3)):
                    reasons.append("pre heading %+.2f" % pre_err)
            # trailing turn（只应在末腿；若其它腿也有同样按协议判）
            turns_resp = [t for t in (rec.get("turns") or []) if isinstance(t, dict)]
            if trailing_plan and not turns_resp:
                reasons.append("plan trailing turn 未出现在响应")
                violations.append("5.1.2 leg%d: plan 有 trailing turn 但响应 turns 为空" % idx)
            if turns_resp:
                tr_reason = [t.get("reason") for t in turns_resp]
                row["turns_reason"] = tr_reason
                # TURN_TO（0x08）成功只回 ARRIVED(1)=转向完成；reason=0 说明帧语义不符（按失败记）
                check("5.1.2", "leg%d.turns[].reason==1（转向完成）" % idx,
                      all(r == 1 for r in tr_reason),
                      "response.legs[i].turns[].reason（0x08 TURN_TO 成功=1）", tr_reason)
                if hdg is not None:
                    for t in turns_resp:
                        try:
                            tgt = float(t.get("target"))
                            rel = float(t.get("rel_sum"))
                        except (TypeError, ValueError):
                            continue
                        row["turns_target"] = round(tgt, 3)
                        row["turns_rel_sum"] = round(rel, 3)
                        exp_tgt = (float(hdg) + rel) % 360.0
                        check("5.1.2", "leg%d.turn.target==pre_heading+rel_sum" % idx,
                              abs(wrap180(tgt - exp_tgt)) <= HEADING_TOL_DEG,
                              "response.legs[i].turns[].target vs (heading_deg+rel_sum)",
                              round(wrap180(tgt - exp_tgt), 3))
                    # §5.1.5 转向后：仅末腿（其后无动作）用 post /status 航向复核
                    if idx == len(legs_plan):
                        target = row["turns_target"]
                        if post_heading is None:
                            reasons.append("post-turn heading 缺失")
                            violations.append("5.1.5 leg%d: 缺少 post /status 航向，无法复核转向后" % idx)
                        elif target is not None:
                            post_err = wrap180(post_heading - target)
                            row["heading_post_deg"] = post_heading
                            row["heading_post_expected"] = target
                            row["heading_post_err"] = round(post_err, 3)
                            if not check("5.1.5",
                                         "leg%d.post_turn_heading<=%.1fdeg" % (idx, HEADING_TOL_DEG),
                                         abs(post_err) <= HEADING_TOL_DEG,
                                         "post /status.heading_deg vs turns[].target",
                                         round(post_err, 3)):
                                reasons.append("post heading %+.2f" % post_err)
            row["ok"] = not reasons
        per_leg.append(row)
        prev = pts[-1]

    run_json = run_json or {}
    if not run_json:
        check("5.1.1", "run_response_parsed", False, "response.json", None)
    else:
        check("5.1.1", "run.ok==true", run_json.get("ok") is True,
              "response.json.ok", run_json.get("ok"))
        check("5.1.1", "run.mode==continuous", run_json.get("mode") == "continuous",
              "response.json.mode", run_json.get("mode"))
        check("5.1.1", "legs_done==legs_total",
              run_json.get("legs_done") == run_json.get("legs_total"),
              "response.json.legs_done/legs_total",
              [run_json.get("legs_done"), run_json.get("legs_total")])
        check("5.1.1", "legs_total==plan_legs",
              int(run_json.get("legs_total") or 0) == len(legs_plan),
              "response.json.legs_total vs plan legs",
              [run_json.get("legs_total"), len(legs_plan)])
        check("5.1.1", "run.error==null", not run_json.get("error"),
              "response.json.error", run_json.get("error"))
        check("5.1.1", "no_remaining_legs", not run_json.get("remaining_legs"),
              "response.json.remaining_legs", run_json.get("remaining_legs"))

    # ── §5.1.4 时长分解（elapsed = Σdt + Σturn_dt + 入口重置等待 + 残差）──
    dts = [row["dt_s"] for row in per_leg if isinstance(row.get("dt_s"), (int, float))]
    sum_dt = round(sum(dts), 3) if dts else None
    turn_dts = []
    for rec in resp_legs:
        for t in (rec.get("turns") or []):
            if isinstance(t, dict) and isinstance(t.get("dt_s"), (int, float)):
                turn_dts.append(t["dt_s"])
    sum_turn_dt = round(sum(turn_dts), 3) if turn_dts else 0.0
    elapsed = (run_json or {}).get("elapsed_s")
    reset_info = (run_json or {}).get("reset")
    entry_s = RESET_WAIT_S if (isinstance(reset_info, dict)
                               and not reset_info.get("skipped")) else 0.0
    elapsed_decomp = {"elapsed_s": elapsed, "sum_leg_dt_s": sum_dt,
                      "sum_turn_dt_s": sum_turn_dt,
                      "entry_reset_wait_s": entry_s,
                      "settle_in_leg_dt_s": SETTLE_PER_LEG_S * len(per_leg),
                      "settle_note": "每腿 dt_s 已含 MOVE_SETTLE_MS=100，不重复扣"}
    residual = None
    lo, hi = ELAPSED_RESIDUAL_RANGE
    if isinstance(elapsed, (int, float)) and sum_dt is not None:
        non_leg = round(float(elapsed) - sum_dt - sum_turn_dt, 3)
        residual = round(non_leg - entry_s, 3)
        elapsed_decomp["non_leg_non_turn_s"] = non_leg
        elapsed_decomp["residual_s"] = residual
        check("5.1.4", "elapsed_residual in [%.1f,%.1f]s（不得有未解释时间）" % (lo, hi),
              lo <= residual <= hi,
              "elapsed_s - sum(legs[].dt_s) - sum(turns[].dt_s) - entry_reset_wait",
              residual)
    else:
        check("5.1.4", "elapsed/dt 可计算", False, "response.json.elapsed_s", elapsed)

    # ── 位置残差：只记录（Map/里程计口径，非本验收判据）──
    errs = [(row["i"], row["err_mm"]) for row in per_leg
            if isinstance(row.get("err_mm"), (int, float))]
    last_rec = resp_legs[-1] if resp_legs else {}
    final_plan_pt = _leg_points(legs_plan[-1])[-1] if legs_plan and _leg_points(legs_plan[-1]) else None
    # 终点偏移两个口径都记：① PATH_LEG 到位（trailing turn 前）② 跑完 post /status
    endpoint = {"plan_final_point": list(final_plan_pt) if final_plan_pt else None,
                "map_final_pose_pre_turn": {
                    "x": (last_rec or {}).get("x"), "y": (last_rec or {}).get("y"),
                    "heading_deg": (last_rec or {}).get("heading_deg")}}
    if final_plan_pt and endpoint["map_final_pose_pre_turn"]["x"] is not None:
        dx = float(endpoint["map_final_pose_pre_turn"]["x"]) - float(final_plan_pt[0])
        dy = float(endpoint["map_final_pose_pre_turn"]["y"]) - float(final_plan_pt[1])
        endpoint["pre_turn_offset_mm"] = round((dx * dx + dy * dy) ** 0.5, 1)
    post_pose = None
    if isinstance(post_status, dict) and post_status.get("x") is not None:
        post_pose = {"x": post_status.get("x"), "y": post_status.get("y"),
                     "heading_deg": post_status.get("heading_deg")}
        endpoint["map_final_pose_post_turn"] = dict(post_pose)
        if final_plan_pt:
            dx = float(post_pose["x"]) - float(final_plan_pt[0])
            dy = float(post_pose["y"]) - float(final_plan_pt[1])
            endpoint["post_turn_offset_mm"] = round((dx * dx + dy * dy) ** 0.5, 1)
    err_stats = {"per_leg_mm": [{"i": i, "err_mm": e} for i, e in errs],
                 "max_mm": max((e for _, e in errs), default=None),
                 "mean_mm": round(sum(e for _, e in errs) / len(errs), 1) if errs else None,
                 "note": "Map 位姿 vs 该腿计划终点，只记录（里程计口径），不作判据"}

    summary = {"legs_plan": len(legs_plan),
               "legs_done": (run_json or {}).get("legs_done"),
               "legs_total": (run_json or {}).get("legs_total"),
               "mode": (run_json or {}).get("mode"),
               "elapsed_s": elapsed, "sum_dt_s": sum_dt,
               "sum_turn_dt_s": sum_turn_dt,
               "elapsed_decomp": elapsed_decomp,
               "err_mm": err_stats,
               "endpoint": endpoint,
               "post_pose": post_pose,
               "heading_tol_deg": HEADING_TOL_DEG,
               "elapsed_residual_range_s": [lo, hi],
               "speed_note": "5.1.3 速度判据 = 响应 speed vs 生产 planner 该腿 speed"
                             "（planner.ROUTE_SPEED=1000）；is_production_1000 仅记录，不单独判",
               "checks_pass": sum(1 for c in checks if c["pass"]),
               "checks_total": len(checks)}
    return violations, per_leg, summary, checks


def _preflight(client, args, evidence):
    checks, warnings, violations = {}, [], []
    started = time.time()

    # 1) host 必须是直连 IP（不允许域名：.local 每请求 +2.3s 会污染计时结论）
    checks["host"] = {"value": args.host, "direct_ip": is_direct_ip(args.host)}
    if not is_direct_ip(args.host):
        violations.append("host_not_direct_ip: --host 必须是直连 IP（实测 .local 每次请求 +2.3s）；"
                          "用 maixcam_ssh.py discover 取当前 IP")

    # 2) /status（有界等待：桥刚重启时快照字段可能还是 None；最多到 preflight 预算 10s）
    st = None
    ready_deadline = started + LIMITS["preflight_s"]
    attempts = 0
    last_err = None
    while True:
        attempts += 1
        try:
            r = client.get("/status", timeout=LIMITS["preflight_s"])
            st = r["json"]
            checks["status_http"] = {"status": r["status"], "dt_s": r["dt_s"],
                                     "json_parsed": r["json_parsed"], "attempts": attempts}
            ready = (r["status"] == 200 and isinstance(st, dict)
                     and st.get("x") is not None and st.get("calibrated") is not None)
            if ready:
                break
            last_err = "status_not_ready: x/calibrated 仍为空（桥刚启动/状态帧未到）"
        except Exception as exc:
            last_err = "status_unavailable: %r" % (exc,)
            checks["status_http"] = {"error": repr(exc)[:200], "attempts": attempts}
        if time.time() >= ready_deadline:
            violations.append(last_err or "status_unavailable")
            break
        time.sleep(0.05)          # 有界轮询（preflight 预算内；不是固定 sleep 等待）
    if isinstance(st, dict) and st.get("x") is not None:
        serial = st.get("serial") or {}
        checks["calibrated"] = {"value": st.get("calibrated")}
        if st.get("calibrated") is not True:
            violations.append("not_calibrated: /status.calibrated!=true（先按红线标定/重播种）")
        checks["moving"] = {"value": st.get("moving")}
        if st.get("moving") is not False:
            violations.append("moving_before_start: /status.moving!=false（车未静止，禁止下发）")
        checks["serial"] = {"open": serial.get("open"),
                            "frame_age_s": serial.get("frame_age_s")}
        if serial.get("open") is not True:
            violations.append("serial_closed: 桥串口未连接")
        fa = serial.get("frame_age_s")
        if isinstance(fa, (int, float)) and fa > 0.5:
            violations.append("status_stale: serial.frame_age_s=%.2fs >0.5" % fa)
        boot = st.get("boot") or {}
        if isinstance(boot.get("age_s"), (int, float)) and boot["age_s"] < 3.0:
            warnings.append("boot_age<3s：刚复位，建议等稳定（不阻塞）")

    # 3) /esp/state + 本地固件身份比对
    fw = {"local_path": args.fw_bin, "local_exists": os.path.isfile(args.fw_bin)}
    if fw["local_exists"]:
        try:
            fw["local_bytes"] = os.path.getsize(args.fw_bin)
            fw["local_sha256"] = sha256_file(args.fw_bin)
        except Exception as exc:
            fw["local_error"] = repr(exc)[:200]
            warnings.append("local_firmware_read_error")
    else:
        warnings.append("local_firmware_bin_missing: %s" % args.fw_bin)
    try:
        r = client.get("/esp/state", timeout=LIMITS["preflight_s"])
        esp = r["json"] if isinstance(r["json"], dict) else None
        fw["esp_state"] = {"status": r["status"],
                           "available": bool(esp and esp.get("ok")),
                           "phase": (esp or {}).get("esp", {}).get("phase")
                           if isinstance((esp or {}).get("esp"), dict) else None}
        rec = ((esp or {}).get("esp") or {}).get("firmware") or {}
        if rec:
            fw["device_sha256"] = rec.get("sha256")
            fw["device_bytes"] = rec.get("bytes")
            if fw.get("local_sha256") and rec.get("sha256"):
                fw["match_sha256"] = fw["local_sha256"] == rec.get("sha256")
                if not fw["match_sha256"]:
                    violations.append("firmware_mismatch: 本地 firmware.bin sha256=%s != 桥记录 %s"
                                      % (fw["local_sha256"][:12], (rec.get("sha256") or "")[:12]))
        elif r["status"] == 404:
            fw["esp_state"]["available"] = False
            warnings.append("esp_state_unavailable: 桥未启用/不存在 /esp/state（固件身份无法比对）")
        elif r["status"] == 200 and not rec:
            warnings.append("firmware_identity_unavailable: /esp/state 的 esp.firmware 为空"
                            "（桥无烧录记录），无法比对 sha256（记录 device_sha256=null）")
    except Exception as exc:
        fw["esp_state"] = {"error": repr(exc)[:200]}
        warnings.append("esp_state_unreachable: %r" % (exc,))
    fw["identity_verified"] = bool(fw.get("match_sha256") is True)
    checks["firmware"] = fw

    # 4) /plan（有界等待：计划要由桥的 planner 现算，桥刚启动时可能短暂不可用）
    plan = None
    plan_deadline = min(started + LIMITS["preflight_s"], time.time() + LIMITS["preflight_s"])
    plan_attempts = 0
    plan_err = None
    while True:
        plan_attempts += 1
        try:
            r = client.get("/plan", timeout=LIMITS["preflight_s"])
            plan = r["json"] if isinstance(r["json"], dict) else None
            checks["plan_http"] = {"status": r["status"], "dt_s": r["dt_s"],
                                   "attempts": plan_attempts}
            if isinstance(plan, dict) and "ok" in plan:
                break
            plan_err = "plan_unavailable: /plan 返回非 JSON/缺 ok 字段"
        except Exception as exc:
            plan_err = "plan_unavailable: %r" % (exc,)
            checks["plan_http"] = {"error": repr(exc)[:200], "attempts": plan_attempts}
        if time.time() >= plan_deadline:
            violations.append(plan_err or "plan_unavailable")
            break
        time.sleep(0.05)
    if isinstance(plan, dict):
        inputs = plan.get("inputs") or {}
        legs = plan.get("legs") or []
        checks["plan"] = {"ok": plan.get("ok"), "feasible": plan.get("feasible"),
                          "reason": plan.get("reason"), "plan_id": plan.get("plan_id"),
                          "legs": len(legs), "zone": inputs.get("zone"),
                          "graph_version": inputs.get("graph_version"),
                          "corner_r_mm": inputs.get("corner_r_mm"),
                          "blocked_nodes": inputs.get("blocked_nodes"),
                          "obstacles_used": inputs.get("obstacles_used"),
                          "obstacles_deduped": inputs.get("obstacles_deduped")}
        if plan.get("ok") is not True:
            violations.append("plan_not_ok: GET /plan ok!=true")
        if plan.get("feasible") is not True:
            violations.append("plan_infeasible: reason=%r" % (plan.get("reason"),))
        if not legs:
            violations.append("plan_no_legs: 无 legs，无法下发生产连续运行")
        if inputs.get("zone") not in (1, 2):
            violations.append("plan_zone_invalid: %r" % (inputs.get("zone"),))
        for i, lg in enumerate(legs, 1):
            n = len(_leg_points(lg))
            if n < 1 or n > 14:
                violations.append("leg%d_points_out_of_range: %d（0x0C 单帧 1..14）" % (i, n))
    else:
        plan = None

    # 5) /rawlog（只读；给证据留固件日志片段）
    try:
        r = client.get("/rawlog", timeout=LIMITS["preflight_s"])
        raw = r["json"] if isinstance(r["json"], dict) else {}
        lines = raw.get("lines") or []
        matched = [ln for ln in lines
                   if any(tok in (ln.get("text") or "") for tok in RAWLOG_MATCH)]
        calib = [ln for ln in lines
                 if "Map calibrate" in (ln.get("text") or "")
                 or "Map seeded" in (ln.get("text") or "")]
        flash_logs = [ln for ln in lines
                      if "固件已接收" in (ln.get("text") or "")
                      or "[flash]" in (ln.get("text") or "")
                      or "sha256=" in (ln.get("text") or "")]
        can_err = [ln for ln in lines if "ERR_PASSIVE" in (ln.get("text") or "")]
        checks["rawlog"] = {"status": r["status"], "lines": len(lines),
                            "bytes": raw.get("bytes"), "matched": len(matched),
                            "external_calibrate_events": len(calib),
                            "flash_log_events": len(flash_logs),
                            "can_err_passive_lines": len(can_err)}
        evidence["rawlog_preflight"] = {"matched": matched[-80:],
                                        "external_calibrate_events": calib[-10:],
                                        "flash_events": flash_logs[-10:],
                                        "can_err_passive": can_err[-10:],
                                        "can_err_passive_lines": len(can_err),
                                        "rawlog_sha256": sha256_text(json_canonical(lines))}
        checks["firmware"]["last_flash_log"] = flash_logs[-5:]
    except Exception as exc:
        checks["rawlog"] = {"error": repr(exc)[:200]}
        warnings.append("rawlog_unreachable: %r" % (exc,))

    evidence["preflight"] = {"checks": checks, "warnings": warnings,
                             "violations": violations,
                             "duration_s": round(time.time() - started, 3)}
    return plan, st, violations, warnings


def _requests_summary(requests):
    """证据用：请求分类（本脚本只允许 GET + 单次 POST /run；外部命令不在 requests 里）。"""
    out = {"get": 0, "post_run": 0, "other": [], "total": len(requests or [])}
    for r in requests or ():
        if r.get("method") == "GET":
            out["get"] += 1
        elif r.get("method") == "POST" and r.get("path", "").split("?")[0] == "/run":
            out["post_run"] += 1
        else:
            out["other"].append("%s %s" % (r.get("method"), r.get("path")))
    return out


def _post_status_and_rawlog(client, evidence):
    out = {}
    try:
        r = client.get("/status", timeout=LIMITS["preflight_s"])
        out["status"] = {"http_status": r["status"], "dt_s": r["dt_s"],
                         "json": r["json"]}
    except Exception as exc:
        out["status"] = {"error": repr(exc)[:200]}
    try:
        r = client.get("/rawlog", timeout=LIMITS["preflight_s"])
        raw = r["json"] if isinstance(r["json"], dict) else {}
        lines = raw.get("lines") or []
        matched = [ln for ln in lines
                   if any(tok in (ln.get("text") or "") for tok in RAWLOG_MATCH)]
        calib = [ln for ln in lines
                 if "Map calibrate" in (ln.get("text") or "")
                 or "Map seeded" in (ln.get("text") or "")]
        out["rawlog"] = {"http_status": r["status"], "lines": len(lines),
                         "matched": matched[-120:],
                         "external_calibrate_events": calib[-10:],
                         "can_err_passive_lines": sum(1 for ln in lines
                                                      if "ERR_PASSIVE" in (ln.get("text") or "")),
                         "rawlog_sha256": sha256_text(json_canonical(lines))}
    except Exception as exc:
        out["rawlog"] = {"error": repr(exc)[:200]}
    evidence["post"] = out
    return out


def _evidence_skeleton(args, mode):
    started = now_cst()
    script_path = os.path.abspath(__file__)
    try:
        script_sha = sha256_file(script_path)
    except Exception:
        script_sha = None
    return {
        "schema": SCHEMA, "script_version": VERSION, "mode": mode,
        "started_at": iso_cst(started),
        "script": {"path": script_path, "sha256": script_sha},
        "host": {"hostname": socket.gethostname(), "platform": platform.platform(),
                 "python": sys.version.split()[0]},
        "target": {"host": args.host, "port": args.port,
                   "base": "http://%s:%d" % (args.host, args.port),
                   "direct_ip": is_direct_ip(args.host)},
        "limits": dict(LIMITS, run_s=float(args.run_timeout)),
        "firmware": {"local_path": args.fw_bin},
        "preflight": None, "plan": None, "attempts": [], "response": None,
        "post": None, "rawlog_preflight": None, "analysis": None,
        "exceptions": [], "warnings": [], "finished_at": None,
    }


_EVIDENCE_SEQ = itertools.count(1)


def _evidence_path(args, evidence):
    out_dir = args.out_dir or EVIDENCE_DIR
    try:
        os.makedirs(out_dir, exist_ok=True)
    except Exception:
        out_dir = tempfile.mkdtemp(prefix="accept_evidence_")
    plan_id = ""
    try:
        plan_id = str((evidence.get("plan") or {}).get("plan_id") or "")
    except Exception:
        plan_id = ""
    safe = "".join(ch for ch in plan_id if ch.isalnum() or ch in "-_")[:32] or "noplan"
    tag = args.tag or "run"
    t = now_cst()
    # 毫秒 + 进程内序号：--repeat 连跑时同秒多份证据不会互相覆盖
    fname = "accept_%s_%03dms_%s_%04d_%s.json" % (
        t.strftime("%Y%m%dT%H%M%S"), t.microsecond // 1000, safe, next(_EVIDENCE_SEQ), tag)
    return os.path.join(out_dir, fname)


def _write_evidence(evidence, args):
    path = _evidence_path(args, evidence)
    evidence["finished_at"] = iso_cst()
    try:
        with open(path, "w", encoding="utf-8") as f:
            json.dump(evidence, f, ensure_ascii=False, indent=1)
        return path
    except Exception as exc:
        print("[WARN] 证据写入失败：%r" % (exc,), file=sys.stderr)
        return None


def _print_leg_table(evidence):
    rows = ((evidence.get("analysis") or {}).get("per_leg") or [])
    if not rows:
        return
    print("%-3s %-8s %4s %6s %6s %9s %9s %8s %9s %9s %8s %8s %5s %s" % (
        "#", "leg", "pts", "speed", "dt_s", "h_pre_exp", "h_pre_act", "dh_pre",
        "h_post_exp", "h_post_act", "dh_post", "err_mm", "rsn", "ok"))
    for r in rows:
        print("%-3s %-8s %4s %6s %6s %9s %9s %8s %9s %9s %8s %8s %5s %s" % (
            r.get("i"), (r.get("label") or "")[:8], r.get("points_resp"),
            r.get("speed_resp"), r.get("dt_s"),
            r.get("heading_pre_expected"), r.get("heading_pre_deg"),
            r.get("heading_pre_err"),
            r.get("heading_post_expected"), r.get("heading_post_deg"),
            r.get("heading_post_err"),
            r.get("err_mm"), r.get("reason"), "Y" if r.get("ok") else "N"))
    s = (evidence.get("analysis") or {}).get("summary") or {}
    d = s.get("elapsed_decomp") or {}
    print("legs_done/total=%s/%s  mode=%s  判据通过 %s/%s"
          % (s.get("legs_done"), s.get("legs_total"), s.get("mode"),
             s.get("checks_pass"), s.get("checks_total")))
    print("elapsed_s=%s  Σleg_dt_s=%s  Σturn_dt_s=%s  entry_reset_s=%s  residual_s=%s"
          "  (settle %.1fs 已含在 Σdt 内)"
          % (d.get("elapsed_s"), d.get("sum_leg_dt_s"), d.get("sum_turn_dt_s"),
             d.get("entry_reset_wait_s"), d.get("residual_s"),
             d.get("settle_in_leg_dt_s") or 0))
    err = s.get("err_mm") or {}
    ep = s.get("endpoint") or {}
    print("err_mm: max=%s mean=%s（记录项，非判据）  计划终点=%s  "
          "pre-turn 偏移=%smm（响应 legs[last]）  post/turn 偏移=%smm（post /status）"
          % (err.get("max_mm"), err.get("mean_mm"), ep.get("plan_final_point"),
             ep.get("pre_turn_offset_mm"), ep.get("post_turn_offset_mm")))
    for v in ((evidence.get("analysis") or {}).get("violations") or []):
        print("  VIOLATION: %s" % v)


def run_accept(args, emit=True):
    """执行一次验收流程（selftest/dry-run/实跑共用）。返回 (exit_code, evidence, path)。"""
    evidence = _evidence_skeleton(args, "dry_run" if args.dry_run else "run")
    client = BridgeClient(args.host, args.port)
    path = None
    try:
        plan, status, violations, warnings = _preflight(client, args, evidence)
        evidence["warnings"] = warnings
        evidence["status_preflight"] = status
        evidence["firmware"] = ((evidence.get("preflight") or {}).get("checks")
                                or {}).get("firmware")
        have_plan = (not args.dry_run) and not violations
        if args.dry_run:
            if isinstance(plan, dict):
                # dry-run 也把 plan 记进证据（文件名/汇总用它；仍不发送任何 POST）
                evidence["plan"] = {
                    "fetched_at": iso_cst(),
                    "plan_id": plan.get("plan_id"),
                    "plan_sha256": sha256_text(json_canonical(plan.get("legs") or [])),
                    "feasible": plan.get("feasible"), "reason": plan.get("reason"),
                    "inputs": plan.get("inputs") or {},
                    "legs": plan.get("legs") or [],
                }
            evidence["analysis"] = {"mode": "dry_run", "violations": [],
                                    "per_leg": [],
                                    "summary": {"plan_id": (plan or {}).get("plan_id"),
                                                "legs": len((plan or {}).get("legs") or [])}}
            evidence["requests"] = list(client.requests)
            # dry-run 只允许 GET：任何 POST（包括 /run）都记违例
            evidence["unexpected_commands"] = [("%s %s" % (r["method"], r["path"]))
                                               for r in client.requests if r["method"] != "GET"]
            if evidence["unexpected_commands"]:
                violations = list(violations) + [
                    "unexpected_commands: %s" % evidence["unexpected_commands"]]
            evidence["requests_summary"] = _requests_summary(client.requests)
            path = _write_evidence(evidence, args)
            if emit:
                p = plan or {}
                inp = p.get("inputs") or {}
                print("[dry-run] feasible=%s legs=%d plan_id=%s zone=%s gv=%s corner_r=%s "
                      "dedup=%s" % (p.get("feasible"), len(p.get("legs") or []),
                                    p.get("plan_id"), inp.get("zone"),
                                    inp.get("graph_version"), inp.get("corner_r_mm"),
                                    inp.get("obstacles_deduped_count")))
                for v in violations:
                    print("  PREFLIGHT VIOLATION: %s" % v)
                print("[dry-run] post_sent=%d unexpected_commands=%s external_calibrations=%d evidence=%s"
                      % (sum(1 for r in client.requests if r["method"] != "GET"),
                         evidence["unexpected_commands"],
                         len((evidence.get("rawlog_preflight") or {})
                             .get("external_calibrate_events") or []), path))
            return (EXIT_PASS if not violations else EXIT_FAIL), evidence, path

        if not have_plan:
            evidence["analysis"] = {"violations": violations, "per_leg": [], "summary": {}}
            evidence["requests"] = list(client.requests)
            path = _write_evidence(evidence, args)
            if emit:
                print("PREFLIGHT FAIL（未发送任何 POST）")
                for v in violations:
                    print("  VIOLATION: %s" % v)
                print("evidence=%s" % path)
            return EXIT_FAIL, evidence, path

        inputs = plan.get("inputs") or {}
        zone = inputs.get("zone")
        legs = plan.get("legs") or []
        evidence["plan"] = {
            "fetched_at": iso_cst(),
            "plan_id": plan.get("plan_id"),
            "plan_sha256": sha256_text(json_canonical(legs)),
            "feasible": plan.get("feasible"),
            "reason": plan.get("reason"),
            "inputs": inputs,
            "legs": legs,
        }
        body = {"zone": zone, "reset": True,
                "plan_id": plan.get("plan_id"), "legs": legs}
        evidence["plan_executed"] = {
            "plan_id": plan.get("plan_id"), "feasible": plan.get("feasible"),
            "inputs": inputs, "legs": legs, "after_refetch": False,
            "plan_sha256": sha256_text(json_canonical(legs))}
        retried = False
        run_resp = None
        while True:
            attempt = {"sent_at": iso_cst(), "body_sha256": sha256_text(json_canonical(body)),
                       "plan_id": body.get("plan_id"), "http_status": None,
                       "dt_s": None, "json_parsed": None, "text_sha256": None,
                       "error": None,
                       # 逐字存证：实际发出的请求体原文（可直接复核，不靠重构）
                       "request_body": body,
                       "request_body_json": json_canonical(body)}
            evidence["attempts"].append(attempt)
            try:
                run_resp = client.post_json("/run", body, timeout=float(args.run_timeout))
            except Exception as exc:
                attempt["error"] = repr(exc)[:300]
                evidence["exceptions"].append("run_request: %r" % (exc,))
                evidence["requests"] = list(client.requests)
                # §8：不能假设车停了——超时/断连后补一次只读 /status + /rawlog
                try:
                    _post_status_and_rawlog(client, evidence)
                except Exception as exc2:
                    evidence["exceptions"].append("post_status_after_timeout: %r" % (exc2,))
                evidence["analysis"] = {"violations": ["run_request_failed: %r" % (exc,)],
                                        "per_leg": [], "summary": {}}
                path = _write_evidence(evidence, args)
                if emit:
                    print("[RUNTIME] POST /run 未完成（超时/断连）：%r" % (exc,))
                    print("  不重发；已写部分证据 evidence=%s" % path)
                return EXIT_RUNTIME, evidence, path
            attempt["http_status"] = run_resp["status"]
            attempt["dt_s"] = run_resp["dt_s"]
            attempt["json_parsed"] = run_resp["json_parsed"]
            attempt["text_sha256"] = run_resp["raw_sha256"]
            if run_resp["status"] == 409 and isinstance(run_resp["json"], dict) \
                    and run_resp["json"].get("rejected_by") == "plan_id" and not retried:
                retried = True
                attempt["rejected_by"] = "plan_id"
                try:
                    rp = client.get("/plan", timeout=LIMITS["preflight_s"])
                    new_plan = rp["json"] if isinstance(rp["json"], dict) else None
                except Exception as exc:
                    new_plan = None
                    evidence["exceptions"].append("plan_refetch: %r" % (exc,))
                if not new_plan or new_plan.get("feasible") is not True \
                        or not (new_plan.get("legs") or []):
                    violations.append("plan_id_conflict: 409 后重取 plan 仍不可用")
                    evidence["plan"]["refetch"] = new_plan
                    break
                evidence["plan"]["refetch"] = {
                    "fetched_at": iso_cst(), "plan_id": new_plan.get("plan_id"),
                    "plan_sha256": sha256_text(json_canonical(new_plan.get("legs") or [])),
                    "feasible": new_plan.get("feasible"),
                    "inputs": new_plan.get("inputs") or {},
                    "legs": new_plan.get("legs") or []}
                evidence["plan_executed"] = {
                    "plan_id": new_plan.get("plan_id"),
                    "feasible": new_plan.get("feasible"),
                    "inputs": new_plan.get("inputs") or {},
                    "legs": new_plan.get("legs") or [],
                    "after_refetch": True,
                    "plan_sha256": sha256_text(json_canonical(new_plan.get("legs") or []))}
                plan = new_plan
                legs = plan.get("legs") or []
                body = {"zone": (plan.get("inputs") or {}).get("zone"),
                        "reset": True, "plan_id": plan.get("plan_id"), "legs": legs}
                continue
            break

        run_json = run_resp["json"] if run_resp else None
        evidence["response"] = {"http_status": run_resp["status"] if run_resp else None,
                                "wall_dt_s": run_resp["dt_s"] if run_resp else None,
                                "json_parsed": run_resp["json_parsed"] if run_resp else None,
                                "text_sha256": run_resp["raw_sha256"] if run_resp else None,
                                "json": run_json}
        _post_status_and_rawlog(client, evidence)
        evidence["requests"] = list(client.requests)
        bad_cmds = client.motion_commands()
        post_status_json = (((evidence.get("post") or {}).get("status") or {}).get("json")
                            or {})
        violations2, per_leg, summary, checks = analyze_run(plan, run_json, post_status_json)
        if bad_cmds:
            violations2.append("unexpected_commands: %s" % bad_cmds)
        if run_resp and run_resp["status"] != 200:
            violations2.append("run_http_status=%r" % (run_resp["status"],))
        if run_resp and not run_resp["json_parsed"]:
            violations2.append("run_response_not_json")
        evidence["request"] = {"path": "/run", "method": "POST",
                               "body": body,
                               "body_sha256": sha256_text(json_canonical(body)),
                               "body_json": json_canonical(body)}
        evidence["analysis"] = {"violations": violations2, "per_leg": per_leg,
                                "summary": summary, "checks": checks,
                                "unexpected_commands": bad_cmds}
        evidence["requests_summary"] = _requests_summary(client.requests)
        path = _write_evidence(evidence, args)
        if emit:
            print("RUN: http=%s wall=%.2fs elapsed_s=%s ok=%s error=%s"
                  % (evidence["response"]["http_status"], evidence["response"]["wall_dt_s"] or 0,
                     summary.get("elapsed_s"), (run_json or {}).get("ok"),
                     (run_json or {}).get("error")))
            _print_leg_table(evidence)
            print("unexpected_commands=%s" % bad_cmds)
            print("evidence=%s" % path)
            print("VERDICT: %s" % ("PASS" if not violations2 else "FAIL"))
        if run_resp is not None and not run_resp["json_parsed"]:
            return EXIT_RUNTIME, evidence, path
        return (EXIT_PASS if not violations2 else EXIT_FAIL), evidence, path
    except KeyboardInterrupt:
        evidence["exceptions"].append("KeyboardInterrupt")
        evidence["requests"] = list(client.requests)
        path = _write_evidence(evidence, args)
        if emit:
            print("[INTERRUPT] 已写部分证据 evidence=%s（不重发）" % path)
        return EXIT_INTERRUPT, evidence, path
    except Exception as exc:
        evidence["exceptions"].append("unexpected: %r" % (exc,))
        evidence["traceback"] = traceback.format_exc()[-4000:]
        try:
            _post_status_and_rawlog(client, evidence)
        except Exception:
            pass
        path = _write_evidence(evidence, args)
        if emit:
            print("[RUNTIME] 意外异常：%r（已写部分证据 %s）" % (exc, path))
        return EXIT_RUNTIME, evidence, path


# ── selftest ───────────────────────────────────────────────────────────────
def _args_defaults(**over):
    base = dict(host="127.0.0.1", port=8080, dry_run=False, selftest=False,
                yes=False, repeat=1, run_timeout=LIMITS["run_s"],
                out_dir=None, fw_bin=DEFAULT_FW_BIN, tag=None, quiet=False)
    base.update(over)
    return argparse.Namespace(**base)


def _selftest_case(name, cfg, args_over, expect, results):
    """跑一个 selftest 场景：mock bridge + 真实 HTTP 客户端（同一代码路径），断言退出码/counters/违例。"""
    out_dir = tempfile.mkdtemp(prefix="accept_selftest_")
    args = _args_defaults(out_dir=out_dir, **args_over)
    fails = []
    code, ev, path = EXIT_RUNTIME, {}, None
    counts = {}
    dry_summary = None
    with MockBridge(cfg) as mock:
        # host 覆盖场景（host_not_ip）保留显式 host，其余都指向 mock
        if "host" not in args_over:
            args.host = mock.host
        args.port = mock.port
        if args.dry_run:
            code, dry_summary, path = run_dry_run(args, quiet=True)
            counts = dict(mock.state.counts)
            ev = {"analysis": {"violations": []}, "requests": [],
                  "preflight": {"checks": {"plan": {"feasible": True}}}}
        elif expect.get("inject_interrupt"):
            _orig = globals()["BridgeClient"]
            globals()["BridgeClient"] = _InterruptClient
            try:
                code, ev, path = run_accept(args, emit=False)
            finally:
                globals()["BridgeClient"] = _orig
            counts = dict(mock.state.counts)
        else:
            code, ev, path = run_accept(args, emit=False)
            counts = dict(mock.state.counts)
    exp = expect
    if "code" in exp and code != exp["code"]:
        fails.append("exit=%r != %r" % (code, exp["code"]))
    if "run_calls" in exp and counts.get("run") != exp["run_calls"]:
        fails.append("run_calls=%r != %r" % (counts.get("run"), exp["run_calls"]))
    if exp.get("plan_calls_min") is not None and counts.get("plan", 0) < exp["plan_calls_min"]:
        fails.append("plan_calls=%r < %r" % (counts.get("plan"), exp["plan_calls_min"]))
    if exp.get("evidence") and not path:
        fails.append("证据未写入")
    for frag in exp.get("violation_frag") or []:
        got = (ev.get("analysis") or {}).get("violations") or []
        if not any(frag in str(v) for v in got):
            fails.append("analysis violation 未包含 %r（实得 %r）" % (frag, got[:6]))
    for frag in exp.get("violation_contains") or []:
        if frag not in json.dumps(ev, ensure_ascii=False):
            fails.append("证据未包含 %r" % frag)
    if exp.get("dry_run_summary"):
        if not dry_summary:
            fails.append("dry-run summary 缺失")
        else:
            if not dry_summary.get("schema_consistent"):
                fails.append("schema 不一致")
            if exp.get("dry_run_plan_id_varied", True) and not dry_summary.get("plan_id_varied"):
                fails.append("plan_id 变化未被记录")
            if dry_summary.get("post_requests_total") != 0:
                fails.append("dry-run 发了 POST")
    results.append((name, fails, ev, path))
    return not fails


def run_selftest(quiet=False):
    results = []
    fw_data, fw_sha = _make_fw_like()
    tmp_fw = os.path.join(tempfile.mkdtemp(prefix="accept_fw_"), "firmware.bin")
    with open(tmp_fw, "wb") as f:
        f.write(fw_data)
    fw_len = len(fw_data)
    esp_ok = {"ok": True, "esp": {"phase": "idle",
                                 "firmware": {"path": "/tmp/fw.bin", "bytes": fw_len,
                                              "sha256": fw_sha, "uploaded_at": 1.0},
                                 "ok": True}}
    base_cfg = {"status": _default_status(), "plan": _default_plan(),
                "post_status": _default_post_status(),
                "rawlog": _default_rawlog(), "esp_state": esp_ok,
                "run_seq": [{"kind": "ok"}]}
    a_ok = {"yes": True, "fw_bin": tmp_fw}

    def cfg(**over):
        c = dict(base_cfg)
        c.update(over)
        return c

    scenarios = []
    scenarios.append(("selftest_normal_run", cfg(), a_ok,
                      {"code": EXIT_PASS, "run_calls": 1, "evidence": True,
                       "violation_frag": []}))
    scenarios.append(("selftest_409_retry", cfg(
        plan_seq=[_default_plan(plan_id="P1"), _default_plan(plan_id="P2")],
        run_seq=[{"kind": "http409"}, {"kind": "ok", "result": _ok_run_result()}]),
        a_ok, {"code": EXIT_PASS, "run_calls": 2, "plan_calls_min": 2, "evidence": True}))
    scenarios.append(("selftest_409_twice", cfg(
        plan_seq=[_default_plan(plan_id="P1"), _default_plan(plan_id="P2")],
        run_seq=[{"kind": "http409"}, {"kind": "http409"}]),
        a_ok, {"code": EXIT_FAIL, "run_calls": 2, "violation_frag": ["run_http_status=409"]}))
    scenarios.append(("selftest_missing_legs", cfg(plan=_default_plan(legs=[])),
                      a_ok, {"code": EXIT_FAIL, "run_calls": 0,
                             "violation_frag": ["plan_no_legs"]}))
    scenarios.append(("selftest_uncalibrated", cfg(status=_default_status(calibrated=False)),
                      a_ok, {"code": EXIT_FAIL, "run_calls": 0,
                             "violation_frag": ["not_calibrated"]}))
    scenarios.append(("selftest_run_timeout", cfg(
        run_seq=[{"kind": "timeout", "sleep": 3.0}]),
        {"yes": True, "fw_bin": tmp_fw, "run_timeout": 1.0},
        {"code": EXIT_RUNTIME, "run_calls": 1, "evidence": True}))
    scenarios.append(("selftest_stop_reason", cfg(run_seq=[{"kind": "ok", "result": dict(
        _ok_run_result(legs_total=2, elapsed_s=3.0), ok=False, legs_done=1,
        error="STOP/BOOT/维护使执行上下文失效，不自动续发",
        remaining_legs=["L2"])}]),
        a_ok, {"code": EXIT_FAIL, "run_calls": 1,
               "violation_frag": ["run.ok==true"]}))
    scenarios.append(("selftest_malformed_json", cfg(run_seq=[{"kind": "malformed"}]),
                      a_ok, {"code": EXIT_RUNTIME, "run_calls": 1,
                             "violation_frag": ["run_response_not_json"]}))
    scenarios.append(("selftest_connection_drop", cfg(run_seq=[{"kind": "drop"}]),
                      a_ok, {"code": EXIT_RUNTIME, "run_calls": 1, "evidence": True}))
    scenarios.append(("selftest_host_not_ip", cfg(), {"yes": True, "fw_bin": tmp_fw,
                                                      "host": "localhost"},
                      {"code": EXIT_FAIL,
                       "violation_frag": ["host_not_direct_ip"]}))
    scenarios.append(("selftest_plan_id_variation", cfg(plan_seq=[
        _default_plan(plan_id="PID1"), _default_plan(plan_id="PID2"),
        _default_plan(plan_id="PID3")]),
        {"dry_run": True, "repeat": 3, "fw_bin": tmp_fw},
        {"code": EXIT_PASS, "evidence": True, "dry_run_summary": True}))
    scenarios.append(("selftest_dry_run_no_post", cfg(),
                      {"dry_run": True, "repeat": 2, "fw_bin": tmp_fw},
                      {"code": EXIT_PASS, "evidence": True, "dry_run_summary": True,
                       "dry_run_plan_id_varied": False}))
    scenarios.append(("selftest_interrupt_partial", cfg(), a_ok,
                      {"code": EXIT_INTERRUPT, "inject_interrupt": True, "evidence": True,
                       "violation_contains": ["KeyboardInterrupt"]}))
    _bad_mode = dict(_ok_run_result(), mode="steps")
    scenarios.append(("selftest_mode_not_continuous", cfg(
        run_seq=[{"kind": "ok", "result": _bad_mode}]), a_ok,
        {"code": EXIT_FAIL, "run_calls": 1,
         "violation_frag": ["run.mode==continuous"]}))
    _bad_turn = json.loads(json.dumps(_ok_run_result()))
    _bad_turn["legs"][-1]["turns"][0]["reason"] = 2
    scenarios.append(("selftest_last_turn_reason", cfg(
        run_seq=[{"kind": "ok", "result": _bad_turn}]), a_ok,
        {"code": EXIT_FAIL, "run_calls": 1,
         "violation_frag": ["turns[].reason==1"]}))
    _zero_turn = json.loads(json.dumps(_ok_run_result()))
    _zero_turn["legs"][-1]["turns"][0]["reason"] = 0
    scenarios.append(("selftest_turn_reason_zero", cfg(
        run_seq=[{"kind": "ok", "result": _zero_turn}]), a_ok,
        {"code": EXIT_FAIL, "run_calls": 1,
         "violation_frag": ["turns[].reason==1"]}))
    # 转向前航向 1.02° > 1.0° 容差：真数据就该 FAIL（不得靠改口径洗掉）
    _pre_bad = json.loads(json.dumps(_ok_run_result()))
    _pre_bad["legs"][-1]["heading_deg"] = 181.02
    _pre_bad["legs"][-1]["turns"][0].update({"target": 1.02, "rel_sum": 180.0})
    scenarios.append(("selftest_pre_turn_heading", cfg(
        run_seq=[{"kind": "ok", "result": _pre_bad}],
        post_status=_default_post_status(heading_deg=1.02)), a_ok,
        {"code": EXIT_FAIL, "run_calls": 1,
         "violation_frag": ["pre_turn_heading"]}))
    # 时长残差 0.9s > 0.5s：未解释时间 → FAIL
    _res_bad = json.loads(json.dumps(_ok_run_result(elapsed_s=9.6)))
    scenarios.append(("selftest_elapsed_residual", cfg(
        run_seq=[{"kind": "ok", "result": _res_bad}]), a_ok,
        {"code": EXIT_FAIL, "run_calls": 1,
         "violation_frag": ["5.1.4 elapsed_residual"]}))
    # 转向后航向 5° vs turns.target 0° → FAIL
    scenarios.append(("selftest_post_turn_heading", cfg(
        post_status=_default_post_status(heading_deg=5.0)), a_ok,
        {"code": EXIT_FAIL, "run_calls": 1,
         "violation_frag": ["post_turn_heading"]}))

    ok_all = True
    for name, c, over, expect in scenarios:
        try:
            ok = _selftest_case(name, c, dict(over), expect, results)
        except Exception as exc:
            results.append((name, ["异常：%r" % (exc,)], {}, None))
            ok = False
        if name == "selftest_host_not_ip":
            # 该场景不走 mock 的 host（localhost 也要能连上 mock），单独处理端口
            pass
        ok_all = ok_all and ok
        if not quiet:
            fails = results[-1][1]
            print("%-30s %s%s" % (name, "PASS" if ok else "FAIL",
                                  ("  " + "; ".join(fails)) if fails else ""))

    print("SELFTEST: %s (%d scenarios)" % ("PASS" if ok_all else "FAIL", len(results)))
    return EXIT_PASS if ok_all else EXIT_FAIL


# ── dry-run 多轮 ───────────────────────────────────────────────────────────
def _evidence_schema_sig(ev):
    def keys(d, depth=0):
        if isinstance(d, dict):
            return sorted(d.keys())
        return []
    sig = {"top": keys(ev)}
    for k in ("preflight", "plan", "analysis", "target", "script"):
        sig[k] = keys(ev.get(k))
    if isinstance(ev.get("preflight"), dict):
        sig["preflight.checks"] = keys(ev["preflight"].get("checks"))
    return sig


def run_dry_run(args, quiet=False):
    records = []
    for i in range(max(1, int(args.repeat))):
        code, ev, path = run_accept(args, emit=False)
        pchk = ((ev.get("preflight") or {}).get("checks") or {}).get("plan") or {}
        records.append({"run": i + 1, "exit": code, "path": path,
                        "plan_id": pchk.get("plan_id") or (ev.get("plan") or {}).get("plan_id"),
                        "feasible": pchk.get("feasible"),
                        "legs": pchk.get("legs"),
                        "schema": _evidence_schema_sig(ev),
                        "violations": (ev.get("preflight") or {}).get("violations") or [],
                        "post_requests": sum(1 for r in (ev.get("requests") or [])
                                             if r.get("method") != "GET")})
        if not quiet:
            print("[dry-run %d/%d] exit=%d plan_id=%s feasible=%s legs=%s post=%d evidence=%s"
                  % (i + 1, args.repeat, code, records[-1]["plan_id"],
                     records[-1]["feasible"], records[-1]["legs"],
                     records[-1]["post_requests"], path))
    schemas = [json_canonical(r["schema"]) for r in records]
    plan_ids = [r["plan_id"] for r in records]
    paths = [r["path"] for r in records if r.get("path")]
    files_exist = bool(paths) and all(os.path.isfile(p) for p in paths)
    summary = {
        "schema": SCHEMA + "/dryrun-summary", "at": iso_cst(), "target": args.host,
        "repeat": len(records), "runs": records,
        "schema_consistent": len(set(schemas)) == 1,
        "plan_ids": plan_ids, "plan_id_varied": len(set(plan_ids)) > 1,
        "post_requests_total": sum(r["post_requests"] for r in records),
        "all_exit_pass": all(r["exit"] == EXIT_PASS for r in records),
        "evidence_paths": paths,
        "distinct_evidence_files": len(set(paths)),
        "files_exist": files_exist,
    }
    out_dir = args.out_dir or EVIDENCE_DIR
    try:
        os.makedirs(out_dir, exist_ok=True)
    except Exception:
        out_dir = tempfile.mkdtemp(prefix="accept_dryrun_")
    spath = os.path.join(out_dir, "accept_dryrun_summary_%s.json"
                         % now_cst().strftime("%Y%m%dT%H%M%S"))
    with open(spath, "w", encoding="utf-8") as f:
        json.dump(summary, f, ensure_ascii=False, indent=1)
    if not quiet:
        print("schema_consistent=%s plan_id_varied=%s post_requests_total=%d "
              "distinct_files=%d/%d files_exist=%s all_exit_pass=%s"
              % (summary["schema_consistent"], summary["plan_id_varied"],
                 summary["post_requests_total"], summary["distinct_evidence_files"],
                 len(records), summary["files_exist"], summary["all_exit_pass"]))
        print("dry-run summary=%s" % spath)
    code = EXIT_PASS if (summary["all_exit_pass"] and summary["schema_consistent"]
                         and summary["post_requests_total"] == 0
                         and summary["files_exist"]
                         and summary["distinct_evidence_files"] == len(records)) else EXIT_FAIL
    return code, summary, spath


# ── CLI ────────────────────────────────────────────────────────────────────
def run_analyze(args):
    """离线复算：读一份证据 JSON（plan/response/post 均为原样），按 §5.1 重新判定，不碰设备。"""
    with open(args.analyze, "r", encoding="utf-8") as f:
        ev = json.load(f)
    plan_src = ev.get("plan_executed") or ev.get("plan") or {}
    plan = {"legs": plan_src.get("legs") or [], "inputs": plan_src.get("inputs") or {}}
    run_json = ((ev.get("response") or {}).get("json")) if isinstance(ev.get("response"), dict)         else None
    post_status = ((((ev.get("post") or {}).get("status") or {}).get("json"))
                   if isinstance(ev.get("post"), dict) else None)
    violations, per_leg, summary, checks = analyze_run(plan, run_json, post_status)
    fake = {"analysis": {"violations": violations, "per_leg": per_leg,
                         "summary": summary, "checks": checks},
            "post": ev.get("post")}
    print("analyze: %s  plan_id=%s  mode=%s" % (args.analyze,
                                                plan_src.get("plan_id"),
                                                (run_json or {}).get("mode")))
    _print_leg_table(fake)
    d = summary.get("elapsed_decomp") or {}
    print("decomp: elapsed=%s Σleg_dt=%s Σturn_dt=%s entry=%s residual=%s tolerance=%s"
          % (d.get("elapsed_s"), d.get("sum_leg_dt_s"), d.get("sum_turn_dt_s"),
             d.get("entry_reset_wait_s"), d.get("residual_s"),
             summary.get("elapsed_residual_range_s")))
    print("err_mm: %s" % json.dumps(summary.get("err_mm"), ensure_ascii=False))
    print("endpoint: %s" % json.dumps({k: summary.get(k) for k in
                                       ("endpoint", "post_pose")}, ensure_ascii=False))
    print("checks: %d/%d pass" % (summary.get("checks_pass"), summary.get("checks_total")))
    return EXIT_PASS if not violations else EXIT_FAIL


def build_argparser():
    p = argparse.ArgumentParser(
        description="生产通路验收证据采集（POST /run）。先 --selftest，再 --dry-run，最后 --yes 实跑；"
                    "--analyze 可离线复算既有 evidence JSON。")
    p.add_argument("--host", default=os.environ.get("MAIXCAM_HOST") or os.environ.get("MAIXCAM_IP"),
                   help="桥的直连 IP（必填；也可用环境变量 MAIXCAM_HOST；不支持 .local 域名默认）")
    p.add_argument("--port", type=int, default=8080)
    p.add_argument("--selftest", action="store_true", help="跑内置 mock 的 12 个稳定性场景，不碰真机")
    p.add_argument("--dry-run", action="store_true", help="只读预检 + 证据骨架，不发任何 POST")
    p.add_argument("--repeat", type=int, default=1, help="--dry-run 连续跑几轮（默认 1）")
    p.add_argument("--yes", action="store_true", help="实跑确认：已获动车授权（默认模式必须显式给出）")
    p.add_argument("--run-timeout", type=float, default=LIMITS["run_s"],
                   help="POST /run 的等待上限秒（默认 180）")
    p.add_argument("--fw-bin", default=DEFAULT_FW_BIN, help="本地固件 bin（与 /esp/state 比对身份）")
    p.add_argument("--out-dir", default=None, help="证据目录（默认 temp/landing/evidence）")
    p.add_argument("--tag", default=None, help="证据文件名后缀标签")
    p.add_argument("--quiet", action="store_true")
    p.add_argument("--analyze", default=None, metavar="EVIDENCE_JSON",
                   help="离线复算：读一份证据 JSON 重新按 §5.1 判定（不访问设备、不发命令）")
    return p


def main(argv=None):
    args = build_argparser().parse_args(argv)
    if args.selftest:
        return run_selftest(quiet=args.quiet)
    if args.analyze:
        return run_analyze(args)
    if not args.host:
        print("ERROR: --host 必填（桥的直连 IP；不要用 .local：每次请求 +2.3s）。", file=sys.stderr)
        print("      先解析当前 IP：python .agents/skills/maixcam-ssh/scripts/maixcam_ssh.py discover --check",
              file=sys.stderr)
        return EXIT_FAIL
    host, port = split_host_port(args.host, args.port)
    args.host, args.port = host, port
    if args.dry_run:
        code, summary, spath = run_dry_run(args)
        return code
    if not args.yes:
        print("ERROR: 实跑会驱动实车。请确认已获动车授权后加 --yes；"
              "只读检查用 --dry-run。", file=sys.stderr)
        return EXIT_FAIL
    code, ev, path = run_accept(args, emit=True)
    return code


if __name__ == "__main__":
    sys.exit(main())

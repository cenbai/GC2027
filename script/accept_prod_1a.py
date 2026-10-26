#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""生产验收 v2：0x1A 站级链路（唯一生产/验收通路）。

设计见 temp/design/ACCEPT_1A_DESIGN.md；PROD_ACCEPTANCE 的 0x1A 站级验收用本工具。
为什么不是 /run：规范/AGENTS 定「任务执行只走 GOTO_STATION(0x1A)」；桥 /run 的 0x0C 坐标 legs
（无 end_h/w0/w1/S 窗口）只是调试通路，禁止用于站间生产任务或验收。

本工具做：
  1) 按 planner.mission_station_sequence(zone) 依次 POST /goto_station {station_id, speed}
     （0x1A；固件 core0 做 S 空间规划/腿拆分/C2 圆角，桥只等 ARRIVED）；
  2) 每站到站后按 params.ALIGN_STATION_IDS 动作表：仅在 sid=4 粗加工、sid=5 暂存调
     POST /align_station {"op":0}（0x16），轮询 /status.station_align 等新 0x3B；
  3) 判定只用：完成性 / 原因码 / 航向（陀螺）/ 时间 + 0x16 物理残差（df0/dr0 首次修正量）。
     Map/odom 位置只记录（PROD §5.0：Map 与物理有倍数差，不用于判定/调优）。

模式：
  --selftest               进程内 mock bridge 自证（确定性；不碰设备/不发真命令）
  --dry-run --zone 1|2     只读预检 + 打印 8 站序列/动作表 + 写证据（0 POST）
  --yes --zone 1|2         实跑（需授权；单次整链）
  --analyze EVIDENCE.json  离线复算既有证据（不发请求）
退出码：0=通过 / 1=判据 FAIL / 2=执行或环境失败 / 130=SIGINT（写部分证据）
红线：不发 /run、不发坐标 MOVE_TO/TURN_TO、不自动 0x06 重置、不重试、不并发、不动车（--yes 需授权）。
"""
import argparse
import datetime
import hashlib
import ipaddress
import json
import os
import re
import socket
import sys
import threading
import time
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BRIDGE_DIR = os.path.join(REPO, "firmware", "maixcam-chassis")
EVID_DIR = os.path.join(REPO, "temp", "landing", "evidence")
LOCAL_FW = os.path.join(REPO, "firmware", "esp32-chassis", ".pio", "build",
                        "esp32-s3-devkitc-1", "firmware.bin")
sys.path.insert(0, BRIDGE_DIR)
try:
    from app import params as bparams          # 站点动作表唯一来源
    from app import planner as bplanner        # mission_station_sequence 唯一来源
    from app import protocol as bprotocol      # 站点表/帧常量
    from app import routine as broutine        # 0x16 标准观测位姿（OBS_*）唯一来源
    BRIDGE_IMPORT_ERR = None
except Exception as exc:                        # 设备外/桥 app 未部署时给清晰错误
    bparams = bplanner = bprotocol = broutine = None
    BRIDGE_IMPORT_ERR = repr(exc)

# 0x16 是「臂姿敏感」动作：J/参考像素只在标准观测位姿标定（docs/实测/2026-10-20-站点精定位闭环.md）。
# 这些值唯一来源 = app/routine.py（OBS_*），本工具只引用，不复制新口径。
OBS_PSI_DEG = getattr(broutine, "OBS_PSI_DEG", 180.0) if broutine else 180.0
OBS_RETRACT_MM = getattr(broutine, "OBS_RETRACT_MM", 80.0) if broutine else 80.0
OBS_LOWER_MM = getattr(broutine, "OBS_LOWER_MM", 100.0) if broutine else 100.0
ARM_SAFE_LOWER_MM = getattr(broutine, "ARM_SAFE_LOWER_MM", 45.0) if broutine else 45.0
ARM_OBS_TOL_MM = 3.0
ALLOWED_POST_PATHS = ("/goto_station", "/align_station", "/arm_pos", "/arm_move_mm", "/servo")

SCHEMA = "accept_1a/v2"
HEADING_TOL_DEG = 1.0
ALIGN_DF_LIMIT_MM = 150.0        # 0x16 首次修正量上界（站点声明区/对位可收敛上界，Lead 2026-10-26 裁决）
STATION_MARGIN_S = 1.5
TOTAL_MARGIN_S = 3.0
DEFAULT_SPEED = 1000
ALIGN_TIMEOUT_S = 20.0
STATION_TIMEOUT_S = 120.0
STATUS_TIMEOUT_S = 10.0
CST = datetime.timezone(datetime.timedelta(hours=8))
OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))
EVID_SEQ = 0
RAWLOG_MATCH = ("[R]", "[R!]", "[M] FW build", "[M] Map", "[M] 0x16 站点重锚", "[M!]",
                "[B] BOOT", "[C!]", "[Z] A5", "[Z] A6",
                "[SA]")   # [SA]=0x16 精定位闭环固件日志（J/e/moved）；[M] 0x16 站点重锚=0x16 成功后
                          # Map/odom/KF 硬重锚日志（K4/重锚安全用）；[M!]=站号无效不重锚


class ExecError(Exception):
    """执行/环境类失败（exit 2）：断连、HTTP 超时、串口断链等；不重试。"""

    def __init__(self, kind, msg, detail=None):
        super().__init__(msg)
        self.kind = kind
        self.detail = detail


def now_iso():
    return datetime.datetime.now(CST).isoformat(timespec="milliseconds")


def stamp():
    t = datetime.datetime.now(CST)
    return t.strftime("%Y%m%dT%H%M%S") + "_%03dms" % (t.microsecond // 1000)


def sha256_bytes(data):
    return hashlib.sha256(data).hexdigest()


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def norm180(a):
    while a > 180.0:
        a -= 360.0
    while a <= -180.0:
        a += 360.0
    return a


def is_ip(host):
    try:
        ipaddress.ip_address(host)
        return True
    except ValueError:
        return False


def check(criterion, name, ok, field=None, value=None):
    return {"criterion": criterion, "name": name, "pass": ok,
            "field": field, "value": value}


def load_bridge_modules():
    if BRIDGE_IMPORT_ERR:
        raise ExecError("bridge_import", "无法 import 桥 app（%s）：请在仓库根运行，或用 --host"
                        " 前先确认 firmware/maixcam-chassis 存在" % BRIDGE_IMPORT_ERR)


class Client(object):
    """直连 IP 的极简 HTTP 客户端（绕系统代理；延迟/状态/JSON 都记录）。"""

    def __init__(self, host, port=8080, timeout=STATUS_TIMEOUT_S):
        self.base = "http://%s:%d" % (host, port)
        self.timeout = timeout
        self.counts = {"GET": 0, "POST": 0, "posts": {}}

    def _request(self, method, path, body=None, timeout=None):
        data = None if body is None else json.dumps(body).encode("utf-8")
        req = urllib.request.Request(self.base + path, data=data,
                                     headers={"Content-Type": "application/json"},
                                     method=method)
        self.counts[method] += 1
        if method == "POST":
            self.counts["posts"][path] = self.counts["posts"].get(path, 0) + 1
        t0 = time.time()
        try:
            with OPENER.open(req, timeout=timeout or self.timeout) as resp:
                raw = resp.read()
                status = resp.status
        except urllib.error.HTTPError as exc:       # 4xx/5xx 也是响应，不是断连
            raw = exc.read()
            status = exc.code
        except Exception as exc:
            raise ExecError("link", "%s %s 请求失败/超时: %r" % (method, path, exc))
        dt = time.time() - t0
        try:
            js = json.loads(raw) if raw else None
        except Exception:
            js = None
        return {"status": status, "dt_s": round(dt, 4), "raw": raw, "json": js}

    def get(self, path, timeout=None):
        return self._request("GET", path, None, timeout)

    def post(self, path, body, timeout=None):
        return self._request("POST", path, body, timeout)


def resolve_host(host):
    if host:
        return host
    for key in ("MAIXCAM_IP", "MAIXCAM_HOST"):
        if os.environ.get(key):
            return os.environ[key]
    try:
        infos = socket.getaddrinfo("maixcam-714d.local", 8080, socket.AF_INET)
        return infos[0][4][0]
    except Exception as exc:
        raise ExecError("host", "未给 --host 且 mDNS 解析 maixcam-714d.local 失败：%r" % (exc,))


def local_firmware():
    info = {"local_path": LOCAL_FW, "local_exists": os.path.isfile(LOCAL_FW),
            "local_bytes": None, "local_sha256": None}
    if info["local_exists"]:
        info["local_bytes"] = os.path.getsize(LOCAL_FW)
        info["local_sha256"] = sha256_file(LOCAL_FW)
    return info


def read_status(client):
    r = client.get("/status", timeout=STATUS_TIMEOUT_S)
    return r, (r["json"] or {})


def read_rawlog(client):
    r = client.get("/rawlog", timeout=15)
    return r, (r["json"] or {})


def read_goto_route(client, station_id):
    """读 /rawlog，返回本站 0x1A 规划关键量（供第三方核对 S 窗口/时间）。

    返回 dict：
      est_s / route_line / route{legs,est_s,len_mm,margin_mm,start_in_zone,offset,legalize_mm}
      legs[{leg,n_wp,end_h_deg,tail_mm,w0,w1,speed_mm_s,present_ok}]
    数据来源（固件 main.cpp 0x1A 规划日志）：
      [R] GOTO_STATION sid=.. legs=.. est=..s len=..mm margin=..mm start_in_zone=.. offset=.. legalize=..mm
      [R] leg<N> n_wp=.. end_h=.. tail=.. w0=.. w1=.. spd=..
    取“最后 N 条 [R] leg 行”（N=该站规划 legs；读发生在 ARRIVED 之后、下一站下发之前）。
    """
    out = {"est_s": None, "route_line": None, "route": None, "legs": []}
    try:
        _, raw = read_rawlog(client)
    except Exception:
        return out
    lines = raw.get("lines") or []
    order = sorted(range(len(lines)), key=lambda i: lines[i].get("age_s", 0.0), reverse=True)
    route_pat = re.compile(
        r"\[R\] GOTO_STATION sid=%d\b[^\n]*?legs=(\d+)[^\n]*?est=([0-9.]+)s"
        r"[^\n]*?len=([0-9.]+)mm[^\n]*?margin=([0-9.]+)mm"
        r"[^\n]*?start_in_zone=(\d+)[^\n]*?offset=([-0-9.]+),([-0-9.]+),([-0-9.]+)"
        r"[^\n]*?legalize=([0-9.]+)mm" % station_id)
    leg_pat = re.compile(
        r"\[R\] leg(\d+) n_wp=(\d+) end_h=([-0-9.]+) tail=([0-9.]+) w0=([0-9.]+) w1=([0-9.]+) spd=(\d+)")
    route_line, legs_count, leg_rows = None, None, []
    route_idx = None
    for idx in reversed(order):          # 最新一条该站规划行（同站多次时取当次）
        text = lines[idx].get("text") or ""
        m = route_pat.search(text)
        if m:
            route_line = text[:240]
            route_idx = idx
            legs_count = int(m.group(1))
            out["route"] = {"legs": int(m.group(1)), "est_s": float(m.group(2)),
                            "len_mm": float(m.group(3)), "margin_mm": float(m.group(4)),
                            "start_in_zone": int(m.group(5)),
                            "offset": [float(m.group(6)), float(m.group(7)), float(m.group(8))],
                            "legalize_mm": float(m.group(9))}
            out["est_s"] = float(m.group(2))
            break
    for idx in order:
        text = lines[idx].get("text") or ""
        if idx == route_idx:
            continue
        m = leg_pat.search(text)
        if m:
            leg_rows.append({"leg": int(m.group(1)), "n_wp": int(m.group(2)),
                             "end_h_deg": float(m.group(3)), "tail_mm": float(m.group(4)),
                             "w0": float(m.group(5)), "w1": float(m.group(6)),
                             "speed_mm_s": int(m.group(7))})
    if legs_count is None:
        legs_count = len(leg_rows)
    out["legs"] = leg_rows[-legs_count:] if legs_count else []
    out["route_line"] = route_line
    return out
def read_align_post_mm(client, du_px, dv_px):
    """把 0x3B 收尾 du/dv（像素）用固件 [SA] 日志里的 J 反算成对位后物理残余（车体系 mm）。

    J 口径（docs/实测/2026-10-20-站点精定位闭环.md）：J = dpx / dmm（车体系 2x2，行主序）。
    物理残余 = |J^-1 * (du, dv)|。返回 dict(value_mm/vector_mm/J/source/line) 或 None（缺 [SA]/J）。
    **只记录**（Lead Q4：0x16 判据是 code==0 且 |df0|,|dr0|<=150mm；du/dv 仅记录，10mm 为参考期望）。
    """
    try:
        _, raw = read_rawlog(client)
    except Exception:
        return None
    if not isinstance(du_px, (int, float)) or not isinstance(dv_px, (int, float)):
        return None
    lines = raw.get("lines") or []
    order = sorted(range(len(lines)), key=lambda i: lines[i].get("age_s", 0.0))
    for idx in reversed(order):                 # 最新一条含 J 的 [SA] 行
        text = lines[idx].get("text") or ""
        if "[SA]" not in text or "J=" not in text:
            continue
        m = re.search(r"J\s*=\s*\[([^\]]+)\]", text)
        if not m:
            continue
        nums = [float(x) for x in re.findall(r"[-+]?[0-9]*\.?[0-9]+(?:[eE][-+]?[0-9]+)?", m.group(1))]
        if len(nums) < 4:
            continue
        a, b, c, d = nums[:4]
        det = a * d - b * c
        if abs(det) < 1e-9:
            continue
        u, v = float(du_px), float(dv_px)
        fx = (d * u - b * v) / det
        fy = (-c * u + a * v) / det
        return {"value_mm": (fx * fx + fy * fy) ** 0.5, "vector_mm": [fx, fy],
                "J": [a, b, c, d], "source": "[SA]", "line": text[:200]}
    return None


def read_goto_error_line(client, station_id):
    """抓 [R!] GOTO_STATION ... 不可行 reason=... 行（goto 失败时的固件原因）。"""
    try:
        _, raw = read_rawlog(client)
    except Exception:
        return None
    lines = raw.get("lines") or []
    order = sorted(range(len(lines)), key=lambda i: lines[i].get("age_s", 0.0))
    pat = re.compile(r"\[R!\] GOTO_STATION sid=%d\b[^\n]*" % station_id)
    found = None
    for idx in reversed(order):
        m = pat.search((lines[idx].get("text") or ""))
        if m:
            found = (lines[idx].get("text") or "")[:240]
            break
    return found


def read_sa_lines(client, limit=8):
    """抓最近几条 0x16 闭环固件日志 [SA]（J/e/df,dr/moved），随证据留档。"""
    try:
        _, raw = read_rawlog(client)
    except Exception:
        return []
    lines = raw.get("lines") or []
    order = sorted(range(len(lines)), key=lambda i: lines[i].get("age_s", 0.0))
    out = []
    for idx in reversed(order):
        text = lines[idx].get("text") or ""
        if "[SA]" in text:
            out.append(text[:240])
            if len(out) >= limit:
                break
    return list(reversed(out))


def read_reanchor(client, sid):
    """读 0x16 成功后的硬重锚日志：'[M] 0x16 站点重锚 sid=N z=(x.x,y.y)'（Map/odom/KF 重播种）。

    0x16 code==0 且站号有效时固件执行 Map_Calibrate(站点标称)+KF Reset 并打该行；软锚已删除。
    返回 {sid,z[x,y],age_s,line} 或 None（日志丢失/旧固件）。
    """
    try:
        _, raw = read_rawlog(client)
    except Exception:
        return None
    lines = raw.get("lines") or []
    order = sorted(range(len(lines)), key=lambda i: lines[i].get("age_s", 0.0))
    pat = re.compile(r"\[M\] 0x16 站点重锚 sid=(\d+) z=\(([-0-9.]+),([-0-9.]+)\)")
    for idx in reversed(order):
        text = lines[idx].get("text") or ""
        m = pat.search(text)
        if m and int(m.group(1)) == int(sid):
            return {"sid": int(m.group(1)),
                    "z": [float(m.group(2)), float(m.group(3))],
                    "age_s": lines[idx].get("age_s"),
                    "line": text[:200]}
    return None


def map_snapshot(client):
    """只读 /status 位姿快照（只记录；不作位置真值/判据）。"""
    try:
        _, st = read_status(client)
        return {"x": st.get("x"), "y": st.get("y"), "heading_deg": st.get("heading_deg"),
                "calibrated": st.get("calibrated")}
    except Exception as exc:
        return {"error": repr(exc)[:120]}


VISIT_MATCH = ("[R]", "[R!]", "[SA]", "[KF]", "[M] 0x16 站点重锚", "[M] Map calibrate pos",
               "[M] Map calibrate pos+heading", "[M!]")
RAWLOG_WINDOW_MARGIN_S = 0.3   # visit 窗口时间容差（mock 快速场景在 selftest 里临时调小）


def read_rawlog_window(client, t0, t1=None, tokens=VISIT_MATCH):
    """按时间窗取 visit/站之间的原始日志（不依赖最后 rawlog_post 尾部，避免被 [C!] 挤掉）。

    rawlog 行带 age_s（读时刻往前秒数），故绝对时刻 = 读时刻 - age_s；窗口 [t0,t1] ±0.3s。
    """
    try:
        _, raw = read_rawlog(client)
    except Exception:
        return []
    read_at = time.time()
    t1 = read_at if t1 is None else t1
    out = []
    for ln in raw.get("lines") or []:
        text = ln.get("text") or ""
        age = ln.get("age_s")
        if not isinstance(age, (int, float)):
            continue
        ts = read_at - float(age)
        if ts < t0 - RAWLOG_WINDOW_MARGIN_S or ts > t1 + RAWLOG_WINDOW_MARGIN_S:
            continue
        if any(tok in text for tok in tokens):
            out.append({"age_s": age, "text": text[:240]})
    out.sort(key=lambda x: -float(x.get("age_s") or 0.0))
    return out


def parse_map_calibrate(lines):
    """从窗口日志里解析底层 Map_Calibrate 行：[M] Map calibrate pos (x, y) / pos+heading (x,y,h deg)。"""
    pat = re.compile(r"\[M\] Map calibrate (?:pos|pos\+heading) \(([-0-9.]+), ?([-0-9.]+)"
                     r"(?:, ?([-0-9.]+))?")
    out = {"pos": None, "heading": None, "line": None}
    for ln in lines or []:
        text = ln.get("text") if isinstance(ln, dict) else str(ln)
        m = pat.search(text or "")
        if m:
            out["pos"] = [float(m.group(1)), float(m.group(2))]
            if m.group(3) is not None:
                out["heading"] = float(m.group(3))
            out["line"] = (text or "")[:200]
    return out


def parse_not_reanchored(lines):
    """解析 0x16 未成功的 [M!] 行：code=.. 不重锚（站号已清）；站号无效也行。返回 dict 或 None。"""
    pat_ok = re.compile(r"\[M!\] 0x16 未成功 code=(\d+)，不重锚（站号已清）")
    pat_sid = re.compile(r"\[M!\] 0x16 站号 (-?\d+) 无效（站点表查不到），不重锚")
    for ln in lines or []:
        text = ln.get("text") if isinstance(ln, dict) else str(ln)
        m = pat_ok.search(text or "")
        if m:
            return {"reason": "align_code_nonzero", "code": int(m.group(1)),
                    "line": (text or "")[:200]}
        m = pat_sid.search(text or "")
        if m:
            return {"reason": "station_id_invalid", "sid": int(m.group(1)),
                    "line": (text or "")[:200]}
    return None


def build_reanchor_record(align_rec, rawlog_matched, sid):
    """visit.reanchor：主重锚行 + 底层 Map calibrate 行 + 未重锚 [M!] 行 + 前后 Map 差（只记录）。"""
    rec = {"sid": int(sid), "station_anchor": align_rec.get("reanchor"),
           "map_calibrate": parse_map_calibrate(rawlog_matched),
           "not_reanchored": parse_not_reanchored(rawlog_matched),
           "map": align_rec.get("map")}
    return rec


def map_delta(before, after):
    try:
        dx = float(after["x"]) - float(before["x"])
        dy = float(after["y"]) - float(before["y"])
        dh = norm180(float(after["heading_deg"]) - float(before["heading_deg"]))
        return {"dx_mm": round(dx, 2), "dy_mm": round(dy, 2),
                "d_mm": round((dx * dx + dy * dy) ** 0.5, 2), "dh_deg": round(dh, 3)}
    except Exception:
        return None


def read_kf_snapshot(client, limit=3):
    """读最近 [KF] 行（x/y/h/sig/n）与 /status 位姿，供 kf-lead 做 Q/R/NEES（位置只记录）。"""
    out = {"rawlog": [], "status": None}
    try:
        _, raw = read_rawlog(client)
        lines = raw.get("lines") or []
        order = sorted(range(len(lines)), key=lambda i: lines[i].get("age_s", 0.0))
        pat = re.compile(r"\[KF\] x=([-0-9.]+) y=([-0-9.]+) h=([-0-9.]+) b=([-0-9.]+) "
                         r"sig=\(([-0-9.]+),([-0-9.]+),([-0-9.]+),([-0-9.]+)\) n=(\d+)")
        rows = []
        for idx in reversed(order):
            text = lines[idx].get("text") or ""
            m = pat.search(text)
            if m:
                rows.append({"age_s": lines[idx].get("age_s"),
                             "x": float(m.group(1)), "y": float(m.group(2)),
                             "h_deg": float(m.group(3)), "b": float(m.group(4)),
                             "sig_xy": [float(m.group(5)), float(m.group(6))],
                             "sig_h": float(m.group(7)), "sig_b": float(m.group(8)),
                             "n": int(m.group(9)), "line": text[:200]})
                if len(rows) >= limit:
                    break
        out["rawlog"] = list(reversed(rows))
    except Exception as exc:
        out["error"] = repr(exc)[:160]
    try:
        _, st = read_status(client)
        out["status"] = {k: st.get(k) for k in ("x", "y", "heading_deg", "calibrated",
                                                "moving", "arm_pos", "last_arrived")}
    except Exception as exc:
        out["status_error"] = repr(exc)[:160]
    return out


def read_station_align(client):
    _, st = read_status(client)
    return st.get("station_align")


def align_signature(sa):
    if not sa:
        return None
    return json.dumps(sa, sort_keys=True, ensure_ascii=False)


def wait_new_align(client, before_sig, timeout):
    """等 0x3B 新结果（at/内容变化）；返回 (result|None, wait_dt)。"""
    t0 = time.time()
    while time.time() - t0 < timeout:
        sa = read_station_align(client)
        if sa and (before_sig is None or align_signature(sa) != before_sig):
            return sa, time.time() - t0
        time.sleep(0.1)
    return None, time.time() - t0


def arm_observe(client, timeout=90.0):
    """POST /arm_observe（桥新接口）：把臂摆到 0x16 标准观测位姿并回读。

    0x16 的 J/参考像素只在 OBS 位姿成立（2026-10-22 两次、2026-10-26 一次漏摆位姿事故）。
    桥返回 arm_observe{psi_deg,retract_mm,lower_mm,lift_read_mm,ext_read_mm}；
    本工具校验 ok=true 且 lift_read≈100mm、ext_read≈80mm（容差 ±5mm）；不满足 → 0x16 FAIL、不发 0x16。
    """
    r = client.post("/arm_observe", {}, timeout=timeout)
    js = r.get("json") or {}
    info = js.get("arm_observe") or {}
    lift = info.get("lift_read_mm")
    ext = info.get("ext_read_mm")
    ok = (r["status"] == 200 and js.get("ok") is True and isinstance(lift, (int, float))
          and isinstance(ext, (int, float)))
    within = bool(ok) and abs(float(lift) - OBS_LOWER_MM) <= 5.0 and abs(float(ext) - OBS_RETRACT_MM) <= 5.0
    err = None
    if not ok:
        err = "arm_observe 拒绝/超时：%s" % (js.get("error") or r["status"])
    elif not within:
        err = "arm_observe 回读超差：lift=%.1fmm ext=%.1fmm（目标 %.0f/%.0f ±5mm）" % (
            float(lift), float(ext), OBS_LOWER_MM, OBS_RETRACT_MM)
    return {"ok": bool(ok and within), "http_status": r["status"], "dt_s": r.get("dt_s"),
            "response": js, "info": info,
            "target": {"psi_deg": OBS_PSI_DEG, "retract_mm": OBS_RETRACT_MM,
                       "lower_mm": OBS_LOWER_MM},
            "tol_mm": 5.0, "within_tol": within, "error": err}


def preflight(client, zone, probe_arm=False, start_station=None, start_mode="dock"):
    """只读预检：status / 固件身份 / rawlog；不发任何会动车的命令。

    start_mode="dock"：起点必须是该 zone 启停区、航向按启停区名义到站航向 ±1°（完整 8 站链）。
    start_mode="zone"：KF 往返允许从任一站点声明区起步（停靠点 ±ROUTE_ST_ZONE_MM），
    航向按“最近站点”名义到站航向 ±1°（用户 2026-10-26 裁决，不硬编码 dock2）。
    """
    checks, warnings, violations = [], [], []
    started = time.time()
    r, st = read_status(client)
    checks.append(check("0", "status_http", r["status"] == 200, "GET /status", r["status"]))
    calibrated = bool(st.get("calibrated"))
    moving = bool(st.get("moving"))
    checks.append(check("0", "calibrated", calibrated, "status.calibrated", calibrated))
    checks.append(check("0", "not_moving", not moving, "status.moving", moving))
    if not calibrated:
        violations.append("preflight: calibrated=false（未标定，禁止验收实跑）")
    if moving:
        violations.append("preflight: moving=true（车在动，禁止并发验收）")
    serial = st.get("serial") or {}
    frame_age = serial.get("frame_age_s")
    serial_ok = bool(serial.get("open")) and isinstance(frame_age, (int, float)) and frame_age < 0.5
    checks.append(check("0", "serial_ok", serial_ok, "serial.open/frame_age_s",
                        {"open": serial.get("open"), "frame_age_s": frame_age}))
    if not serial_ok:
        violations.append("preflight: 串口未连接或状态帧过期（serial.open/frame_age_s）")
    h = st.get("heading_deg")
    if start_mode == "zone":
        # KF 往返起点门（ROUTE_ST_ZONE 口径）：落在任一站点声明区即可；航向按最近站点标称。
        zone_mm = float(getattr(bparams, "ROUTE_ST_ZONE_MM", 150.0))
        pos_tab = getattr(bparams, "STATION_POS_MM", {})
        sx, sy = st.get("x"), st.get("y")
        cand = []
        if isinstance(sx, (int, float)) and isinstance(sy, (int, float)):
            for sid, (px, py) in pos_tab.items():
                dx, dy = float(sx) - float(px), float(sy) - float(py)
                if abs(dx) <= zone_mm and abs(dy) <= zone_mm:
                    cand.append((sid, dx, dy))
        if not cand:
            violations.append("preflight: 起点 (%.1f,%.1f) 不在任何站点声明区（停靠点±%.0fmm）；"
                              "KF 往返需从站点声明区起步" % (sx if isinstance(sx, (int, float)) else 0.0,
                                                          sy if isinstance(sy, (int, float)) else 0.0,
                                                          zone_mm))
            checks.append(check("0", "start_zone", False, "status x/y vs STATION_POS_MM",
                                {"x": sx, "y": sy, "zone_mm": zone_mm}))
        else:
            sid, dx, dy = min(cand, key=lambda c: c[1] * c[1] + c[2] * c[2])
            exp_h = float(bparams.STATION_ARRIVAL_HEADING_DEG[sid])
            dh = norm180(float(h) - exp_h) if isinstance(h, (int, float)) else None
            start_zone = {"station_id": sid, "x": sx, "y": sy,
                          "dx_mm": round(dx, 2), "dy_mm": round(dy, 2), "zone_mm": zone_mm,
                          "expected_heading_deg": exp_h}
            checks.append(check("0", "start_zone", True, "status x/y vs STATION_POS_MM",
                                start_zone))
            if dh is None or abs(dh) > HEADING_TOL_DEG:
                violations.append("preflight: 起点在站点%d声明区内但 heading=%.2f° 与标称 %.0f° 相差 %s°（容差 %.1f°）"
                                  % (sid, h if isinstance(h, (int, float)) else 0.0, exp_h,
                                     "None" if dh is None else "%.2f" % dh, HEADING_TOL_DEG))
                checks.append(check("0", "heading_zone", False, "status.heading_deg",
                                    {"heading_deg": h, "expected": exp_h, "delta": dh,
                                     "station_id": sid}))
            else:
                checks.append(check("0", "heading_zone", True, "status.heading_deg",
                                    {"heading_deg": h, "expected": exp_h, "delta": dh,
                                     "station_id": sid}))
    else:
        dock_sid = 0 if int(zone) == 1 else 1
        start_sid = int(start_station) if start_station is not None else dock_sid
        exp_h = float(bparams.STATION_ARRIVAL_HEADING_DEG[start_sid])
        dh = norm180(float(h) - exp_h) if isinstance(h, (int, float)) else None
        if dh is None or abs(dh) > HEADING_TOL_DEG:
            violations.append("preflight: heading=%.2f° 与启停区%d 名义到站航向 %.0f° 相差 %s°（容差 %.1f°）"
                              % (h if isinstance(h, (int, float)) else 0.0, int(zone), exp_h,
                                 "None" if dh is None else "%.2f" % dh, HEADING_TOL_DEG))
            checks.append(check("0", "heading_dock", False, "status.heading_deg", {"heading_deg": h, "expected": exp_h, "delta": dh}))
        else:
            checks.append(check("0", "heading_dock", True, "status.heading_deg", {"heading_deg": h, "expected": exp_h, "delta": dh}))

    # ── 臂 OBS 位姿可达性（0x16 的前置；臂姿敏感，见 app/routine.py OBS_*）──
    arm_info = {"probed": bool(probe_arm),
                "target": {"psi_deg": OBS_PSI_DEG, "retract_mm": OBS_RETRACT_MM,
                           "lower_mm": OBS_LOWER_MM}}
    if probe_arm:
        ap = st.get("arm_pos") or {}
        arm_ok = bool(ap) and bool(ap.get("present")) and not bool(ap.get("failed"))
        arm_info.update(reachable=arm_ok, last_arm_pos=ap or None,
                        note="实跑在每站 0x16 前调 POST /arm_observe 摆位姿并回读；此处只读检查臂遥测是否可用")
        checks.append(check("0", "arm_obs_probe_ready", None if not arm_ok else None,
                            "status.arm_pos", {"arm_pos": ap or None,
                                               "note": "arm_observe 在 0x16 前调用（会动臂）"}))
        if not arm_ok:
            warnings.append("arm_obs_telemetry_unavailable: /status.arm_pos 为空或 present=false；"
                            "0x16 前仍会尝试 arm_observe，失败则该站 0x16 记 FAIL")
    else:
        arm_info.update(reachable=None, note="dry-run 不调 /arm_observe（会动臂）；实跑在每站 0x16 前调")
        checks.append(check("0", "arm_obs_probe_ready", None, "status.arm_pos",
                            {"note": arm_info["note"]}))
    fw = local_firmware()
    try:
        esp = client.get("/esp/state", timeout=10)
        text = json.dumps(esp["json"], ensure_ascii=False) if esp["json"] else ""
        m = re.search(r"([0-9a-fA-F]{64})", text)
        fw["esp_state"] = {"status": esp["status"], "available": bool(esp["json"])}
        if m:
            fw["device_sha256"] = m.group(1).lower()
        else:
            fw["device_sha256"] = None
    except Exception as exc:
        fw["esp_state"] = {"error": repr(exc)[:120]}
        fw["device_sha256"] = None
    fw["identity_verified"] = bool(fw.get("device_sha256") and fw.get("local_sha256")
                                   and fw["device_sha256"] == fw["local_sha256"])
    if not fw["identity_verified"]:
        warnings.append("firmware_identity_unavailable: 未验证设备固件与本地 bin 一致"
                        "（/esp/state 无 sha256 或与本地不同）")

    raw_matched = []
    can_err = 0
    fw_build = None
    try:
        _, raw = read_rawlog(client)
        lines = raw.get("lines") or []
        raw_matched = [ln for ln in lines
                       if any(tok in (ln.get("text") or "") for tok in RAWLOG_MATCH)][-120:]
        can_err = sum(1 for ln in lines if "ERR_PASSIVE" in (ln.get("text") or ""))
        for ln in lines:
            t = ln.get("text") or ""
            if "[M] FW build" in t:
                fw_build = t[:200]
        rawlog = {"status": 200, "lines": len(lines), "matched": raw_matched,
                  "can_err_passive_lines": can_err, "fw_build": fw_build,
                  "sha256": sha256_bytes(json.dumps(lines, sort_keys=True, ensure_ascii=False).encode("utf-8"))}
    except Exception as exc:
        rawlog = {"error": repr(exc)[:200]}
        warnings.append("rawlog_unreachable: %r" % (exc,))
    # 固件身份：验证通过=True；取不到/不一致=记录项（None=不判 FAIL，但必须显式记录并 warning）
    checks.append(check("0", "firmware_identity",
                        True if fw["identity_verified"] else None,
                        "esp.firmware.sha256",
                        {"local": fw.get("local_sha256"), "device": fw.get("device_sha256")}))

    ev = {
        "schema": SCHEMA, "mode": None, "started_at": now_iso(), "finished_at": None,
        "script": {"path": os.path.abspath(__file__), "sha256": sha256_file(os.path.abspath(__file__))},
        "host": client.base, "target": {"host": client.base, "direct_ip": is_ip(client.base.split("//")[1].split(":")[0])},
        "zone": int(zone),
        "sequence": [int(x) for x in bplanner.mission_station_sequence(int(zone))],
        "station_names": [bprotocol.GOTO_STATIONS[x] for x in bplanner.mission_station_sequence(int(zone))],
        "align_station_ids": list(bparams.ALIGN_STATION_IDS),
        "speed": DEFAULT_SPEED,
        "arm": arm_info,
        "firmware": fw,
        "preflight": {"checks": checks, "warnings": warnings, "violations": violations,
                      "duration_s": round(time.time() - started, 3)},
        "rawlog_preflight": rawlog,
        "status_preflight": st,
        "cmds_pre": st.get("cmds"),
        "serial_pre": serial,
        "stations": [],
        "requests_summary": None,
        "analysis": None,
    }
    return ev, checks, warnings, violations


def _align_checks(checks, i, sa, align_timeout):
    code = sa.get("code")
    df0 = sa.get("df0_mm")
    dr0 = sa.get("dr0_mm")
    checks.append(check("5.1.2", "station%d.align_code" % i, code == 0, "0x3B.code", code))
    if not isinstance(df0, (int, float)) or not isinstance(dr0, (int, float)):
        checks.append(check("5.1.5", "station%d.align_residual" % i, False, "0x3B.df0/dr0",
                            {"df0_mm": df0, "dr0_mm": dr0}))
        return False
    ok = abs(df0) <= ALIGN_DF_LIMIT_MM and abs(dr0) <= ALIGN_DF_LIMIT_MM
    checks.append(check("5.1.5", "station%d.align_residual" % i, ok, "0x3B.df0/dr0<=150mm",
                        {"df0_mm": df0, "dr0_mm": dr0}))
    return ok


def run_chain(client, ev, zone, speed, station_timeout, align_timeout,
              stations=None, fail_fast=False):
    """执行 8 站 0x1A 链 + 动作表 0x16；返回 (ok, checks, warnings, violations, elapsed)。"""
    seq = [int(x) for x in (stations if stations else bplanner.mission_station_sequence(int(zone)))]
    checks, warnings, violations = [], [], []
    stations = []
    aborted = False
    t_all = time.time()
    for i, sid in enumerate(seq, 1):
        name = bprotocol.GOTO_STATIONS[sid]
        action = "align" if sid in bparams.ALIGN_STATION_IDS else "skip_no_align_target"
        rec = {"i": i, "station_id": sid, "name": name, "action": action}
        check_start = len(checks)
        # ---- 到站门：goto 成功（HTTP200+ok+reason==0）才允许该站后续动作 ----
        req = {"station_id": sid, "speed": speed}
        station_t0 = time.time()
        t0 = time.time()
        try:
            resp = client.post("/goto_station", req, timeout=station_timeout)
        except ExecError as exc:
            raise ExecError("goto_%s" % exc.kind,
                            "station%d(%s) /goto_station 失败/超时：%s" % (i, name, exc), rec)
        dt = time.time() - t0
        js = resp["json"] or {}
        arrived = js.get("arrived") or {}
        reason = arrived.get("reason")
        hdg = arrived.get("heading_deg")
        exp_h = float(bparams.STATION_ARRIVAL_HEADING_DEG[sid])
        dh = norm180(float(hdg) - exp_h) if isinstance(hdg, (int, float)) else None
        goto_ok = (resp["status"] == 200 and js.get("ok") is True and reason == 0)
        rec["goto"] = {"request": req, "http_status": resp["status"], "dt_s": round(dt, 3),
                       "response": js, "ok": goto_ok}
        checks.append(check("5.1.1", "station%d.goto_tx" % i,
                            resp["status"] == 200 and js.get("ok") is True,
                            "POST /goto_station ok", {"http": resp["status"], "ok": js.get("ok")}))
        checks.append(check("5.1.2", "station%d.reason" % i, reason == 0, "arrived.reason", reason))
        checks.append(check("5.1.3", "station%d.heading" % i,
                            dh is not None and abs(dh) <= HEADING_TOL_DEG,
                            "arrived.heading vs nominal<=1deg",
                            {"heading_deg": hdg, "expected": exp_h, "delta": dh}))
        # ---- 固件规划/时间行（[R] 或 [R!]）----
        route = read_goto_route(client, sid)
        est = route.get("est_s")
        rec["goto"]["rawlog_est_s"] = est
        rec["goto"]["rawlog_line"] = route.get("route_line")
        rec["goto"]["rawlog_error_line"] = read_goto_error_line(client, sid) if not goto_ok else route.get("error_line")
        rec["goto"]["route"] = route.get("route")
        rec["goto"]["legs"] = route.get("legs") or []
        if est is None:
            warnings.append("station%d(%s): 未找到 [R] GOTO_STATION est，时间项记 N/A" % (i, name))
            checks.append(check("5.1.4", "station%d.dt_budget" % i, None, "dt<=est+1.5",
                                {"dt_s": round(dt, 3), "est_s": None}))
        else:
            checks.append(check("5.1.4", "station%d.dt_budget" % i, dt <= est + STATION_MARGIN_S,
                                "dt<=est+1.5", {"dt_s": round(dt, 3), "est_s": est}))
        # ---- 站号门 + 到站门：0x16 只在动作表站且 goto 成功时执行 ----
        if action == "align" and not goto_ok:
            rec["align"] = {"skipped": True, "reason": "goto_not_ok_no_align"}
            checks.append(check("5.1.2", "station%d.align_code" % i, None,
                                "0x16 未发（到站门未过）", {"goto_ok": False}))
            checks.append(check("5.1.5", "station%d.align_residual" % i, None,
                                "0x16 未发（到站门未过）", "N/A"))
            warnings.append("station%d(%s): goto 未成功（http=%s ok=%s reason=%r）；按到站门不发 0x16"
                            % (i, name, resp["status"], js.get("ok"), reason))
        elif action == "align" and goto_ok:
            # ---- 臂姿门（0x16 硬前置）：POST /arm_observe 摆 OBS 位姿并回读 ----
            obs = arm_observe(client)
            rec["align"] = {"arm_observe": obs}
            if not obs["ok"]:
                checks.append(check("5.1.5", "station%d.arm_observe" % i, False,
                                    "POST /arm_observe ok/回读 ±5mm",
                                    {"error": obs.get("error"), "info": obs.get("info")}))
                checks.append(check("5.1.2", "station%d.align_code" % i, None,
                                    "0x16 未发（臂姿门未过）", {"arm_observe_ok": False}))
                checks.append(check("5.1.5", "station%d.align_residual" % i, False,
                                    "0x16 FAIL（臂姿门未过）", "N/A"))
                warnings.append("station%d(%s): arm_observe 失败/回读超差（%s）；按臂姿门不发 0x16"
                                % (i, name, obs.get("error")))
                rec["align"]["skipped"] = True
                rec["align"]["reason"] = "arm_observe_failed"
            else:
                checks.append(check("5.1.5", "station%d.arm_observe" % i, True,
                                    "POST /arm_observe ok/回读 ±5mm",
                                    {"lift_read_mm": (obs.get("info") or {}).get("lift_read_mm"),
                                     "ext_read_mm": (obs.get("info") or {}).get("ext_read_mm")}))
                before = read_station_align(client)
                before_sig = align_signature(before)
                map_before = map_snapshot(client)
                a0 = time.time()
                try:
                    aresp = client.post("/align_station", {"op": 0}, timeout=15)
                except ExecError as exc:
                    raise ExecError("align_%s" % exc.kind,
                                    "station%d(%s) /align_station 失败：%s" % (i, name, exc), rec)
                ack_dt = time.time() - a0
                sa, wait_dt = wait_new_align(client, before_sig, align_timeout)
                rec["align"].update({"request": {"op": 0}, "http_status": aresp["status"],
                                     "ack_dt_s": round(ack_dt, 3), "response": aresp["json"],
                                     "wait_dt_s": round(wait_dt, 3), "result": sa})
                rec["align"]["sa_log_lines"] = read_sa_lines(client)
                if sa is None:
                    warnings.append("station%d(%s): 0x16 无新 0x3B 结果（%.1fs 超时）"
                                    % (i, name, align_timeout))
                    checks.append(check("5.1.2", "station%d.align_result" % i, False, "0x3B", "timeout"))
                    checks.append(check("5.1.5", "station%d.align_residual" % i, False, "0x3B", "no_result"))
                else:
                    _align_checks(checks, i, sa, align_timeout)
                    rec["align"]["post_residual_mm"] = read_align_post_mm(
                        client, sa.get("du_px"), sa.get("dv_px"))
                    if rec["align"]["post_residual_mm"] is None:
                        rec["align"]["post_residual_note"] = "N/A：缺 [SA] J，du/dv 仅按像素记录"
                    # 0x16 硬重锚（Lead/用户 2026-10-26）：code==0+站号有效 ⇒ Map 重播种+KF Reset；
                    # 记录重锚行与重锚前后 Map 差（只记录，不作位置真值/判据）。
                    map_after = map_snapshot(client)
                    rec["align"]["map"] = {"before": map_before, "after": map_after,
                                           "delta": map_delta(map_before, map_after)}
                    if sa.get("code") == 0:
                        rec["align"]["reanchor"] = read_reanchor(client, sid)
                        if rec["align"]["reanchor"] is None:
                            warnings.append("station%d(%s): 0x16 code=0 但未找到 [M] 0x16 站点重锚 行"
                                            "（固件版本/日志丢失；只记 warning，不判 FAIL）" % (i, name))
                        checks.append(check("5.1.5", "station%d.reanchor_log" % i,
                                            None, "[M] 0x16 站点重锚（记录项）",
                                            {"found": rec["align"]["reanchor"] is not None,
                                             "z": (rec["align"]["reanchor"] or {}).get("z")}))
        else:
            rec["align"] = {"skipped": True, "reason": "no_align_target"}
        rec["rawlog_matched"] = read_rawlog_window(client, station_t0)
        rec["reanchor"] = build_reanchor_record(rec.get("align") or {},
                                                rec["rawlog_matched"], sid)
        stations.append(rec)
        # ---- 单步子集模式 fail-fast：该站出现任一 FAIL 即停（不继续后续站）----
        if fail_fast and any(c["pass"] is False for c in checks[check_start:]):
            aborted = True
            warnings.append("fail-fast：station%d(%s) 出现 FAIL，停止后续站" % (i, name))
            break
    elapsed = time.time() - t_all
    # ---- 总时间判据（est 全可得才算；否则 N/A）----
    ests = [(s.get("goto") or {}).get("rawlog_est_s") for s in stations]
    align_wait = sum((s.get("align") or {}).get("wait_dt_s") or 0.0 for s in stations
                     if not (s.get("align") or {}).get("skipped"))
    # 臂姿门（arm_observe）是 0x16 的硬前置、耗时约 3~4s/站，必须计入总时间预算；
    # 漏计会让“动作全对”的轮次在单站/短链上误判 total_time FAIL（2026-10-26 实测 14.62 vs 10.95）。
    arm_wait = sum(((s.get("align") or {}).get("arm_observe") or {}).get("dt_s") or 0.0
                   for s in stations if not (s.get("align") or {}).get("skipped"))
    if all(isinstance(e, (int, float)) for e in ests):
        budget = sum(ests) + align_wait + arm_wait + TOTAL_MARGIN_S
        checks.append(check("5.1.4", "total_time", elapsed <= budget,
                            "elapsed<=sum(est)+align+arm+3", {"elapsed_s": round(elapsed, 3),
                                                              "budget_s": round(budget, 3)}))
    else:
        warnings.append("总时间项 N/A：存在缺失 est 的站")
        checks.append(check("5.1.4", "total_time", None, "elapsed<=sum(est)+align+arm+3",
                            {"elapsed_s": round(elapsed, 3), "budget_s": None}))
    ok = all(c["pass"] is not False for c in checks)
    violations = [c for c in checks if c["pass"] is False]
    return ok, checks, warnings, violations, elapsed, stations, aborted


def _raise_with_visits(exc, visits, rec=None):
    """ExecError 中止时把已跑 visit（部分证据）挂到 detail，主流程写部分证据用。"""
    detail = exc.detail if isinstance(exc.detail, dict) else {}
    detail["visits"] = visits
    if rec is not None and "visit" not in detail:
        detail["visit"] = rec
    exc.detail = detail
    raise exc


def run_kf_loop(client, ev, pair, rounds, speed, station_timeout, align_timeout):
    """KF 测量模式：pair 站之间往返 rounds 个来回，每次到站 arm_observe + 0x16（四个硬门照用）。

    顺序：[pair[0], pair[1]] * rounds（每趟 2 次 0x16）。fail-fast=不重试；0x16 code!=0 只记 FAIL、
    不停本轮（保持测量连续性）；断连/STOP 才中止（ExecError）。
    返回 (ok, checks, warnings, violations, elapsed, visits, aborted)。
    """
    seq = [int(pair[i % 2]) for i in range(int(rounds) * 2)]
    for sid in seq:
        if sid not in bparams.ALIGN_STATION_IDS:
            raise ExecError("pair", "KF 测量站必须在 ALIGN_STATION_IDS=%s，得到 %r"
                            % (list(bparams.ALIGN_STATION_IDS), pair))
    checks, warnings, violations, visits = [], [], [], []
    aborted = False
    t_all = time.time()
    for i, sid in enumerate(seq, 1):
        name = bprotocol.GOTO_STATIONS[sid]
        rec = {"i": i, "station_id": sid, "name": name, "round": (i + 1) // 2,
               "leg_in_round": 1 if i % 2 == 1 else 2}
        req = {"station_id": sid, "speed": speed}
        visit_t0 = time.time()
        t0 = time.time()
        try:
            resp = client.post("/goto_station", req, timeout=station_timeout)
        except ExecError as exc:
            _raise_with_visits(exc, visits, rec)
        dt = time.time() - t0
        js = resp["json"] or {}
        arrived = js.get("arrived") or {}
        reason = arrived.get("reason")
        err_msg = str(js.get("error") or "")
        if (resp["status"] == 409 and ("STOP" in err_msg or "BOOT" in err_msg)):
            _raise_with_visits(ExecError("stop_abort", "0x1A 被 STOP/BOOT 中止：%s" % err_msg),
                               visits, rec)
        goto_ok = (resp["status"] == 200 and js.get("ok") is True and reason == 0)
        rec["goto"] = {"request": req, "http_status": resp["status"], "dt_s": round(dt, 3),
                       "response": js, "ok": goto_ok}
        checks.append(check("kf.1", "visit%d.goto_tx" % i,
                            resp["status"] == 200 and js.get("ok") is True,
                            "POST /goto_station ok", {"http": resp["status"], "ok": js.get("ok")}))
        checks.append(check("kf.1", "visit%d.reason" % i, reason == 0, "arrived.reason", reason))
        route = read_goto_route(client, sid)
        rec["goto"]["route"] = route.get("route")
        rec["goto"]["legs"] = route.get("legs") or []
        rec["goto"]["rawlog_line"] = route.get("route_line")
        rec["goto"]["rawlog_error_line"] = read_goto_error_line(client, sid) if not goto_ok else None
        checks.append(check("kf.1", "visit%d.goto_gate" % i, goto_ok, "到站门", {"goto_ok": goto_ok}))
        # 起点不在任何站点声明区（in_zone=0）⇒ 后续每个 goto 都会被固件拒绝，继续空发毫无意义：
        # 立即中止并给出恢复路径（人工复位到站点后重采），而不是把 16 个 visit 刷成 FAIL。
        if not goto_ok and "in_zone=0" in (rec["goto"]["rawlog_error_line"] or ""):
            _raise_with_visits(ExecError(
                "vehicle_off_station",
                "0x1A 规划拒绝（起点不在站点声明区 in_zone=0）：%s；"
                "车辆需人工复位到站点后重新采集（已保留已跑 visits）"
                % (rec["goto"]["rawlog_error_line"] or "")[:160]), visits, rec)
        # 到站门：失败不发 arm_observe/0x16，但继续本轮（不中止）
        if not goto_ok:
            rec["align"] = {"skipped": True, "reason": "goto_not_ok_no_align"}
            checks.append(check("kf.2", "visit%d.arm_observe" % i, None,
                                "0x16 未发（到站门未过）", "N/A"))
            checks.append(check("kf.2", "visit%d.align" % i, None,
                                "0x16 未发（到站门未过）", "N/A"))
            warnings.append("visit%d(%s): goto 未成功；按到站门不发 0x16，继续本轮" % (i, name))
            rec["kf"] = read_kf_snapshot(client)
            rec["rawlog_matched"] = read_rawlog_window(client, visit_t0)
            rec["reanchor"] = build_reanchor_record(rec.get("align") or {},
                                                    rec["rawlog_matched"], sid)
            visits.append(rec)
            continue
        try:
            obs = arm_observe(client)
        except ExecError as exc:
            _raise_with_visits(exc, visits, rec)
        rec["align"] = {"arm_observe": obs}
        arm_ok = bool(obs.get("ok"))
        checks.append(check("kf.2", "visit%d.arm_observe" % i, arm_ok,
                            "POST /arm_observe ok/回读 ±5mm",
                            {"error": obs.get("error"),
                             "info": obs.get("info")}))
        if not arm_ok:
            rec["align"]["skipped"] = True
            rec["align"]["reason"] = "arm_observe_failed"
            checks.append(check("kf.2", "visit%d.align" % i, False,
                                "0x16 FAIL（臂姿门未过）", "N/A"))
            warnings.append("visit%d(%s): arm_observe 失败；不发 0x16，继续本轮" % (i, name))
            rec["kf"] = read_kf_snapshot(client)
            rec["rawlog_matched"] = read_rawlog_window(client, visit_t0)
            rec["reanchor"] = build_reanchor_record(rec.get("align") or {},
                                                    rec["rawlog_matched"], sid)
            visits.append(rec)
            continue
        before = read_station_align(client)
        before_sig = align_signature(before)
        map_before = map_snapshot(client)
        a0 = time.time()
        try:
            aresp = client.post("/align_station", {"op": 0}, timeout=15)
        except ExecError as exc:
            _raise_with_visits(exc, visits, rec)
        ack_dt = time.time() - a0
        sa, wait_dt = wait_new_align(client, before_sig, align_timeout)
        rec["align"].update({"request": {"op": 0}, "http_status": aresp["status"],
                             "ack_dt_s": round(ack_dt, 3), "response": aresp["json"],
                             "wait_dt_s": round(wait_dt, 3), "result": sa,
                             "sa_log_lines": read_sa_lines(client)})
        if sa is None:
            checks.append(check("kf.2", "visit%d.align" % i, False, "0x3B", "timeout"))
            warnings.append("visit%d(%s): 0x16 无新 0x3B（超时）；继续本轮" % (i, name))
        else:
            code = sa.get("code")
            df0 = sa.get("df0_mm")
            dr0 = sa.get("dr0_mm")
            ok = (code == 0 and isinstance(df0, (int, float)) and isinstance(dr0, (int, float))
                  and abs(df0) <= ALIGN_DF_LIMIT_MM and abs(dr0) <= ALIGN_DF_LIMIT_MM)
            rec["align"]["align_ok"] = ok
            checks.append(check("kf.2", "visit%d.align" % i, ok,
                                "0x16 code==0 且 |df0|,|dr0|<=150mm",
                                {"code": code, "df0_mm": df0, "dr0_mm": dr0}))
            rec["align"]["post_residual_mm"] = read_align_post_mm(
                client, sa.get("du_px"), sa.get("dv_px"))
            # 0x16 硬重锚记录（K4）：无软锚行；记录重锚行 + 重锚前后 Map 差（只记录）
            map_after = map_snapshot(client)
            rec["align"]["map"] = {"before": map_before, "after": map_after,
                                   "delta": map_delta(map_before, map_after)}
            if code == 0:
                rec["align"]["reanchor"] = read_reanchor(client, sid)
                found = rec["align"]["reanchor"] is not None
                checks.append(check("kf.C1.1", "visit%d.reanchor" % i, found,
                                    "每 visit 重锚行 [M] 0x16 站点重锚（code=0 必须出现）",
                                    {"found": found,
                                     "z": (rec["align"]["reanchor"] or {}).get("z")}))
                if not found:
                    warnings.append("visit%d(%s): 0x16 code=0 但未找到 [M] 0x16 站点重锚 行"
                                    "（C1.1 FAIL，不静默；查固件版本/日志是否丢失）" % (i, name))
        rec["kf"] = read_kf_snapshot(client)
        rec["rawlog_matched"] = read_rawlog_window(client, visit_t0)
        rec["reanchor"] = build_reanchor_record(rec.get("align") or {},
                                                rec["rawlog_matched"], sid)
        visits.append(rec)
    elapsed = time.time() - t_all
    ok = all(c["pass"] is not False for c in checks)
    violations = [c for c in checks if c["pass"] is False]
    return ok, checks, warnings, violations, elapsed, visits, aborted


def context_after(client, ev):
    try:
        r, st = read_status(client)
        ev["status_post"] = st
        ev["cmds_post"] = st.get("cmds")
        ev["serial_post"] = st.get("serial")
    except Exception as exc:
        ev["status_post_error"] = repr(exc)[:200]
    try:
        _, raw = read_rawlog(client)
        lines = raw.get("lines") or []
        ev["rawlog_post"] = {"lines": len(lines),
                             "matched": [ln for ln in lines
                                         if any(tok in (ln.get("text") or "") for tok in RAWLOG_MATCH)][-120:],
                             "can_err_passive_lines": sum(1 for ln in lines
                                                          if "ERR_PASSIVE" in (ln.get("text") or ""))}
    except Exception as exc:
        ev["rawlog_post"] = {"error": repr(exc)[:200]}
    ev["requests_summary"] = {
        "GET": client.counts["GET"], "POST": client.counts["POST"],
        "post_paths": dict(client.counts["posts"]),
        "other": [p for p in client.counts["posts"] if p not in ALLOWED_POST_PATHS],
    }


def finish_evidence(ev, ok, checks, warnings, violations, elapsed):
    ev["analysis"] = {
        "ok": bool(ok),
        "pass": sum(1 for c in checks if c["pass"] is True),
        "fail": sum(1 for c in checks if c["pass"] is False),
        "na": sum(1 for c in checks if c["pass"] is None),
        "checks": checks,
        "warnings": warnings,
        "violations": [{"name": c["name"], "field": c["field"], "value": c["value"]}
                       for c in violations if isinstance(c, dict)] or violations,
    }
    ev["finished_at"] = now_iso()
    ev["elapsed_s"] = round(elapsed, 3)
    return ev


def write_evidence(ev):
    os.makedirs(EVID_DIR, exist_ok=True)
    name = "accept_1a_%s_zone%s_%d.json" % (stamp(), ev.get("zone"), ev.get("seq", 1))
    path = os.path.join(EVID_DIR, name)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(ev, f, ensure_ascii=False, indent=1)
    return path


def write_kf_evidence(ev):
    os.makedirs(EVID_DIR, exist_ok=True)
    pair = "".join(str(x) for x in (ev.get("pair") or []))
    name = "kf_measure_%s_pair%sr%s.json" % (stamp(), pair, ev.get("rounds", 0))
    path = os.path.join(EVID_DIR, name)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(ev, f, ensure_ascii=False, indent=1)
    return path


def analyze_evidence(ev):
    """离线复算：从 stations 重新生成 checks（不发请求）。"""
    checks, warnings, violations = [], [], []
    stations = ev.get("stations") or []
    for rec in stations:
        i = rec.get("i")
        sid = rec.get("station_id")
        g = rec.get("goto") or {}
        js = g.get("response") or {}
        arrived = js.get("arrived") or {}
        reason = arrived.get("reason")
        hdg = arrived.get("heading_deg")
        exp_h = float(bparams.STATION_ARRIVAL_HEADING_DEG[sid])
        dh = norm180(float(hdg) - exp_h) if isinstance(hdg, (int, float)) else None
        checks.append(check("5.1.1", "station%d.goto_tx" % i,
                            g.get("http_status") == 200 and js.get("ok") is True,
                            "POST /goto_station ok", {"http": g.get("http_status"), "ok": js.get("ok")}))
        checks.append(check("5.1.2", "station%d.reason" % i, reason == 0, "arrived.reason", reason))
        checks.append(check("5.1.3", "station%d.heading" % i, dh is not None and abs(dh) <= HEADING_TOL_DEG,
                            "arrived.heading vs nominal<=1deg",
                            {"heading_deg": hdg, "expected": exp_h, "delta": dh}))
        est = (g.get("rawlog_est_s"))
        dt = g.get("dt_s")
        if not isinstance(est, (int, float)) or not isinstance(dt, (int, float)):
            warnings.append("station%d: 时间项 N/A" % i)
            checks.append(check("5.1.4", "station%d.dt_budget" % i, None, "dt<=est+1.5",
                                {"dt_s": dt, "est_s": est}))
        else:
            checks.append(check("5.1.4", "station%d.dt_budget" % i, dt <= est + STATION_MARGIN_S,
                                "dt<=est+1.5", {"dt_s": dt, "est_s": est}))
        al = rec.get("align") or {}
        action = rec.get("action")
        goto_ok = (g.get("http_status") == 200 and js.get("ok") is True and reason == 0)
        if action != "align":
            continue
        if not goto_ok:
            checks.append(check("5.1.2", "station%d.align_code" % i, None,
                                "0x16 未发（到站门未过）", {"goto_ok": False}))
            checks.append(check("5.1.5", "station%d.align_residual" % i, None,
                                "0x16 未发（到站门未过）", "N/A"))
            continue
        obs = al.get("arm_observe")
        obs_ok = isinstance(obs, dict) and obs.get("ok") is True
        info = (obs or {}).get("info") or {}
        lift = info.get("lift_read_mm")
        ext = info.get("ext_read_mm")
        within = (obs_ok and isinstance(lift, (int, float)) and isinstance(ext, (int, float))
                  and abs(float(lift) - OBS_LOWER_MM) <= 5.0
                  and abs(float(ext) - OBS_RETRACT_MM) <= 5.0)
        if not within:
            checks.append(check("5.1.5", "station%d.arm_observe" % i, False,
                                "POST /arm_observe ok/回读 ±5mm",
                                {"error": (obs or {}).get("error") if isinstance(obs, dict) else "missing",
                                 "lift_read_mm": lift, "ext_read_mm": ext}))
            checks.append(check("5.1.2", "station%d.align_code" % i, None,
                                "0x16 未发（臂姿门未过）", {"arm_observe_ok": False}))
            checks.append(check("5.1.5", "station%d.align_residual" % i, False,
                                "0x16 FAIL（臂姿门未过）", "N/A"))
            continue
        checks.append(check("5.1.5", "station%d.arm_observe" % i, True,
                            "POST /arm_observe ok/回读 ±5mm",
                            {"lift_read_mm": lift, "ext_read_mm": ext}))
        sa = al.get("result")
        if not sa:
            checks.append(check("5.1.2", "station%d.align_result" % i, False, "0x3B", "missing"))
            checks.append(check("5.1.5", "station%d.align_residual" % i, False, "0x3B", "missing"))
            continue
        _align_checks(checks, i, sa, 0.0)
    ests = [((r.get("goto") or {}).get("rawlog_est_s")) for r in stations]
    align_wait = sum((r.get("align") or {}).get("wait_dt_s") or 0.0 for r in stations
                     if not (r.get("align") or {}).get("skipped"))
    arm_wait = sum(((r.get("align") or {}).get("arm_observe") or {}).get("dt_s") or 0.0
                   for r in stations if not (r.get("align") or {}).get("skipped"))
    elapsed = ev.get("elapsed_s")
    if all(isinstance(e, (int, float)) for e in ests) and isinstance(elapsed, (int, float)):
        budget = sum(ests) + align_wait + arm_wait + TOTAL_MARGIN_S
        checks.append(check("5.1.4", "total_time", elapsed <= budget,
                            "elapsed<=sum(est)+align+arm+3",
                            {"elapsed_s": elapsed, "budget_s": round(budget, 3)}))
    else:
        warnings.append("总时间项 N/A")
        checks.append(check("5.1.4", "total_time", None, "elapsed<=sum(est)+align+arm+3",
                            {"elapsed_s": elapsed}))
    fails = [c for c in checks if c["pass"] is False]
    return all(c["pass"] is not False for c in checks), checks, warnings, fails


# ══════════════════════════ selftest mock bridge ══════════════════════════

class Mock1ABridge(object):
    """进程内 mock 桥：实现 /status /esp/state /rawlog /goto_station /align_station。"""

    def __init__(self, scen):
        self.scen = scen
        self.lock = threading.Lock()
        self.goto_calls = 0
        self.align_pending = None
        self.align_calls = 0
        self.rawlog = []
        self.station_align = None
        self.reasons = list(scen.get("reasons") or [0] * 8)
        self.align_codes = list(scen.get("align_codes") or [0] * 8)
        self.lift_mm = 30.0
        self.retract_mm = 120.0
        self.last_arm_axis = None
        self.arm_present = not scen.get("arm_unavailable")
        self.arm_observe_calls = 0
        self.current_sid = None
        self.map_x = float(scen.get("map_x", 2250.0))
        self.map_y = float(scen.get("map_y", 150.0 if scen.get("zone", 2) == 1 else 2250.0))
        self.reanchor_count = 0

    def add_log(self, text):
        """mock rawlog：按时间戳存，读时再换算 age_s（与真实桥一致）。"""
        self.rawlog.append({"ts": time.time(), "text": text})
        self.rawlog = self.rawlog[-500:]

    def status(self):
        with self.lock:
            h = float(self.scen.get("heading_deg", 180.0 + float(self.scen.get("heading_off", 0.0))))
            st = {
                "x": self.map_x, "y": self.map_y,
                "heading_deg": h, "calibrated": not self.scen.get("uncalibrated"),
                "moving": False,
                "serial": {"open": True, "frame_age_s": 0.02, "frames": 1000},
                "cmds": {"sent": 10, "acked": 10, "timeouts": 0},
                "last_arrived": None, "station_align": dict(self.station_align) if self.station_align else None,
                "arm_pos": ({"axis": self.last_arm_axis, "present": self.arm_present,
                             "busy": False, "failed": False, "calibrated": True, "pos": 0,
                             "pos_mm": (self.lift_mm if self.last_arm_axis == 0 else self.retract_mm)}
                            if self.last_arm_axis is not None else None),
            }
            if self.scen.get("moving"):
                st["moving"] = True
            return st

    def esp_state(self):
        local = local_firmware().get("local_sha256") or ("0" * 64)
        if self.scen.get("identity_fail"):
            local = "f" * 64
        return {"ok": True, "available": True, "phase": "done",
                "esp": {"firmware": {"sha256": local, "bytes": 1000}}}


class MockHandler(BaseHTTPRequestHandler):
    bridge = None

    def log_message(self, fmt, *args):
        return

    def _send(self, code, obj):
        data = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def _body(self):
        n = int(self.headers.get("Content-Length") or 0)
        raw = self.rfile.read(n) if n else b"{}"
        try:
            return json.loads(raw)
        except Exception:
            return {}

    def do_GET(self):
        b = self.bridge
        if self.path.startswith("/status"):
            return self._send(200, b.status())
        if self.path.startswith("/esp/state"):
            return self._send(200, b.esp_state())
        if self.path.startswith("/rawlog"):
            with b.lock:
                now = time.time()
                lines = [{"age_s": (max(0.0, now - ln["ts"]) if "ts" in ln else ln.get("age_s")),
                          "text": ln.get("text")} for ln in b.rawlog]
                return self._send(200, {"ok": True, "lines": lines, "bytes": 100})
        if self.path.startswith("/ping"):
            return self._send(200, {"ok": True})
        return self._send(404, {"error": "not found"})

    def do_POST(self):
        b = self.bridge
        body = self._body()
        if self.path.startswith("/goto_station"):
            with b.lock:
                idx = b.goto_calls
                b.goto_calls += 1
                sid = int(body.get("station_id"))
                b.current_sid = sid
                time.sleep(0.08)   # mock 模拟真实访问耗时，保证 per-visit rawlog 窗口不重叠
                if b.scen.get("goto_delay"):
                    time.sleep(b.scen["goto_delay"])
                if b.scen.get("goto_timeout") and idx == b.scen.get("goto_timeout_idx", 2):
                    time.sleep(b.scen.get("goto_timeout_delay", 0.6))
                if b.scen.get("stop_at") is not None and idx == b.scen.get("stop_at"):
                    return self._send(409, {"ok": False,
                                            "error": "STOP 使执行序列上下文失效（mock）"})
                reason = b.reasons[idx] if idx < len(b.reasons) else 0
                hdg = float(bparams.STATION_ARRIVAL_HEADING_DEG[sid]) + float(b.scen.get("heading_off", 0.0))
                if not b.scen.get("est_missing"):
                    b.add_log("[R] GOTO_STATION sid=%d legs=1 est=%.2fs len=1000mm margin=0.0mm "
                              "start_in_zone=1 offset=0.0,0.0,0.01° legalize=0.0mm" % (sid, 2.5))
                    b.add_log("[R] leg1 n_wp=2 end_h=90.0 tail=129.4 w0=0.000 w1=0.950 spd=1000")
                    b.add_log("[KF] x=1200.0 y=1200.0 h=90.0 b=0.0 sig=(5.0,5.0,0.3,0.1) n=12")
                arrived = {"reason": reason, "x": 0.0, "y": 0.0, "heading_deg": hdg}
                return self._send(200, {"ok": reason == 0, "mode": "goto_station",
                                        "station_id": sid, "station": "mock",
                                        "speed": body.get("speed"), "arrived": arrived,
                                        "elapsed_s": 2.6, "error": None if reason == 0 else "reason=2"})
        if self.path.startswith("/arm_observe"):
            with b.lock:
                b.arm_observe_calls += 1
                if b.scen.get("arm_observe_reject"):
                    return self._send(500, {"ok": False, "error": "mock arm_observe reject"})
            info = {"psi_deg": 180.0, "retract_mm": 80.0, "lower_mm": 100.0,
                    "lift_read_mm": float(b.scen.get("obs_lift_mm", 100.0)),
                    "ext_read_mm": float(b.scen.get("obs_ext_mm", 80.0))}
            return self._send(200, {"ok": True, "arm_observe": info})
        if self.path.startswith("/arm_pos"):
            with b.lock:
                b.last_arm_axis = int(body.get("axis"))
                return self._send(200, {"ok": True, "axis": b.last_arm_axis})
        if self.path.startswith("/arm_move_mm"):
            with b.lock:
                d = int(body.get("dir"))
                mm = int(body.get("mm"))
                if d == 0:
                    b.lift_mm -= mm
                elif d == 1:
                    b.lift_mm += mm
                elif d == 2:
                    b.retract_mm -= mm
                elif d == 3:
                    b.retract_mm += mm
                b.last_arm_axis = 0 if d in (0, 1) else 1
            return self._send(200, {"ok": True, "dir": d, "mm": mm})
        if self.path.startswith("/servo"):
            return self._send(200, {"ok": True, "id": body.get("id"),
                                    "angle_deg": body.get("angle_deg")})
        if self.path.startswith("/align_station"):
            with b.lock:
                idx = b.align_calls
                b.align_calls += 1
                code = b.align_codes[idx] if idx < len(b.align_codes) else 0
                b.station_align = {"kind": "station_align", "code": code, "iters": 1,
                                   "du_px": 1.0, "dv_px": -1.0,
                                   "df0_mm": float(b.scen.get("df0_mm", 12.0)),
                                   "dr0_mm": float(b.scen.get("dr0_mm", -8.0)),
                                   "note": "mock", "at": time.time() + idx * 0.001}
                # 0x16 硬重锚（对齐固件语义）：code==0+站号有效 ⇒ Map 重播种 + 重锚日志
                if code == 0 and b.current_sid is not None and not b.scen.get("reanchor_missing"):
                    zs = {0: (2250.0, 150.0), 1: (2250.0, 2250.0), 2: (600.0, 600.0),
                          3: (600.0, 1800.0), 4: (1200.0, 600.0), 5: (1800.0, 1200.0)}
                    zx, zy = zs.get(b.current_sid, (1200.0, 1200.0))
                    b.map_x, b.map_y = zx, zy
                    b.reanchor_count += 1
                    b.add_log("[M] 0x16 站点重锚 sid=%d z=(%.1f,%.1f)"
                              % (b.current_sid, zx, zy))
                    b.add_log("[M] Map calibrate pos (%.1f, %.1f)" % (zx, zy))
                elif code != 0:
                    b.add_log("[M!] 0x16 未成功 code=%d，不重锚（站号已清）" % code)
                time.sleep(0.05)   # mock 模拟 0x16 收尾耗时，隔离相邻 visit 的日志窗口
            return self._send(200, {"ok": True, "op": 0, "note": "ACK"})
        return self._send(404, {"error": "not found"})


class QuietHTTPServer(ThreadingHTTPServer):
    """mock 服务器：客户端提前断开（超时场景）时不要打印堆栈，保持 selftest 输出确定。"""

    def handle_error(self, request, client_address):
        pass


def start_mock(scen):
    MockHandler.bridge = Mock1ABridge(scen)
    srv = QuietHTTPServer(("127.0.0.1", 0), MockHandler)
    srv.daemon_threads = True
    th = threading.Thread(target=srv.serve_forever, daemon=True)
    th.start()
    return srv, srv.server_address[1], MockHandler.bridge, th


def run_mock_scenario(name, scen, expect_exit):
    """跑一个 mock 场景，返回 (ok, detail)；不改设备、不写正式证据。"""
    global RAWLOG_WINDOW_MARGIN_S
    srv = None
    old_margin = RAWLOG_WINDOW_MARGIN_S
    RAWLOG_WINDOW_MARGIN_S = 0.02   # mock 访问快（goto 80ms），窗口容差调小以隔离 visit
    try:
        srv, port, bridge, th = start_mock(scen)
        client = Client("127.0.0.1", port)
        zone = int(scen.get("zone", 2))
        start_mode = scen.get("start_mode") or ("zone" if scen.get("kf") else "dock")
        ev, pf_checks, pf_warn, pf_viol = preflight(client, zone, start_mode=start_mode)
        exit_code = 0
        aborted = False
        visits = []
        if pf_viol:
            exit_code = 1
        else:
            try:
                if scen.get("kf"):
                    kf = scen["kf"]
                    ok, checks, warn, viol, elapsed, visits, aborted = run_kf_loop(
                        client, ev, kf["pair"], kf["rounds"], scen.get("speed", DEFAULT_SPEED),
                        scen.get("station_timeout", 5.0), scen.get("align_timeout", 5.0))
                    ev["visits"] = visits
                else:
                    ok, checks, warn, viol, elapsed, stations, aborted = run_chain(
                        client, ev, zone, scen.get("speed", DEFAULT_SPEED),
                        scen.get("station_timeout", 5.0), scen.get("align_timeout", 5.0),
                        stations=scen.get("stations"), fail_fast=bool(scen.get("stations")))
                    ev["stations"] = stations
                ev["elapsed_s"] = round(elapsed, 3)
                exit_code = 0 if ok else 1
            except ExecError as exc:
                exit_code = 2
                if isinstance(exc.detail, dict):
                    visits = exc.detail.get("visits") or visits
        problems = []
        if exit_code != expect_exit:
            problems.append("exit=%d expect=%d" % (exit_code, expect_exit))
        for key, attr in (("expect_goto_calls", "goto_calls"),
                          ("expect_align_calls", "align_calls"),
                          ("expect_arm_observe_calls", "arm_observe_calls")):
            if key in scen:
                got = getattr(bridge, attr)
                if got != scen[key]:
                    problems.append("%s=%d expect=%d" % (attr, got, scen[key]))
        if "expect_aborted" in scen and aborted != bool(scen["expect_aborted"]):
            problems.append("aborted=%r expect=%r" % (aborted, scen["expect_aborted"]))
        if "expect_visits" in scen and len(visits) != scen["expect_visits"]:
            problems.append("visits=%d expect=%d" % (len(visits), scen["expect_visits"]))
        if "expect_reanchor_count" in scen and bridge.reanchor_count != scen["expect_reanchor_count"]:
            problems.append("reanchor_count=%d expect=%d"
                            % (bridge.reanchor_count, scen["expect_reanchor_count"]))
        if "expect_reanchor_all" in scen:
            rows = visits if visits else (ev.get("stations") or [])
            aligns = [(v.get("align") or {}) for v in rows
                      if ((v.get("align") or {}).get("result") or {}).get("code") == 0]
            missing = [a for a in aligns if not a.get("reanchor")]
            if scen["expect_reanchor_all"] and missing:
                problems.append("reanchor missing on %d/%d align" % (len(missing), len(aligns)))
            if not scen["expect_reanchor_all"] and len(missing) != len(aligns):
                problems.append("reanchor unexpectedly present on %d/%d"
                                % (len(aligns) - len(missing), len(aligns)))
        if "expect_warning_token" in scen:
            text = "\n".join(warn or [])
            if scen["expect_warning_token"] not in text:
                problems.append("warning token %r missing" % scen["expect_warning_token"])
        if "expect_fail_token" in scen:
            names = [c["name"] for c in checks if c["pass"] is False]
            if not any(scen["expect_fail_token"] in n for n in names):
                problems.append("fail check %r missing (fails=%r)"
                                % (scen["expect_fail_token"], names))
        if "expect_not_reanchored_count" in scen:
            rows = visits if visits else (ev.get("stations") or [])
            got = sum(1 for v in rows
                      if ((v.get("reanchor") or {}).get("not_reanchored") is not None))
            if got != scen["expect_not_reanchored_count"]:
                problems.append("not_reanchored=%d expect=%d"
                                % (got, scen["expect_not_reanchored_count"]))
        detail = "exit=%d expect=%d%s" % (exit_code, expect_exit,
                                          "" if not problems else "; " + "; ".join(problems))
        return (not problems, detail)
    finally:
        RAWLOG_WINDOW_MARGIN_S = old_margin
        if srv is not None:
            srv.shutdown()
            srv.server_close()


def selftest():
    scenarios = [
        ("normal_8_stations", {"zone": 2, "expect_goto_calls": 8,
                               "expect_align_calls": 4, "expect_arm_observe_calls": 4}, 0),
        ("goto_reason2_skips_align", {"zone": 2, "reasons": [0, 0, 2, 0, 0, 0, 0, 0],
                                      "expect_goto_calls": 8, "expect_align_calls": 3,
                                      "expect_arm_observe_calls": 3}, 1),
        ("align_code1", {"zone": 2, "align_codes": [1],
                         "expect_not_reanchored_count": 1}, 1),
        ("align_df0_over_150", {"zone": 2, "df0_mm": 200.0}, 1),
        ("heading_off_1p5", {"zone": 2, "heading_off": 1.5}, 1),
        ("uncalibrated", {"zone": 2, "uncalibrated": True}, 1),
        ("est_missing_na", {"zone": 2, "est_missing": True}, 0),
        ("arm_observe_reject_no_0x16", {"zone": 2, "arm_observe_reject": True,
                                        "expect_align_calls": 0,
                                        "expect_arm_observe_calls": 4}, 1),
        ("arm_observe_readback_bad_no_0x16", {"zone": 2, "obs_lift_mm": 120.0,
                                              "expect_align_calls": 0}, 1),
        ("subset_sid4_ok", {"zone": 2, "stations": [4], "expect_goto_calls": 1,
                            "expect_align_calls": 1, "expect_aborted": False}, 0),
        ("subset_failfast_goto_reason2", {"zone": 2, "stations": [4, 5],
                                          "reasons": [2, 0], "expect_goto_calls": 1,
                                          "expect_align_calls": 0,
                                          "expect_aborted": True}, 1),
        ("goto_timeout", {"zone": 2, "goto_timeout": True, "station_timeout": 0.3,
                          "goto_timeout_delay": 0.6, "goto_timeout_idx": 1}, 2),
        # ---- KF 测量模式（pair 4,5 往返；每趟 2 次 0x16）----
        ("kf_pair45_r2_ok", {"zone": 2, "kf": {"pair": [4, 5], "rounds": 2},
                             "expect_visits": 4, "expect_goto_calls": 4,
                             "expect_align_calls": 4, "expect_arm_observe_calls": 4}, 0),
        ("kf_016_fail_continues", {"zone": 2, "kf": {"pair": [4, 5], "rounds": 2},
                                   "align_codes": [0, 1, 0, 0], "expect_visits": 4,
                                   "expect_align_calls": 4,
                                   "expect_not_reanchored_count": 1}, 1),
        ("kf_goto_fail_continues", {"zone": 2, "kf": {"pair": [4, 5], "rounds": 2},
                                    "reasons": [2, 0, 0, 0], "expect_visits": 4,
                                    "expect_goto_calls": 4, "expect_align_calls": 3}, 1),
        ("kf_arm_fail_continues", {"zone": 2, "kf": {"pair": [4, 5], "rounds": 2},
                                   "arm_observe_reject": True, "expect_visits": 4,
                                   "expect_align_calls": 0}, 1),
        ("kf_stop_aborts", {"zone": 2, "kf": {"pair": [4, 5], "rounds": 2},
                            "stop_at": 1, "expect_visits": 1}, 2),
        # ---- 0x16 硬重锚（2026-10-26 新语义）----
        ("reanchor_log_recorded", {"zone": 2, "expect_reanchor_all": True,
                                   "expect_reanchor_count": 4}, 0),
        ("reanchor_missing_warns", {"zone": 2, "reanchor_missing": True,
                                    "expect_reanchor_all": False,
                                    "expect_warning_token": "0x16 站点重锚"}, 0),
        ("kf_reanchor_recorded", {"zone": 2, "kf": {"pair": [4, 5], "rounds": 1},
                                  "expect_visits": 2, "expect_reanchor_all": True}, 0),
        ("kf_reanchor_missing_fails", {"zone": 2, "reanchor_missing": True,
                                       "kf": {"pair": [4, 5], "rounds": 1},
                                       "expect_visits": 2,
                                       "expect_fail_token": "reanchor"}, 1),
        # ---- KF 起点门：站点声明区内起步（不硬编码 dock2） ----
        ("kf_from_sid4_zone_pass", {"zone": 2, "map_x": 1200.0, "map_y": 2050.0,
                                    "heading_deg": 0.6,
                                    "kf": {"pair": [4, 5], "rounds": 1},
                                    "expect_visits": 2}, 0),
        ("kf_off_zone_reject", {"zone": 2, "map_x": 0.0, "map_y": 0.0,
                                "heading_deg": 180.0,
                                "kf": {"pair": [4, 5], "rounds": 1}}, 1),
    ]
    fails = []
    for name, scen, expect in scenarios:
        try:
            ok, detail = run_mock_scenario(name, scen, expect)
        except Exception as exc:
            ok, detail = False, "exception %r" % (exc,)
        print("  [%s] %s (%s)" % ("PASS" if ok else "FAIL", name, detail))
        if not ok:
            fails.append(name)
    if fails:
        print("SELFTEST: FAIL (%d/%d)" % (len(fails), len(scenarios)))
        return 1
    print("SELFTEST: PASS (%d scenarios)" % len(scenarios))
    return 0


# ══════════════════════════ 主流程 ══════════════════════════

def parse_stations(spec):
    """--stations 4 或 4,5 → 站号列表（subset/单步模式；从 dock2 起步，fail-fast）。"""
    if not spec:
        return None
    ids = []
    for part in str(spec).split(","):
        part = part.strip()
        if not part:
            continue
        try:
            sid = int(part)
        except ValueError:
            raise ValueError("stations 需为逗号分隔站号（如 4 或 4,5），得到 %r" % spec)
        if sid not in bprotocol.GOTO_STATIONS:
            raise ValueError("站号 %r 不在 GOTO_STATIONS %s" % (sid, sorted(bprotocol.GOTO_STATIONS)))
        ids.append(sid)
    if not ids:
        raise ValueError("--stations 为空")
    return ids


def main(argv=None):
    ap = argparse.ArgumentParser(
        description="生产验收 v2：0x1A 站级链路（唯一生产/验收通路；/run 为调试通路）")
    ap.add_argument("--selftest", action="store_true", help="mock bridge 自证（确定性，不碰设备）")
    ap.add_argument("--host", default=None, help="桥 IP（直连；默认 MAIXCAM_IP/MAIXCAM_HOST 或 mDNS）")
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--dry-run", action="store_true", help="只读预检 + 序列展示（0 POST）")
    ap.add_argument("--yes", action="store_true", help="实跑（需授权）")
    ap.add_argument("--analyze", default=None, metavar="EVIDENCE.json", help="离线复算既有证据")
    ap.add_argument("--zone", type=int, choices=(1, 2), default=None)
    ap.add_argument("--speed", type=int, default=DEFAULT_SPEED)
    ap.add_argument("--start-station", type=int, default=None, choices=(0, 1, 2, 3, 4, 5),
                    help="起始站（缺省=本区启停区）；KF 往返从粗加工/暂存起步时显式给")
    ap.add_argument("--repeat", type=int, default=1, help="dry-run 重复次数（只读）")
    ap.add_argument("--stations", default=None,
                    help="单步/子集模式：只跑指定站号（如 4 或 4,5；从 dock2 起步，fail-fast）；缺省=完整 8 站链")
    ap.add_argument("--kf-loop", action="store_true",
                    help="KF 测量模式：pair 站往返 N 回合（每趟 2 次 0x16），证据 kf_measure_*.json")
    ap.add_argument("--pair", default="4,5",
                    help="KF 测量站对（默认 4,5=粗加工↔暂存；必须都在 ALIGN_STATION_IDS）")
    ap.add_argument("--rounds", type=int, default=2,
                    help="KF 测量往返回合数（每回合 2 次 0x16）")
    ap.add_argument("--warmup", type=int, default=1,
                    help="KF 测量 warm-up 回合数（数据保留、记录 warmup_rounds；分析侧剔除，默认 1）")
    ap.add_argument("--station-timeout", type=float, default=STATION_TIMEOUT_S)
    ap.add_argument("--align-timeout", type=float, default=ALIGN_TIMEOUT_S)
    args = ap.parse_args(argv)

    if args.selftest:
        load_bridge_modules()
        return selftest()

    if args.analyze:
        try:
            load_bridge_modules()
            with open(args.analyze, "r", encoding="utf-8") as f:
                ev = json.load(f)
        except Exception as exc:
            print("ANALYZE: FAIL 读取证据失败：%r" % (exc,))
            return 2
        ok, checks, warnings, fails = analyze_evidence(ev)
        print("ANALYZE: %s  pass=%d fail=%d na=%d warnings=%d evidence=%s" % (
            "PASS" if ok else "FAIL",
            sum(1 for c in checks if c["pass"] is True),
            sum(1 for c in checks if c["pass"] is False),
            sum(1 for c in checks if c["pass"] is None),
            len(warnings), os.path.abspath(args.analyze)))
        for c in checks:
            if c["pass"] is False:
                print("  FAIL %s %s value=%r" % (c["criterion"], c["name"], c["value"]))
        return 0 if ok else 1

    try:
        subset = parse_stations(args.stations)
    except ValueError as exc:
        print("ERROR: %s" % exc)
        return 2
    if args.zone is None:
        print("ERROR: 必须显式给 --zone 1|2（不从不可信 Map 位姿推断）")
        return 2
    if subset:
        print("[accept_1a] 单步/子集模式：stations=%s（fail-fast，从 dock%d 起步）"
              % (subset, args.zone))
    kf_pair = None
    if args.kf_loop:
        if subset:
            print("ERROR: --kf-loop 与 --stations 不能同时使用")
            return 2
        try:
            kf_pair = parse_stations(args.pair)
        except ValueError as exc:
            print("ERROR: %s" % exc)
            return 2
        bad = [x for x in (kf_pair or []) if x not in bparams.ALIGN_STATION_IDS]
        if not kf_pair or bad:
            print("ERROR: --pair 站必须都在 ALIGN_STATION_IDS=%s（有环可 0x16），得到 %r"
                  % (list(bparams.ALIGN_STATION_IDS), kf_pair))
            return 2
        if args.rounds < 1:
            print("ERROR: --rounds 需 >=1")
            return 2
        print("[accept_1a] KF 测量模式：pair=%s rounds=%d（每回合 2 次 0x16，速度=%d）"
              % (kf_pair, args.rounds, args.speed))
    if args.dry_run and args.yes:
        print("ERROR: --dry-run 与 --yes 不能同时使用")
        return 2
    if not args.dry_run and not args.yes:
        print("ERROR: 需要 --selftest / --dry-run / --yes / --analyze 之一")
        return 2

    try:
        load_bridge_modules()
        host = resolve_host(args.host)
    except ExecError as exc:
        print("ERROR: %s" % exc)
        return 2
    client = Client(host, args.port)
    ev, pf_checks, pf_warn, pf_viol = preflight(
        client, args.zone, probe_arm=bool(args.yes) and not args.dry_run,
        start_station=args.start_station,
        start_mode="zone" if args.kf_loop else "dock")
    ev["mode"] = "dry_run" if args.dry_run else "real"
    ev["speed"] = args.speed
    ev["subset"] = subset
    ev["fail_fast"] = bool(subset)
    if subset:
        ev["sequence"] = list(subset)
        ev["station_names"] = [bprotocol.GOTO_STATIONS[x] for x in subset]
    if args.kf_loop:
        ev["schema"] = "kf_measure/v1"
        ev["mode"] = "kf_dry_run" if args.dry_run else "kf_measure"
        ev["pair"] = list(kf_pair)
        ev["rounds"] = args.rounds
        ev["warmup_rounds"] = max(0, int(args.warmup))
        visits_plan = [kf_pair[i % 2] for i in range(args.rounds * 2)]
        ev["visits_plan"] = visits_plan
        if args.dry_run:
            ok = not pf_viol
            ev["visits"] = []
            ev["requests_summary"] = {
                "GET": client.counts["GET"], "POST": client.counts["POST"],
                "post_paths": dict(client.counts["posts"]),
                "other": [x for x in client.counts["posts"] if x not in ALLOWED_POST_PATHS],
            }
            finish_evidence(ev, ok, pf_checks, pf_warn, pf_viol, 0.0)
            path = write_kf_evidence(ev)
            print("[accept_1a kf-dry-run] exit=%d pair=%s rounds=%d visits=%s evidence=%s"
                  % (0 if ok else 1, kf_pair, args.rounds, visits_plan, path))
            return 0 if ok else 1
        os.makedirs(EVID_DIR, exist_ok=True)
        lock_path = os.path.join(EVID_DIR, ".accept_1a.lock")
        try:
            fd = os.open(lock_path, os.O_CREAT | os.O_EXCL | os.O_WRONLY)
            os.write(fd, str(os.getpid()).encode())
            os.close(fd)
        except FileExistsError:
            print("ERROR: 已有另一个 accept_1a 采集在运行（%s 存在）" % lock_path)
            return 2
        try:
            if pf_viol:
                finish_evidence(ev, False, pf_checks, pf_warn, pf_viol, 0.0)
                path = write_kf_evidence(ev)
                print("[accept_1a kf] exit=1 preflight 违例=%d evidence=%s"
                      % (len(pf_viol), path))
                return 1
            ok, checks, warnings, viol, elapsed, visits, aborted = run_kf_loop(
                client, ev, kf_pair, args.rounds, args.speed,
                args.station_timeout, args.align_timeout)
            ev["visits"] = visits
            ev["aborted"] = bool(aborted)
            ev["warmup_rounds"] = max(0, int(args.warmup))
            ev["kf_summary"] = {
                "visits": len(visits), "rounds": args.rounds, "pair": list(kf_pair),
                "speed": args.speed, "warmup_rounds": max(0, int(args.warmup)),
                "align_ok": sum(1 for v in visits
                                if (v.get("align") or {}).get("align_ok") is True),
                "df0_dr0": [[((v.get("align") or {}).get("result") or {}).get("df0_mm"),
                             ((v.get("align") or {}).get("result") or {}).get("dr0_mm")]
                            for v in visits],
                "kf_last": [v.get("kf") for v in visits][-3:],
                "reanchor_count": sum(1 for v in visits
                                      if (v.get("align") or {}).get("reanchor")),
                "reanchor_missing": sum(1 for v in visits
                                        if ((v.get("align") or {}).get("result") or {}).get("code") == 0
                                        and not (v.get("align") or {}).get("reanchor")),
            }
            context_after(client, ev)
            finish_evidence(ev, ok, checks, warnings, viol, elapsed)
            path = write_kf_evidence(ev)
            print("[accept_1a kf] exit=%d pair=%s rounds=%d visits=%d pass=%d fail=%d na=%d "
                  "elapsed=%.2fs evidence=%s"
                  % (0 if ok else 1, kf_pair, args.rounds, len(visits),
                     sum(1 for c in checks if c["pass"] is True),
                     sum(1 for c in checks if c["pass"] is False),
                     sum(1 for c in checks if c["pass"] is None), elapsed, path))
            return 0 if ok else 1
        except ExecError as exc:
            d = exc.detail if isinstance(exc.detail, dict) else {}
            ev["exec_error"] = {"kind": exc.kind, "message": str(exc),
                                "detail": d.get("visit") or exc.detail}
            ev["visits"] = d.get("visits") or ev.get("visits") or []
            finish_evidence(ev, False, pf_checks + (d.get("checks") or []),
                            pf_warn + (d.get("warnings") or []),
                            pf_viol + [str(exc)], 0.0)
            try:
                context_after(client, ev)
            except Exception:
                pass
            path = write_kf_evidence(ev)
            print("[accept_1a kf] exit=2 执行失败(%s)：%s evidence=%s" % (exc.kind, exc, path))
            return 2
        except KeyboardInterrupt:
            ev["interrupted"] = True
            finish_evidence(ev, False, pf_checks, pf_warn, pf_viol + ["SIGINT"], 0.0)
            path = write_kf_evidence(ev)
            print("[accept_1a kf] exit=130 SIGINT；部分证据：%s" % path)
            return 130
        finally:
            try:
                os.unlink(lock_path)
            except OSError:
                pass
    if args.dry_run:
        ok = not pf_viol
        ev["stations"] = []
        ev["requests_summary"] = {
            "GET": client.counts["GET"], "POST": client.counts["POST"],
            "post_paths": dict(client.counts["posts"]),
            "other": [p for p in client.counts["posts"] if p not in ("/goto_station", "/align_station")],
        }
        finish_evidence(ev, ok, pf_checks, pf_warn, pf_viol, 0.0)
        ev["plan"] = {"sequence": ev["sequence"], "station_names": ev["station_names"],
                      "align_station_ids": ev["align_station_ids"], "speed": args.speed,
                      "subset": subset, "fail_fast": bool(subset),
                      "note": "0x1A 规划在固件 core0（桥无只读预演接口）；dry-run 不动臂/不发命令，"
                              "arm_observe 只在 --yes 每站 0x16 前调用"}
        path = write_evidence(ev)
        print("[accept_1a dry-run] exit=%d zone=%d sequence=%s stations=%d evidence=%s" % (
            0 if ok else 1, args.zone, ev["sequence"], len(ev["sequence"]), path))
        return 0 if ok else 1
    # ── 实跑（需 --yes；单实例锁）──
    os.makedirs(EVID_DIR, exist_ok=True)
    lock_path = os.path.join(EVID_DIR, ".accept_1a.lock")
    try:
        fd = os.open(lock_path, os.O_CREAT | os.O_EXCL | os.O_WRONLY)
        os.write(fd, str(os.getpid()).encode())
        os.close(fd)
    except FileExistsError:
        print("ERROR: 已有另一个 accept_1a 采集在运行（%s 存在）；并发会污染证据" % lock_path)
        return 2
    try:
        if pf_viol:
            finish_evidence(ev, False, pf_checks, pf_warn, pf_viol, 0.0)
            path = write_evidence(ev)
            print("[accept_1a] exit=1 preflight 违例=%d evidence=%s" % (len(pf_viol), path))
            return 1
        ok, checks, warnings, viol, elapsed, stations, aborted = run_chain(
            client, ev, args.zone, args.speed, args.station_timeout, args.align_timeout,
            stations=subset, fail_fast=bool(subset))
        ev["stations"] = stations
        ev["aborted"] = bool(aborted)
        context_after(client, ev)
        finish_evidence(ev, ok, checks, warnings, viol, elapsed)
        path = write_evidence(ev)
        print("[accept_1a] exit=%d zone=%d%s stations=%d/%d pass=%d fail=%d na=%d elapsed=%.2fs evidence=%s" % (
            0 if ok else 1, args.zone,
            (" subset=%s fail_fast=%s" % (subset, bool(subset))) if subset else "",
            sum(1 for s in stations if (s.get("goto") or {}).get("http_status") == 200),
            len(stations),
            sum(1 for c in checks if c["pass"] is True),
            sum(1 for c in checks if c["pass"] is False),
            sum(1 for c in checks if c["pass"] is None),
            elapsed, path))
        return 0 if ok else 1
    except ExecError as exc:
        ev["exec_error"] = {"kind": exc.kind, "message": str(exc), "detail": exc.detail}
        finish_evidence(ev, False, pf_checks, pf_warn, pf_viol + [str(exc)], 0.0)
        try:
            context_after(client, ev)
        except Exception:
            pass
        path = write_evidence(ev)
        print("[accept_1a] exit=2 执行失败(%s)：%s evidence=%s" % (exc.kind, exc, path))
        return 2
    except KeyboardInterrupt:
        ev["interrupted"] = True
        finish_evidence(ev, False, pf_checks, pf_warn, pf_viol + ["SIGINT"], 0.0)
        path = write_evidence(ev)
        print("[accept_1a] exit=130 SIGINT，已写部分证据：%s" % path)
        return 130
    finally:
        try:
            os.unlink(lock_path)
        except OSError:
            pass


if __name__ == "__main__":
    sys.exit(main())

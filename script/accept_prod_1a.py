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
import csv
import json
import math
import os
import random
import re
import socket
import sys
import threading
import time
import urllib.error
import urllib.request
import zlib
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

# ── ILC 重复测量（每有向腿 2D 补偿迭代学习验收；设计见 temp/design/ILC_ACCEPT_DESIGN.md）──
# 学习算法/状态在固件；本工具只按 baseline→learn→freeze 阶段驱动往返、用 0x16 的 df0/dr0
# 测物理残差、出表/收敛曲线/三段统计。e 口径（与固件学习式 c←clamp(c+0.5e) 对齐）：
#   df0/dr0 = 0x16 首次修正量（车体系 f 前/r 右，固件 Chassis_AlignRing 的 J^-1·(−e_px)）；
#   e_field = R(h)·(df0,dr0)，旋转取"车头=(cos h,sin h)、车体右=(−sin h,cos h)"（与固件同式）；
#   到站物理偏移 q_field = −e_field（只记录）；|e_phys| = hypot(df0,dr0)（旋转不变）。
# 阶段开关：固件当前无 ILC 状态/开关命令 ⇒ 自动降级为"纯测量+计划阶段标注"
#   （phase_enforced=False、冻结段收敛/振荡判据记 N/A + warning；不静默 PASS、不放宽物理判据）。
# 建议协议（**待 Lead 批准，勿私自落地**）：
#   GET  /status → "ilc": {"mode":0|1|2, "mode_name":"off|learn|freeze",
#                          "legs":{"4->5":{"cx_mm":..,"cy_mm":..,"n":..}, ...}, ...}
#   POST /ilc_control {"op":0|1|2|3}  0=off(不补偿不学习) 1=learn(补偿+学习)
#                                     2=freeze(补偿不学习) 3=reset(清表)
#   ESP32 帧建议 0x3F ILC_CTL [op]（ACK=1）；学习表在 RAM（复位清空），日志 "[ILC] ..."。
ILC_SCHEMA = "ilc/v1"
ILC_PHASES = ("baseline", "learn", "freeze")
ILC_PHASE_MODE = {"baseline": 0, "learn": 1, "freeze": 2}
ILC_MODE_NAME = {0: "off", 1: "learn", 2: "freeze"}
ILC_STATUS_KEY = "ilc"
ILC_CTRL_PATH = "/ilc_control"
ILC_ALLOWED_POST_PATHS = tuple(ALLOWED_POST_PATHS) + (
    "/arm_observe", ILC_CTRL_PATH, "/locate_start", "/station_heading",
    "/calibrate", "/turn")
HEADING_LOCATE_TIMEOUT_S = 60.0   # 0x20 action=8 三环定位完成等待上限
HEADING_MEAS_TIMEOUT_S = 30.0     # 0x17 航向量测完成等待上限
HEADING_MEAS_ARRIVED_TIMEOUT_S = 10.0
HEADING_TURN_TIMEOUT_S = 30.0     # 0x08 TURN_TO 完成等待上限
HEADING_SANITY_MAX_DEG = 30.0     # 0x17 h_true 与 Map 航向合理性门（>30° 判 invalid，非看门狗）
ILC_ROLLING_WINDOW = 3          # 滚动均值窗口（样本）
ILC_BOOT_ITERS = 2000           # bootstrap 重采样次数
ILC_BOOT_ALPHA = 0.05           # 95% 区间
ILC_BIAS_SIGMAS = 3.0           # 启用门：2D 门 t_2D>=3；en_x/en_y 不作判据
ILC_MIN_SAMPLES = 8             # 启用门最少样本（N>=8）
ILC_T_STAT_MIN = 2.0            # 学习段末轮 t 门槛（不降）
ILC_LEARN_ROLLING_LIMIT_MM = 20.0   # 5->4 学习后滚动均值上限
ILC_MIN_LEARN_FREEZE_SAMPLES = 12   # 5->4 判据所需 learn+freeze 有效样本数
ILC_MIN_POST_ENABLE_SAMPLES = 4     # 5->4 主判据：post-enable 有效样本数下限
ILC_NO_DEGRADE_MM = 10.0        # 4->5 不劣化容差（相对启用前均值）
ILC_OSC_RISE_MM = 10.0          # 启用后滚动均值回升上限
ILC_OSC_FLIPS_MAX = 1           # 允许的滚动均值符号翻转次数（无振荡）
ILC_OSC_DEADBAND_MM = 5.0       # 符号翻转死区
ILC_FREEZE_C_DELTA_MM = 10.0    # 冻结段 c 变化容差（噪声带 ~2σ/√N；非停学命令）
ILC_FREEZE_E_LIMIT_MM = 20.0    # 单次 |e| 参考（只记录，不作通过条件）
ILC_LEARN_E_LIMIT_MM = 200.0    # 固件学习门：|e|>200mm 不学习
ILC_STEP_LIMIT_MM = 50.0        # 单次 c 变化上限（2D 赋值可一次到 mean，限 50）
ILC_TOTAL_LIMIT_MM = 50.0       # 固件累计补偿限幅（LEARN_COMP_MAX_MM=50）
ILC_STATE_MISMATCH_MM = 5.0     # 固件 c 与 mean 模长一致性容差
ILC_SKIP_FIRST_LEG = 1          # 剔除人工摆放/3参calibrate后的首腿
ILC_EXPECT_ENABLE_ROUND = 8     # 验收期望：5->4 第 8 轮启用（pooled sd_2D, N>=8, t_2D>=3）
ILC_EXPECT_NEVER_ENABLE_LEG = "4->5"
ILC_SHARED_VECTORS_PATH = os.path.join(REPO, "temp", "ilc", "shared_vectors.json")
ILC_E_CONVENTION = ("e_landing=-Rot(h)(df0,dr0)（物理落点偏差，验收统计用）；"
                    "c_comp=+Rot(h)(df0,dr0)=-e_landing（固件补偿坐标，报表分列）；"
                    "统计对象 u=w+c_applied（w=c_comp）；2D 门 t_2D=|mean(u)|/se_2D，"
                    "se_2D=sqrt((var_ux+var_uy)/2)/sqrt(N)，N>=8 且 t_2D>=3 才启用")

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
                "[SA]", "[ILC]")   # [SA]=0x16 精定位闭环固件日志（J/e/moved）；[M] 0x16 站点重锚=0x16 成功后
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


VISIT_MATCH = ("[R]", "[R!]", "[SA]", "[KF]", "[ILC]", "[ST]", "[ST!]",
               "[M] 0x16 站点重锚",
               "[M] Map calibrate pos", "[M] Map calibrate pos+heading", "[M!]")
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
            out.append({"age_s": age, "text": text[:240],
                        "ts": round(float(ts), 4)})
    out.sort(key=lambda x: float(x.get("ts") or 0.0))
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
        rec["t0"] = visit_t0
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
            if (rec.get("ilc_state") or {}).get("state") is None:
                rec["ilc_state"] = {"source": "rawlog[ILC]",
                                "state": ilc_state_from_log_lines(rec["rawlog_matched"])}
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
            if (rec.get("ilc_state") or {}).get("state") is None:
                rec["ilc_state"] = {"source": "rawlog[ILC]",
                                "state": ilc_state_from_log_lines(rec["rawlog_matched"])}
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
        if (rec.get("ilc_state") or {}).get("state") is None:
            rec["ilc_state"] = {"source": "rawlog[ILC]",
                                "state": ilc_state_from_log_lines(rec["rawlog_matched"])}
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



# ══════════════════ ILC 重复测量（每有向腿 2D 补偿滚动均值型迭代学习验收）══════════════════
# Lead 2026-10-27 最终口径：
#   · 序列默认 baseline 2 + learn 10 + freeze 2 = 14 轮（快速定性 12 轮：2+8+2）；
#     期间**禁止发 0x06/0x11/0x12**（会清统计/破坏协议）；校准与摆放在会话开头一次性完成。
#   · 符号（严格分开，不混用）：
#       e_landing = −Rot(h)·(df0,dr0)   物理落点偏差（验收统计/判据用）
#       c_comp    = +Rot(h)·(df0,dr0)   固件补偿量坐标（= −e_landing；读 /status.ilc 用）
#     Rot(h)：车头=(cos h,sin h)、车体右=(−sin h,cos h)（固件 Chassis_AlignRing 同式）。
#   · 判据（单次 |e| 只记录，不作通过条件）：
#       ① 5→4 学习后滚动均值 ≤20mm（learn+freeze 有效样本 >=12）；
#       ② 4→5 未启用且不劣化（滚动均值不高于基线+10mm）；
#       ③ 无振荡（启用后滚动均值不回升 >10mm，符号翻转 <=1 次）；
#       ④ 冻结段 c 不变（首/末冻结 visit 的 c 向量差 <=0.5mm）；
#       ⑤ 0x16 成功率 100%；⑥ 期间无 calibrate（0x06/0x11/0x12）；⑦ 锁单一固件。
#   · 学习状态在固件：每腿存 N/mean/sd（c_comp 坐标）与 c；N>=3 且 |mean|>2·sd/√N 才启用；
#     随机滑移不靠学习消除。
# 阶段开关（固件未提供则降级为纯测量+计划阶段标注，统计类判据记 N/A，不静默 PASS）：
#   GET  /status → "ilc": {"mode":0|1|2, "mode_name":"off|learn|freeze",
#                          "legs":{"4->5":{"n":..,"mean_x_mm":..,"mean_y_mm":..,"sd_mm":..,
#                                          "cx_mm":..,"cy_mm":..,"enabled":bool}}}
#   POST /ilc_control {"op":0|1|2|3}（0=off 1=learn 2=freeze 3=reset；待 Lead 批准后落地）
ILC_PROTOCOL_VIOLATION_MARKERS = ("[ILC] 0x06", "[ILC] 0x11", "[ILC] 0x12",
                                  "[I] GYRO SCALE", "[I] IMU 官方校准完成")
ILC_CALIBRATE_TOKENS = ("0x06", "0x11", "0x12", "calibrate")


def _ilc_num(v):
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        return None
    return float(v)


def _ilc_leg_hash(leg):
    return int(zlib.crc32(str(leg).encode("utf-8")) & 0xFFFFFFFF)


def ilc_leg_id(from_sid, to_sid):
    return "%d->%d" % (int(from_sid), int(to_sid))


def _ilc_rot_body_to_field(df0_mm, dr0_mm, heading_deg):
    h = math.radians(float(heading_deg))
    c, s = math.cos(h), math.sin(h)
    return (float(df0_mm) * c - float(dr0_mm) * s,
            float(df0_mm) * s + float(dr0_mm) * c)


def ilc_e_landing(df0_mm, dr0_mm, heading_deg):
    x, y = _ilc_rot_body_to_field(df0_mm, dr0_mm, heading_deg)
    return (-x, -y)


def ilc_c_comp(df0_mm, dr0_mm, heading_deg):
    return _ilc_rot_body_to_field(df0_mm, dr0_mm, heading_deg)


def ilc_phase_of_round(round_i, baseline_rounds, learn_rounds, freeze_rounds):
    if round_i <= baseline_rounds:
        return "baseline"
    if round_i <= baseline_rounds + learn_rounds:
        return "learn"
    return "freeze"


def ilc_detect_start_sid(client):
    try:
        r = client.get("/status", timeout=STATUS_TIMEOUT_S)
    except ExecError:
        return None
    st = r.get("json") or {}
    sx, sy = _ilc_num(st.get("x")), _ilc_num(st.get("y"))
    if sx is None or sy is None:
        return None
    zone_mm = float(getattr(bparams, "ROUTE_ST_ZONE_MM", 150.0))
    best = None
    for sid, (px, py) in (getattr(bparams, "STATION_POS_MM", {}) or {}).items():
        dx, dy = sx - float(px), sy - float(py)
        if abs(dx) <= zone_mm and abs(dy) <= zone_mm:
            d = dx * dx + dy * dy
            if best is None or d < best[0]:
                best = (d, int(sid))
    return None if best is None else best[1]


def ilc_build_plan(pair, start_sid, baseline_rounds, learn_rounds, freeze_rounds,
                   repeat_mode=False):
    p0, p1 = int(pair[0]), int(pair[1])
    total_rounds = int(baseline_rounds) + int(learn_rounds) + int(freeze_rounds)
    if start_sid is None:
        raise ExecError("ilc_start", "无法从 /status 判定起点站（位姿缺失）；先把车摆到 %s 或 %s 的站点声明区"
                        % (p0, p1))
    start_sid = int(start_sid)
    if start_sid not in (p0, p1):
        raise ExecError("ilc_start", "ILC 起点必须在 pair [%d,%d] 的站点声明区内（当前最近站 %d）；"
                        "先人工把车摆到 %d 或 %d（工具不做 0x06 重播种）"
                        % (p0, p1, start_sid, p0, p1))
    other = p1 if start_sid == p0 else p0
    visits_plan, prev = [], start_sid
    for k in range(total_rounds * 2):
        tgt = other if (k % 2 == 0) else start_sid
        idx = k + 1
        round_i = (idx + 1) // 2
        phase = "repeat" if repeat_mode else ilc_phase_of_round(
            round_i, baseline_rounds, learn_rounds, freeze_rounds)
        visits_plan.append({"i": idx, "round": round_i,
                            "leg_in_round": 1 if idx % 2 == 1 else 2,
                            "phase": phase, "from_sid": prev, "target_sid": tgt,
                            "leg": ilc_leg_id(prev, tgt)})
        prev = tgt
    rounds_plan = []
    for round_i in range(1, total_rounds + 1):
        vs = [v for v in visits_plan if v["round"] == round_i]
        rounds_plan.append({"round": round_i,
                            "phase": ("repeat" if repeat_mode else ilc_phase_of_round(
                                round_i, baseline_rounds, learn_rounds, freeze_rounds)),
                            "visits": [v["i"] for v in vs],
                            "legs": [v["leg"] for v in vs]})
    warnings = []
    if start_sid == p0:
        warnings.append("ilc_start=pair[0]：首轮目标是 %d（pair[1]），round 边界=回到起点站 %d"
                        % (other, start_sid))
    if not repeat_mode and total_rounds not in (14, 12):
        warnings.append("ilc_rounds_nonstandard: 总轮数=%d（标准 14 / 快速 12）；"
                        "样本量可能不足，统计类判据自动记 N/A" % total_rounds)
    return visits_plan, rounds_plan, warnings


def ilc_read_state(client):
    out = {"source": None, "state": None, "error": None}
    try:
        r = client.get("/status", timeout=STATUS_TIMEOUT_S)
    except ExecError as exc:
        out["error"] = repr(exc)[:160]
        return out
    st = r.get("json") or {}
    ilc = st.get(ILC_STATUS_KEY)
    if isinstance(ilc, dict):
        out["source"] = "status." + ILC_STATUS_KEY
        out["state"] = ilc
    return out


def ilc_read_lines(client, limit=8):
    try:
        _, raw = read_rawlog(client)
    except Exception:
        return []
    lines = raw.get("lines") or []
    order = sorted(range(len(lines)), key=lambda i: lines[i].get("age_s", 0.0))
    out = []
    for idx in reversed(order):
        text = lines[idx].get("text") or ""
        if "[ILC]" in text:
            out.append(text[:240])
            if len(out) >= limit:
                break
    return list(reversed(out))


def ilc_state_from_log_lines(lines):
    """从 rawlog 的 [ILC] 行重建学习状态（真实固件无 /status.ilc 时的唯一状态来源）。

    固件格式（main.cpp）：
      [ILC] <f>→<t> df0=.. dr0=.. h=.. rc=.. n=.. c_comp=(x,y) e_landing=(x,y) t=(tx,ty)
            en=.. fz=.. apply=..
      [ILC] sid=<t> dest=(x,y) c_comp=(x,y)
    返回 {"available": True, "source": "rawlog[ILC]", "legs": {leg: {n, cx_mm, cy_mm, enabled}}}。
    """
    legs = {}
    for ln in lines or []:
        text = ln if isinstance(ln, str) else (ln.get("text") or "")
        if "[ILC]" not in text:
            continue
        m = re.search(r"\[ILC\]\s*(\d+)\s*(?:→|->)\s*(\d+)\s+df0=", text)
        if m:
            f_sid, t_sid = int(m.group(1)), int(m.group(2))
            leg = "%d->%d" % (f_sid, t_sid)
            ent = legs.setdefault(leg, {"n": None, "cx_mm": None, "cy_mm": None,
                                        "enabled": None})
            m2 = re.search(r"\bn=(\d+)", text)
            if m2:
                ent["n"] = int(m2.group(1))
            m3 = re.search(r"c_comp=\((-?[\d.]+),(-?[\d.]+)\)", text)
            if m3:
                ent["cx_mm"] = float(m3.group(1))
                ent["cy_mm"] = float(m3.group(2))
            m4 = re.search(r"\ben=(\d+)(?:/(\d+))?", text)
            if m4:
                en = int(m4.group(1))
                if m4.group(2) is not None:
                    en = max(en, int(m4.group(2)))
                ent["enabled"] = bool(en)
            legs[leg] = ent
            continue
        m5 = re.search(r"\[ILC\]\s*sid=(\d+)\s+dest=.*?c_comp=\((-?[\d.]+),(-?[\d.]+)\)", text)
        if m5:
            t_sid = int(m5.group(1))
            legs.setdefault("%d-->" % t_sid, {})
            legs["last_goto_c_%d" % t_sid] = {"cx_mm": float(m5.group(2)),
                                              "cy_mm": float(m5.group(3))}
    if not legs:
        return {"available": False, "detail": "rawlog 无 [ILC] 行"}
    clean = {k: v for k, v in legs.items() if not k.startswith("last_goto_c_")}
    return {"available": True, "source": "rawlog[ILC]", "legs": clean}



def ilc_switch_try(client, phase, support):
    res = {"phase": phase, "op": (0 if phase == "repeat" else ILC_PHASE_MODE.get(phase)),
           "attempted": False, "applied": False, "http": None, "response": None, "error": None}
    op = res["op"]
    if op is None:
        res["error"] = "unknown_phase"
        return res
    if support.get("available") is False:
        res["error"] = "switch_unsupported"
        return res
    res["attempted"] = True
    try:
        r = client.post(ILC_CTRL_PATH, {"op": op}, timeout=STATUS_TIMEOUT_S)
    except ExecError as exc:
        support["available"] = False
        support["errors"].append("no_endpoint: %r" % (exc,))
        res["error"] = "no_endpoint"
        return res
    res["http"] = r["status"]
    res["response"] = r.get("json")
    js = r.get("json") or {}
    if r["status"] == 200 and js.get("ok") is True:
        res["applied"] = True
        support["available"] = True
        if isinstance(js.get(ILC_STATUS_KEY), dict):
            support["state"] = js[ILC_STATUS_KEY]
            support["source"] = "POST " + ILC_CTRL_PATH
        return res
    res["error"] = (js.get("error") or ("http_%s" % r["status"]))[:160]
    if r["status"] in (404, 405):
        support["available"] = False
    return res


def ilc_scan_protocol(rows):
    """扫描期间 0x06/0x11/0x12 合法性（[ST] 行佐证；不伪造）。

    每条 rawlog 行按**绝对时间戳归属**到唯一 visit（最大 t0<=ts 的 visit），
    避免相邻 visit 的 0.3s 窗口重叠导致同一行被重复计数（也避免把上一站
    的 [ST] 误配给下一站的 0x06）。
    合法 0x06：紧跟同站 0x17 成功（[ST] psi/ref/e/h_true → "Map calibrate pos+heading"
    且 heading≈h_true）或 [ILC] 0x06 紧跟 [ST]；0x16 硬重锚的
    "Map calibrate pos (x,y)" 以 "[M] 0x16 站点重锚" 为合法佐证。
    其余 0x06（无 [ST] 佐证 / 仅位置 / 不同站）与 0x11/0x12 判协议无效。
    """
    info = {"hits": [], "legal_06": 0, "st_ok": 0, "st_fail": 0,
            "expected_legal_06": len(rows), "events": 0}
    t0s = []
    for r in rows:
        t0 = _ilc_num(r.get("t0")) if isinstance(r, dict) else None
        t0s.append(t0)
    # 归属：ts 落在 [t0_i, t0_{i+1}) 的行属于 visit i；无 t0 时退回按行自身窗口。
    order = [i for i, t in enumerate(t0s) if t is not None]
    order.sort(key=lambda i: t0s[i])
    def owner(ts):
        if ts is None or not order:
            return None
        lo, hi = 0, len(order) - 1
        best = None
        for idx in order:
            if t0s[idx] <= ts:
                best = idx
            else:
                break
        return best
    assigned = {i: [] for i in range(len(rows))}
    for i, r in enumerate(rows):
        for ln in r.get("rawlog_matched") or []:
            text = (ln.get("text") if isinstance(ln, dict) else str(ln)) or ""
            ts = ln.get("ts") if isinstance(ln, dict) else None
            if not text:
                continue
            ow = owner(ts if isinstance(ts, (int, float)) else None)
            if ow is None:
                ow = i
            assigned.setdefault(ow, []).append(
                {"visit": rows[ow].get("i") if ow < len(rows) else r.get("i"),
                 "text": text, "ts": ts})
    for i in sorted(assigned.keys()):
        evs = sorted(assigned[i], key=lambda e: (e["ts"] is None, e["ts"] or 0.0))
        # 同一 visit 的 rawlog 行会随相邻窗口重叠被读多次（时间戳只差请求抖动）：
        # 按文本去重（协议标记每 visit 至多一条），避免把合法 0x06/[ST] 重复计数。
        deduped, seen_text = [], set()
        for ev in evs:
            if ev["text"] in seen_text:
                continue
            seen_text.add(ev["text"])
            deduped.append(ev)
        evs = deduped
        st_recent = None
        for k, ev in enumerate(evs):
            text = ev["text"]
            prev = evs[k - 1]["text"] if k > 0 else ""
            nxt = evs[k + 1]["text"] if k + 1 < len(evs) else ""
            if "[ST]" in text and "h_true=" in text:
                parsed = _ilc_parse_st_line(text)
                if parsed:
                    st_recent = parsed["h_true_deg"]
                    info["st_ok"] += 1
            elif "[ST!]" in text:
                info["st_fail"] += 1
            elif ("[M] Map calibrate pos+heading" in text
                  or "[ILC] 0x06" in text):
                hm = re.search(r"pos\+heading \((-?[\d.]+), (-?[\d.]+), (-?[\d.]+) deg\)",
                               text)
                same_st = True
                if hm and st_recent is not None:
                    same_st = abs(norm180(float(hm.group(3)) - st_recent)) <= 0.1
                if st_recent is not None and same_st:
                    info["legal_06"] += 1
                    st_recent = None
                else:
                    info["hits"].append({"visit": ev["visit"],
                                         "type": "0x06_without_0x17_success",
                                         "line": text[:200]})
            elif "[M] Map calibrate pos (" in text:
                reanchor_ok = ("[M] 0x16 站点重锚" in prev
                               or "[M] 0x16 站点重锚" in nxt)
                if not reanchor_ok:
                    info["hits"].append({"visit": ev["visit"],
                                         "type": "0x06_position_only_without_0x17",
                                         "line": text[:200]})
            for mk in ("[ILC] 0x11", "[ILC] 0x12", "[I] GYRO SCALE",
                       "[I] IMU 官方校准完成"):
                if mk in text:
                    info["hits"].append({"visit": ev["visit"], "type": mk,
                                         "line": text[:200]})
        info["events"] += len(evs)
    return info



def ilc_visit_row(rec, skip_first_leg=1):
    g = rec.get("goto") or {}
    resp = g.get("response") or {}
    arrived = resp.get("arrived") or {}
    al = rec.get("align") or {}
    sa = al.get("result") or {}
    obs = al.get("arm_observe") or {}
    hdg = _ilc_num(arrived.get("heading_deg"))
    df0 = _ilc_num(sa.get("df0_mm"))
    dr0 = _ilc_num(sa.get("dr0_mm"))
    e_abs = math.hypot(df0, dr0) if (df0 is not None and dr0 is not None) else None
    if df0 is not None and dr0 is not None and hdg is not None:
        ex, ey = ilc_e_landing(df0, dr0, hdg)
        cx, cy = ilc_c_comp(df0, dr0, hdg)
    else:
        ex = ey = cx = cy = None
    nominal = (bparams.STATION_ARRIVAL_HEADING_DEG.get(int(rec.get("station_id")))
               if hasattr(bparams, "STATION_ARRIVAL_HEADING_DEG") else None)
    dh = norm180(hdg - float(nominal)) if (hdg is not None and isinstance(nominal, (int, float))) else None
    code = sa.get("code") if sa else None
    align_ok = bool(code == 0 and df0 is not None and dr0 is not None
                    and abs(df0) <= ALIGN_DF_LIMIT_MM and abs(dr0) <= ALIGN_DF_LIMIT_MM)
    post = al.get("post_residual_mm")
    hc = rec.get("heading_calib") or {}
    excluded = bool(int(skip_first_leg) > 0 and rec.get("i") <= int(skip_first_leg))
    raw_lines = []
    for ln in rec.get("rawlog_matched") or []:
        text = (ln.get("text") if isinstance(ln, dict) else str(ln)) or ""
        ts = ln.get("ts") if isinstance(ln, dict) else None
        raw_lines.append({"text": text[:240],
                          "ts": (round(float(ts), 4)
                                 if isinstance(ts, (int, float)) else None)})
    return {
        "i": rec.get("i"), "t0": rec.get("t0"),
        "round": rec.get("round"), "phase": rec.get("phase"),
        "leg": rec.get("leg"), "from_sid": rec.get("from_sid"),
        "to_sid": rec.get("station_id"), "station_name": rec.get("name"),
        "goto_http": g.get("http_status"), "goto_tx_ok": bool(g.get("ok")),
        "goto_ok": bool(g.get("ok")), "reason": arrived.get("reason"),
        "dt_s": g.get("dt_s"), "route_legs": len(g.get("legs") or []),
        "heading_deg": hdg, "heading_nominal_deg": nominal, "heading_delta_deg": dh,
        "heading_ok": bool(dh is not None and abs(dh) <= HEADING_TOL_DEG),
        "arm_ok": bool(obs.get("ok")), "arm_within_tol": bool(obs.get("within_tol")),
        "arm_error": obs.get("error"), "arm_info": obs.get("info"),
        "align_code": code, "align_iters": sa.get("iters"),
        "align_result_present": bool(sa), "align_ok": align_ok,
        "df0_mm": df0, "dr0_mm": dr0, "e_abs_mm": (round(e_abs, 3) if e_abs is not None else None),
        "e_landing_x_mm": (round(ex, 3) if ex is not None else None),
        "e_landing_y_mm": (round(ey, 3) if ey is not None else None),
        "c_comp_x_mm": (round(cx, 3) if cx is not None else None),
        "c_comp_y_mm": (round(cy, 3) if cy is not None else None),
        "du_px": sa.get("du_px"), "dv_px": sa.get("dv_px"),
        "wait_dt_s": al.get("wait_dt_s"),
        "post_residual_mm": (post or {}).get("value_mm") if isinstance(post, dict) else None,
        "reanchor_found": bool(al.get("reanchor")) if code == 0 else None,
        "align_error": ("0x3B 缺失/超时" if sa is None and not al.get("skipped")
                        else (al.get("reason") if al.get("skipped") else None)),
        "ilc_lines": rec.get("ilc_lines") or [],
        "ilc_state": (rec.get("ilc_state") or {}).get("state"),
        "rawlog_matched": raw_lines,
        "heading_measure_ok": bool(hc.get("measure_ok")),
        "heading_e_deg": hc.get("e_deg"),
        "h_true_deg": hc.get("h_true_deg"),
        "heading_after_deg": hc.get("heading_after_deg"),
        "heading_after_err_deg": hc.get("heading_after_err_deg"),
        "heading_correct_ok": bool(hc.get("ok")),
        "heading_locate_ok": bool((hc.get("locate") or {}).get("ok")),
        "heading_sanity_ok": (None if hc.get("sanity_err_deg") is None
                              else bool(hc.get("sanity_err_deg") is not None
                                        and abs(hc["sanity_err_deg"])
                                        <= HEADING_SANITY_MAX_DEG)),
        "heading_sanity_err_deg": hc.get("sanity_err_deg"),
        "heading_map_deg": hc.get("map_heading_deg"),
        "heading_invalid": bool(hc.get("invalid")),
        "heading_fail_reason": hc.get("error"),
        "heading_st_line": hc.get("st_line"),
        "excluded_sample": excluded,
        "exclude_reason": ("first_leg_after_placement" if excluded else None),
        "valid": bool(align_ok and not excluded),
        "outlier_e200": bool(e_abs is not None and e_abs > ILC_LEARN_E_LIMIT_MM),
    }


def _ilc_abs_stats(vals):
    vals = [float(v) for v in vals if isinstance(v, (int, float))]
    if not vals:
        return {"n": 0, "mean": None, "median": None, "max": None}
    sv = sorted(vals)
    n = len(sv)
    med = sv[n // 2] if n % 2 else 0.5 * (sv[n // 2 - 1] + sv[n // 2])
    return {"n": n, "mean": round(sum(vals) / n, 3), "median": round(med, 3),
            "max": round(sv[-1], 3)}


def _ilc_vec_stats(samples):
    n = len(samples)
    if n == 0:
        return {"n": 0, "mean_x_mm": None, "mean_y_mm": None, "mean_norm_mm": None,
                "sd_x_mm": None, "sd_y_mm": None, "sd_comb_mm": None,
                "bias_limit_mm": None, "bias_significant": False, "t": None}
    mx = sum(x for x, _ in samples) / n
    my = sum(y for _, y in samples) / n
    if n > 1:
        vx = sum((x - mx) ** 2 for x, _ in samples) / (n - 1)
        vy = sum((y - my) ** 2 for _, y in samples) / (n - 1)
    else:
        vx = vy = 0.0
    sd_comb = math.sqrt(0.5 * (vx + vy))
    mean_norm = math.hypot(mx, my)
    limit = ILC_BIAS_SIGMAS * sd_comb / math.sqrt(n)
    t = (mean_norm / (sd_comb / math.sqrt(n))) if sd_comb > 1.0e-9 else None
    return {"n": n, "mean_x_mm": round(mx, 3), "mean_y_mm": round(my, 3),
            "mean_norm_mm": round(mean_norm, 3),
            "sd_x_mm": round(math.sqrt(vx), 3), "sd_y_mm": round(math.sqrt(vy), 3),
            "sd_comb_mm": round(sd_comb, 3), "bias_limit_mm": round(limit, 3),
            "bias_significant": bool(n >= ILC_MIN_SAMPLES and mean_norm > limit),
            "t": (round(t, 3) if t is not None else None)}


def _ilc_rolling(samples, window):
    out = []
    for idx in range(len(samples)):
        lo = max(0, idx - int(window) + 1)
        sub = samples[lo:idx + 1]
        n = len(sub)
        mx = sum(s["x"] for s in sub) / n
        my = sum(s["y"] for s in sub) / n
        out.append({"visit": samples[idx]["visit"], "round": samples[idx].get("round"),
                    "phase": samples[idx].get("phase"), "n_in_window": n,
                    "mean_x_mm": round(mx, 3), "mean_y_mm": round(my, 3),
                    "mean_norm_mm": round(math.hypot(mx, my), 3)})
    return out


def _ilc_bootstrap_diff_norm(base, target, iters, alpha, leg=None):
    nb, nt = len(base), len(target)
    if nb == 0 or nt == 0:
        return {"n_base": nb, "n_target": nt, "low": None, "high": None, "mean": None,
                "iters": int(iters)}
    rnd = random.Random((_ilc_leg_hash(leg) if leg is not None else 0) * 104729
                        + nb * 37 + nt * 131 + 7)
    vals = []
    for _ in range(int(iters)):
        sx = sy = 0.0
        for _k in range(nb):
            q = rnd.randrange(nb)
            sx += base[q][0]
            sy += base[q][1]
        mb = math.hypot(sx / nb, sy / nb)
        sx = sy = 0.0
        for _k in range(nt):
            q = rnd.randrange(nt)
            sx += target[q][0]
            sy += target[q][1]
        mt = math.hypot(sx / nt, sy / nt)
        vals.append(mt - mb)
    vals.sort()
    lo = vals[max(0, int((alpha / 2.0) * len(vals)))]
    hi = vals[min(len(vals) - 1, int((1.0 - alpha / 2.0) * len(vals)))]
    return {"n_base": nb, "n_target": nt, "low": round(lo, 3), "high": round(hi, 3),
            "mean": round(sum(vals) / len(vals), 3), "iters": int(iters)}


def _ilc_fw_leg(state, leg):
    if not isinstance(state, dict):
        return None
    ent = (state.get("legs") or {}).get(leg)
    if not isinstance(ent, dict):
        return None
    return {"n": ent.get("n"), "mean_x_mm": ent.get("mean_x_mm"),
            "mean_y_mm": ent.get("mean_y_mm"), "sd_mm": ent.get("sd_mm"),
            "cx_mm": ent.get("cx_mm"), "cy_mm": ent.get("cy_mm"),
            "enabled": ent.get("enabled")}


def _ilc_fw_c(ent):
    if not isinstance(ent, dict):
        return None
    cx, cy = _ilc_num(ent.get("cx_mm")), _ilc_num(ent.get("cy_mm"))
    if cx is None or cy is None:
        return None
    return (cx, cy)


def _ilc_fw_t(ent):
    if not isinstance(ent, dict):
        return None
    mx = _ilc_num(ent.get("mean_x_mm")) or 0.0
    my = _ilc_num(ent.get("mean_y_mm")) or 0.0
    sd = _ilc_num(ent.get("sd_mm"))
    n = _ilc_num(ent.get("n"))
    if not sd or not n or sd <= 1.0e-9:
        return None
    return round(math.hypot(mx, my) / (sd / math.sqrt(n)), 3)


def _ilc_expected_learn(leg, pre_stats):
    """期望启用腿：5->4（Lead 裁决）；其它 leg 按基线偏差显著性动态判。"""
    if leg == "5->4":
        return True
    if leg == "4->5":
        return False
    return bool((pre_stats or {}).get("bias_significant"))


def ilc_leg_analysis(rows, rolling_window=ILC_ROLLING_WINDOW,
                     boot_iters=ILC_BOOT_ITERS, alpha=ILC_BOOT_ALPHA):
    legs = sorted({r["leg"] for r in rows if r.get("leg")})
    out = {}
    for leg in legs:
        visits = [r for r in rows if r.get("leg") == leg]
        samples = [{"visit": r["i"], "round": r["round"], "phase": r["phase"],
                    "x": float(r["e_landing_x_mm"]), "y": float(r["e_landing_y_mm"]),
                    "abs": float(r["e_abs_mm"])}
                   for r in visits
                   if r.get("valid") and r.get("e_landing_x_mm") is not None]
        fw_timeline = []
        for r in visits:
            ent = _ilc_fw_leg(r.get("ilc_state"), leg)
            if ent is not None:
                fw_timeline.append({"visit": r["i"], "round": r["round"],
                                    "phase": r["phase"], **ent})
        enabled_first = None
        for ent in fw_timeline:
            if bool(ent.get("enabled")):
                enabled_first = ent
                break
        enabled_ever = enabled_first is not None
        fw_learn_end = None
        for ent in fw_timeline:
            if ent.get("phase") == "learn":
                fw_learn_end = ent
        fw_final = fw_timeline[-1] if fw_timeline else None
        enabled_first_visit = enabled_first["visit"] if enabled_first else None
        pre = [s for s in samples
               if enabled_first_visit is None or s["visit"] < enabled_first_visit]
        post = [s for s in samples
                if enabled_first_visit is not None and s["visit"] >= enabled_first_visit]
        learn_freeze = [s for s in samples if s["phase"] in ("learn", "freeze")]
        all_stats = _ilc_vec_stats([(s["x"], s["y"]) for s in samples])
        pre_stats = _ilc_vec_stats([(s["x"], s["y"]) for s in pre])
        post_stats = _ilc_vec_stats([(s["x"], s["y"]) for s in post])
        rolling = _ilc_rolling(samples, rolling_window)
        final_window = learn_freeze[-int(rolling_window):]
        final_stats = _ilc_vec_stats([(s["x"], s["y"]) for s in final_window])
        learn_ci = _ilc_bootstrap_diff_norm(
            [(s["x"], s["y"]) for s in pre],
            [(s["x"], s["y"]) for s in final_window],
            boot_iters, alpha, leg) if (len(pre) >= 2 and len(final_window) >= 2) else None
        freeze = [s for s in samples if s["phase"] == "freeze"]
        freeze_stats = _ilc_vec_stats([(s["x"], s["y"]) for s in freeze])
        # 振荡：启用后滚动均值不回升 >10mm；滚动均值符号翻转 <=1
        post_roll = [p for p in rolling if enabled_first_visit is not None
                     and p["visit"] >= enabled_first_visit]
        enable_roll = None
        for p in rolling:
            if p["visit"] == enabled_first_visit:
                enable_roll = p["mean_norm_mm"]
        rise = (max(p["mean_norm_mm"] for p in post_roll) - enable_roll
                if (post_roll and enable_roll is not None) else None)
        flips = 0
        for a, b in zip(post_roll, post_roll[1:]):
            if (abs(a["mean_x_mm"]) > ILC_OSC_DEADBAND_MM
                    and abs(b["mean_x_mm"]) > ILC_OSC_DEADBAND_MM
                    and a["mean_x_mm"] * b["mean_x_mm"] < 0):
                flips += 1
            if (abs(a["mean_y_mm"]) > ILC_OSC_DEADBAND_MM
                    and abs(b["mean_y_mm"]) > ILC_OSC_DEADBAND_MM
                    and a["mean_y_mm"] * b["mean_y_mm"] < 0):
                flips += 1
        # 冻结段 c 不变：冻结阶段首末 fw 状态
        freeze_fw = [ent for ent in fw_timeline if ent.get("phase") == "freeze"]
        freeze_c_first = _ilc_fw_c(freeze_fw[0]) if freeze_fw else None
        freeze_c_last = _ilc_fw_c(freeze_fw[-1]) if freeze_fw else None
        freeze_c_delta = (round(math.hypot(freeze_c_last[0] - freeze_c_first[0],
                                           freeze_c_last[1] - freeze_c_first[1]), 3)
                          if (freeze_c_first is not None and freeze_c_last is not None)
                          else None)
        expected_learn = _ilc_expected_learn(leg, pre_stats)
        out[leg] = {
            "leg": leg, "n_total": len(visits), "n_samples": len(samples),
            "n_learn_freeze_samples": len(learn_freeze),
            "expected_learn": expected_learn,
            "all": all_stats, "pre_enable": pre_stats, "post_enable": post_stats,
            "final": final_stats, "freeze": freeze_stats,
            "rolling": rolling, "fw_timeline": fw_timeline,
            "enabled_ever": bool(enabled_ever),
            "enabled_first_visit": enabled_first_visit,
            "enabled_first_round": (enabled_first["round"] if enabled_first else None),
            "fw_learn_end": fw_learn_end, "fw_final": fw_final,
            "fw_learn_t": _ilc_fw_t(fw_learn_end),
            "fw_learn_mean_norm_mm": (round(math.hypot(
                _ilc_num((fw_learn_end or {}).get("mean_x_mm")) or 0.0,
                _ilc_num((fw_learn_end or {}).get("mean_y_mm")) or 0.0), 3)
                if fw_learn_end else None),
            "learn_bootstrap": learn_ci,
            "enable_round_rolling_mean_mm": enable_roll,
            "post_roll_rise_mm": (round(rise, 3) if rise is not None else None),
            "rolling_sign_flips": flips,
            "freeze_c_first": freeze_c_first, "freeze_c_last": freeze_c_last,
            "freeze_c_delta_mm": freeze_c_delta,
            "median_abs_all_mm": _ilc_abs_stats([s["abs"] for s in samples]).get("median"),
            "median_abs_final_window_mm": _ilc_abs_stats(
                [s["abs"] for s in final_window]).get("median"),
        }
    return out


def ilc_stage_stats(rows, rolling_window=ILC_ROLLING_WINDOW):
    out = {"per_phase": {}, "per_phase_leg": {"rolling_window": int(rolling_window)},
           "note": "统计用 e_landing（物理落点偏差）；已剔除首腿；单次 |e| 仅参考"}
    for ph in ("baseline", "learn", "freeze", "repeat"):
        ph_rows = [r for r in rows if r["phase"] == ph]
        if not ph_rows:
            continue
        valid = [r for r in ph_rows if r.get("valid") and r.get("e_landing_x_mm") is not None]
        st = _ilc_vec_stats([(float(r["e_landing_x_mm"]), float(r["e_landing_y_mm"]))
                             for r in valid])
        st["e_abs"] = _ilc_abs_stats([r["e_abs_mm"] for r in valid])
        st["visits"] = len(ph_rows)
        st["excluded"] = sum(1 for r in ph_rows if r.get("excluded_sample"))
        out["per_phase"][ph] = st
        for leg in sorted({r["leg"] for r in ph_rows if r.get("leg")}):
            rr = [r for r in valid if r["leg"] == leg]
            out["per_phase_leg"]["%s|%s" % (ph, leg)] = _ilc_vec_stats(
                [(float(r["e_landing_x_mm"]), float(r["e_landing_y_mm"])) for r in rr])
    total = len(rows)
    ok16 = sum(1 for r in rows if r["align_code"] == 0 and r["align_result_present"])
    out["align_16"] = {"visits": total, "success": ok16,
                       "rate": (round(float(ok16) / total, 4) if total else None),
                       "criterion": "0x16 无失败（每次 code==0 且 0x3B 有结果）"}
    return out


def ilc_repeat_stats(rows):
    legs = sorted({r["leg"] for r in rows if r.get("leg")})
    out = {"per_leg": {}, "note": "不学习；同一上电/固件；会话内 std 反映随机滑移+重复性"}
    for leg in legs:
        visits = [r for r in rows if r.get("leg") == leg]
        valid = [r for r in visits if r.get("valid") and r.get("e_landing_x_mm") is not None]
        smp = [(float(r["e_landing_x_mm"]), float(r["e_landing_y_mm"])) for r in valid]
        st = _ilc_vec_stats(smp)
        ab = _ilc_abs_stats([r["e_abs_mm"] for r in valid])
        half = len(smp) // 2
        first = _ilc_vec_stats(smp[:half])
        second = _ilc_vec_stats(smp[half:])
        drift = None
        if first.get("mean_norm_mm") is not None and second.get("mean_norm_mm") is not None:
            drift = round(second["mean_norm_mm"] - first["mean_norm_mm"], 3)
        out["per_leg"][leg] = {"n": st.get("n"), "mean_x_mm": st.get("mean_x_mm"),
                               "mean_y_mm": st.get("mean_y_mm"),
                               "mean_norm_mm": st.get("mean_norm_mm"),
                               "sd_comb_mm": st.get("sd_comb_mm"),
                               "sd_x_mm": st.get("sd_x_mm"), "sd_y_mm": st.get("sd_y_mm"),
                               "median_abs_e_mm": ab.get("median"),
                               "max_abs_e_mm": ab.get("max"),
                               "first_half_mean_norm_mm": first.get("mean_norm_mm"),
                               "second_half_mean_norm_mm": second.get("mean_norm_mm"),
                               "drift_norm_mm": drift}
    return out


def ilc_state_consistency(rows, initial_state):
    have = isinstance(initial_state, dict)
    prev_state = initial_state
    legs = {}
    step_viol, outlier_viol, mismatch = [], [], []
    for row in rows:
        st = row.get("ilc_state")
        if isinstance(st, dict):
            have = True
        leg = row.get("leg")
        cur = _ilc_fw_leg(st, leg)
        pre = _ilc_fw_leg(prev_state, leg)
        ent = legs.setdefault(leg, {"n_seen": [], "max_abs_c_mm": 0.0,
                                    "max_step_mm": 0.0, "enabled_at_end": None})
        if cur is not None:
            ent["n_seen"].append(cur.get("n"))
            ent["enabled_at_end"] = cur.get("enabled")
            ccur = _ilc_fw_c(cur)
            cpre = _ilc_fw_c(pre)
            if ccur is not None:
                ent["max_abs_c_mm"] = round(max(ent["max_abs_c_mm"],
                                                math.hypot(ccur[0], ccur[1])), 3)
            if ccur is not None and cpre is not None:
                step = math.hypot(ccur[0] - cpre[0], ccur[1] - cpre[1])
                ent["max_step_mm"] = round(max(ent["max_step_mm"], step), 3)
                if step > ILC_STEP_LIMIT_MM + 0.5:
                    step_viol.append({"visit": row.get("i"), "leg": leg,
                                      "step_mm": round(step, 3)})
            if cur.get("enabled") and cur.get("mean_x_mm") is not None:
                mx = _ilc_num(cur.get("mean_x_mm")) or 0.0
                my = _ilc_num(cur.get("mean_y_mm")) or 0.0
                if ccur is not None:
                    d = abs(math.hypot(ccur[0], ccur[1]) - math.hypot(mx, my))
                    if d > ILC_STATE_MISMATCH_MM:
                        mismatch.append({"visit": row.get("i"), "leg": leg,
                                         "diff_mm": round(d, 3)})
            if (row.get("e_abs_mm") is not None
                    and row["e_abs_mm"] > ILC_LEARN_E_LIMIT_MM
                    and ccur is not None and cpre is not None):
                if math.hypot(ccur[0] - cpre[0], ccur[1] - cpre[1]) > 1.0:
                    outlier_viol.append({"visit": row.get("i"), "leg": leg,
                                         "e_abs_mm": row["e_abs_mm"]})
        if isinstance(st, dict):
            prev_state = st
    if not have:
        return {"available": False, "detail": "status 无 ilc.legs（固件未提供学习状态）"}
    over = [{"leg": k, "max_abs_c_mm": v["max_abs_c_mm"]}
            for k, v in legs.items() if v["max_abs_c_mm"] > ILC_TOTAL_LIMIT_MM + 0.5]
    return {"available": True, "legs": legs, "step_violations": step_viol,
            "outlier_violations": outlier_viol, "c_mean_mismatch": mismatch,
            "over_total_limit": over,
            "ok": not step_viol and not outlier_viol and not mismatch and not over,
            "limits": {"step_mm": ILC_STEP_LIMIT_MM, "total_mm": ILC_TOTAL_LIMIT_MM,
                       "learn_e_mm": ILC_LEARN_E_LIMIT_MM,
                       "c_mean_tol_mm": ILC_STATE_MISMATCH_MM}}
def ilc_checks(rows, visits_plan, support, phase_enforced, leg_analysis, stage_stats,
               state_consistency, protocol_info, ev=None):
    checks, warnings, violations = [], [], []
    for row in rows:
        i = row["i"]
        checks.append(check("kf.1", "visit%d.goto_tx" % i, bool(row["goto_tx_ok"]),
                            "POST /goto_station ok", {"http": row["goto_http"]}))
        checks.append(check("kf.1", "visit%d.reason" % i, row["reason"] == 0,
                            "arrived.reason", row["reason"]))
        checks.append(check("kf.1", "visit%d.goto_gate" % i, bool(row["goto_ok"]),
                            "到站门", {"goto_ok": row["goto_ok"]}))
        checks.append(check("kf.2", "visit%d.heading" % i, bool(row["heading_ok"]),
                            "arrived.heading vs 站名义<=%.1fdeg" % HEADING_TOL_DEG,
                            {"heading_deg": row["heading_deg"],
                             "expected": row["heading_nominal_deg"],
                             "delta": row["heading_delta_deg"]}))
        checks.append(check("kf.2", "visit%d.arm_observe" % i, bool(row["arm_ok"]),
                            "POST /arm_observe ok/回读 ±5mm", {"error": row.get("arm_error")}))
        checks.append(check("kf.2", "visit%d.align" % i, bool(row["align_ok"]),
                            "0x16 code==0 且 |df0|,|dr0|<=150mm",
                            {"code": row["align_code"], "df0_mm": row["df0_mm"],
                             "dr0_mm": row["dr0_mm"], "error": row.get("align_error")}))
        if row["align_code"] == 0:
            checks.append(check("kf.C1.1", "visit%d.reanchor" % i,
                                bool(row["reanchor_found"]),
                                "每 visit 重锚行 [M] 0x16 站点重锚（code=0 必须出现）",
                                {"found": row["reanchor_found"]}))
        hc_ok = bool(row.get("heading_measure_ok"))
        checks.append(check("ilc.11", "visit%d.heading_measure" % i, hc_ok,
                            "0x20 action=8 + 0x17 航向量测（[ST] e/h_true，不伪造）",
                            {"locate_ok": row.get("heading_locate_ok"),
                             "e_deg": row.get("heading_e_deg"),
                             "h_true_deg": row.get("h_true_deg"),
                             "error": row.get("heading_fail_reason")}))
        if hc_ok:
            checks.append(check("ilc.12", "visit%d.heading_correct" % i,
                                bool(row.get("heading_correct_ok")),
                                "0x06(h_true)→0x08 后 heading=名义±%.1f°" % HEADING_TOL_DEG,
                                {"e_deg": row.get("heading_e_deg"),
                                 "h_true_deg": row.get("h_true_deg"),
                                 "heading_after_deg": row.get("heading_after_deg"),
                                 "after_err_deg": row.get("heading_after_err_deg")}))
        else:
            checks.append(check("ilc.12", "visit%d.heading_correct" % i, None,
                                "0x17 未成功 ⇒ 不发 0x06/0x08（N/A）", "N/A"))
        if row.get("heading_invalid"):
            checks.append(check("ilc.13", "visit%d.heading_sanity" % i, False,
                                "声明前自检 |h_true−Map_h|<=%.0f°（超差判 heading_meas_invalid，"
                                "不发 0x06、中止 visit）" % HEADING_SANITY_MAX_DEG,
                                {"h_true_deg": row.get("h_true_deg"),
                                 "sanity_err_deg": row.get("heading_sanity_err_deg"),
                                 "map_heading_deg": row.get("heading_map_deg")}))
        elif row.get("heading_sanity_ok") is not None:
            checks.append(check("ilc.13", "visit%d.heading_sanity" % i,
                                bool(row.get("heading_sanity_ok")),
                                "声明前自检 |h_true−Map_h|<=%.0f°" % HEADING_SANITY_MAX_DEG,
                                {"sanity_err_deg": row.get("heading_sanity_err_deg")}))
    calls = support.get("calls") or []
    switch_ok = bool(calls) and all(c.get("applied") for c in calls)
    if not phase_enforced:
        checks.append(check("ilc.0", "ilc_phase_enforced", None,
                            "baseline→learn→freeze 阶段开关由固件执行",
                            {"supported": support.get("available")}))
        warnings.append("ilc_phase_not_enforced: 固件未提供 ILC 阶段开关/状态；本趟只做测量与报表，"
                        "统计类判据记 N/A（未静默通过）")
    else:
        checks.append(check("ilc.0", "ilc_phase_enforced", switch_ok,
                            "baseline→learn→freeze 阶段开关由固件执行",
                            {"supported": support.get("available"),
                             "source": support.get("source"),
                             "calls": [{"phase": c.get("phase"), "applied": c.get("applied"),
                                        "http": c.get("http"), "error": c.get("error")}
                                       for c in calls]}))
    got = [(r["i"], r.get("to_sid")) for r in rows]
    want = [(v["i"], v["target_sid"]) for v in visits_plan]
    checks.append(check("ilc.1", "ilc_sequence", got == want,
                        "planned visits/目标一致（不重试、不跳站）",
                        {"planned": len(want), "got": len(got)}))
    if got != want:
        warnings.append("ilc_sequence_mismatch: 计划 %d 次 visit、实到 %d 次" % (len(want), len(got)))
    a16 = stage_stats.get("align_16") or {}
    rate = a16.get("rate")
    checks.append(check("ilc.2", "ilc_16_success",
                        bool(rows) and isinstance(rate, (int, float)) and rate >= 1.0,
                        "0x16 成功率 100%（每次到站 code==0 且 0x3B 有结果）",
                        {"visits": a16.get("visits"), "success": a16.get("success"),
                         "rate": rate}))
    fw = ((ev or {}).get("firmware") or {})
    ident = bool(fw.get("identity_verified"))
    checks.append(check("ilc.3", "ilc_firmware_lock", True if ident else None,
                        "ILC 验收锁单一固件（/esp/state sha256 == 本地 bin）",
                        {"identity_verified": ident,
                         "local_sha256": fw.get("local_sha256"),
                         "device_sha256": fw.get("device_sha256")}))
    if not ident:
        warnings.append("ilc_firmware_identity_unavailable: 未验证设备固件与本地 bin 一致；"
                        "同一会话内必须锁定单一固件（记录 sha 供复核）")
    if False:
        for cid, nm, fld in (
                ("ilc.4", "ilc_learn_effect",
                 "5→4 滚动均值<=20mm(>=12样本)；4→5 未启用且不劣化"),
                ("ilc.5", "ilc_no_oscillation", "启用后滚动均值不回升>10mm、符号翻转<=1"),
                ("ilc.6", "ilc_freeze_c_unchanged", "冻结段 c 不变（首末差<=0.5mm）")):
            checks.append(check(cid, nm, None, fld + "（阶段未强制）",
                                {"phase_enforced": False}))
    else:
        if not phase_enforced:
            warnings.append("ilc_phase_observational: 固件未提供阶段开关/状态；"
                            "baseline/learn/freeze 按轮次窗口观测（前 2 轮=基线、末 2 轮=冻结），"
                            "统计判据直接由测量+[ILC]日志计算（不发停学命令）")
        learn_bad, learn_na, never_bad, never_na = [], [], [], []
        for leg, la in leg_analysis.items():
            exp = bool(la.get("expected_learn"))
            n_lf = la.get("n_learn_freeze_samples") or 0
            final = (la.get("final") or {}).get("mean_norm_mm")
            if exp:
                if n_lf < ILC_MIN_LEARN_FREEZE_SAMPLES:
                    learn_na.append({"leg": leg, "n": n_lf,
                                     "need": ILC_MIN_LEARN_FREEZE_SAMPLES})
                    continue
                bad = []
                post = la.get("post_enable") or {}
                if not la.get("enabled_ever"):
                    bad.append("not_enabled")
                if (post.get("n") or 0) < ILC_MIN_POST_ENABLE_SAMPLES:
                    bad.append("post_enable_samples_lt_min")
                elif (post.get("mean_norm_mm") or 0.0) > ILC_LEARN_ROLLING_LIMIT_MM:
                    bad.append("post_enable_mean_gt_limit")
                if la.get("fw_learn_t") is not None and la["fw_learn_t"] < ILC_T_STAT_MIN:
                    bad.append("fw_t_lt_min")
                if bad:
                    learn_bad.append({"leg": leg, "reasons": bad,
                                      "post_enable_n": post.get("n"),
                                      "post_enable_mean_mm": post.get("mean_norm_mm"),
                                      "post_enable_limit_mm": ILC_LEARN_ROLLING_LIMIT_MM,
                                      "post_enable_min_samples": ILC_MIN_POST_ENABLE_SAMPLES,
                                      "final_window_mm_trend": final,
                                      "n_learn_freeze": n_lf,
                                      "enabled_ever": la.get("enabled_ever"),
                                      "fw_learn_t": la.get("fw_learn_t")})
            else:
                if la.get("enabled_ever"):
                    never_bad.append({"leg": leg, "reason": "should_never_enable",
                                      "enabled_first_round": la.get("enabled_first_round")})
                    continue
                pre_mean = (la.get("pre_enable") or {}).get("mean_norm_mm")
                if final is None or pre_mean is None:
                    never_na.append({"leg": leg})
                elif final > pre_mean + ILC_NO_DEGRADE_MM:
                    never_bad.append({"leg": leg, "reason": "degraded",
                                      "final_rolling_mm": final,
                                      "pre_mean_mm": pre_mean,
                                      "tolerance_mm": ILC_NO_DEGRADE_MM})
        n_exp = sum(1 for la in leg_analysis.values() if la.get("expected_learn"))
        if learn_bad or never_bad:
            le_ok = False
        elif (learn_na and len(learn_na) == n_exp and not never_na):
            le_ok = None
        elif learn_na:
            le_ok = None
        else:
            le_ok = True
        checks.append(check("ilc.4", "ilc_learn_effect", le_ok,
                            "5→4 post-enable 全部有效样本均值<=%.0fmm 且 post-enable>=%d 样本、"
                            "learn+freeze>=%d 样本；4→5 未启用且不劣化(<=基线+%.0fmm)"
                            % (ILC_LEARN_ROLLING_LIMIT_MM, ILC_MIN_POST_ENABLE_SAMPLES,
                               ILC_MIN_LEARN_FREEZE_SAMPLES, ILC_NO_DEGRADE_MM),
                            {"learn_failed": learn_bad, "never_enable_failed": never_bad,
                             "insufficient": learn_na + never_na,
                             "per_leg": {k: {"expected_learn": v.get("expected_learn"),
                                             "enabled_ever": v.get("enabled_ever"),
                                             "enabled_first_round": v.get("enabled_first_round"),
                                             "n_learn_freeze_samples":
                                                 v.get("n_learn_freeze_samples"),
                                             "final_rolling_mm":
                                                 (v.get("final") or {}).get("mean_norm_mm"),
                                             "pre_enable_mean_mm":
                                                 (v.get("pre_enable") or {}).get("mean_norm_mm"),
                                             "fw_learn_t": v.get("fw_learn_t"),
                                             "post_enable_n":
                                                 (v.get("post_enable") or {}).get("n"),
                                             "post_enable_mean_mm":
                                                 (v.get("post_enable") or {}).get("mean_norm_mm")}
                                         for k, v in leg_analysis.items()}}))
        osc_bad, osc_na = [], []
        for leg, la in leg_analysis.items():
            flips = la.get("rolling_sign_flips")
            rise = la.get("post_roll_rise_mm")
            if flips is None:
                osc_na.append(leg)
                continue
            if flips > ILC_OSC_FLIPS_MAX:
                osc_bad.append({"leg": leg, "sign_flips": flips,
                                "max_allowed": ILC_OSC_FLIPS_MAX})
            if rise is not None and rise > ILC_OSC_RISE_MM:
                osc_bad.append({"leg": leg, "post_enable_rise_mm": rise,
                                "max_allowed_mm": ILC_OSC_RISE_MM})
        checks.append(check("ilc.5", "ilc_no_oscillation",
                            (False if osc_bad else (None if osc_na else True)),
                            "无振荡：符号翻转<=%d、启用后滚动均值不回升>%.0fmm"
                            % (ILC_OSC_FLIPS_MAX, ILC_OSC_RISE_MM),
                            {"failed": osc_bad, "insufficient": osc_na,
                             "per_leg": {k: {"sign_flips": v.get("rolling_sign_flips"),
                                             "post_enable_rise_mm": v.get("post_roll_rise_mm")}
                                         for k, v in leg_analysis.items()}}))
        fc_bad, fc_na = [], []
        any_freeze = any((la.get("freeze") or {}).get("n") for la in leg_analysis.values())
        for leg, la in leg_analysis.items():
            if not any_freeze:
                continue
            d = la.get("freeze_c_delta_mm")
            if d is None:
                fc_na.append(leg)
            elif d > ILC_FREEZE_C_DELTA_MM:
                fc_bad.append({"leg": leg, "freeze_c_delta_mm": d,
                               "max_allowed_mm": ILC_FREEZE_C_DELTA_MM,
                               "c_first": la.get("freeze_c_first"),
                               "c_last": la.get("freeze_c_last")})
        if not any_freeze:
            fc_ok = None
        elif fc_bad:
            fc_ok = False
        elif fc_na and len(fc_na) == len(leg_analysis):
            fc_ok = None
        else:
            fc_ok = True
        checks.append(check("ilc.6", "ilc_freeze_c_unchanged", fc_ok,
                            "冻结段 c 不变（冻结阶段首末 c 向量差<=%.1fmm）"
                            % ILC_FREEZE_C_DELTA_MM,
                            {"failed": fc_bad, "insufficient": fc_na,
                             "per_leg": {k: {"freeze_c_delta_mm": v.get("freeze_c_delta_mm")}
                                         for k, v in leg_analysis.items()}}))
    pinfo = protocol_info or {"hits": [], "legal_06": 0, "st_ok": 0, "st_fail": 0}
    n_meas = sum(1 for r in rows if r.get("heading_measure_ok"))
    legal_06 = pinfo.get("legal_06", 0)
    checks.append(check("ilc.7", "ilc_protocol_heading_06",
                        (not pinfo.get("hits")) if rows else None,
                        "期间 0x06 只能紧跟同站 0x17 成功（[ST] 佐证）；"
                        "其余 0x06/0x11/0x12 判协议无效",
                        {"invalid_hits": pinfo.get("hits") or [],
                         "legal_06": legal_06, "measured_visits": n_meas,
                         "st_ok": pinfo.get("st_ok"), "st_fail": pinfo.get("st_fail")}))
    if pinfo.get("hits"):
        warnings.append("ilc_protocol_invalid: 检测到非法 calibrate %d 条（0x06 无 0x17 佐证/"
                        "0x11/0x12）；本次 ILC 验收协议无效：%s"
                        % (len(pinfo["hits"]),
                           json.dumps(pinfo["hits"][:3], ensure_ascii=False)))
    n_meas_rows = sum(1 for r in rows if r.get("heading_measure_ok"))
    checks.append(check("ilc.7b", "ilc_06_sequence",
                        (legal_06 == n_meas_rows) if rows else None,
                        "每个 0x17 成功的 visit 应有且仅有一次合法 0x06（紧跟 h_true）",
                        {"legal_06": legal_06, "measured_visits": n_meas_rows,
                         "st_ok": pinfo.get("st_ok")}))
    if rows and legal_06 != n_meas_rows:
        warnings.append("ilc_06_sequence_incomplete: 合法 0x06=%d，0x17 成功 visit=%d"
                        % (legal_06, n_meas_rows))
    if state_consistency.get("available"):
        checks.append(check("ilc.8", "ilc_learning_state",
                            bool(state_consistency.get("ok")),
                            "学习状态：N 递增/c 与 mean 一致(|Δ|<=%.0fmm)/|Δc|<=30mm/|c|<=80mm/"
                            "|e|>200mm 不学习" % ILC_STATE_MISMATCH_MM, state_consistency))
    else:
        checks.append(check("ilc.8", "ilc_learning_state", None,
                            "学习状态（固件未提供 ilc.legs）", "N/A"))
        warnings.append("ilc_state_unavailable: /status 无 ilc.legs；N/mean/sd/c 由工具测量统计给出"
                        "（不核验固件内部状态）")
    outliers = [r for r in rows if r.get("outlier_e200")]
    if outliers:
        warnings.append("ilc_outlier_samples: %d 站 |e|>%.0fmm（固件应不学习只冻结；只记录）"
                        % (len(outliers), ILC_LEARN_E_LIMIT_MM))
    checks.append(check("ilc.9", "ilc_single_abs_e_record_only", None,
                        "单次 |e| 统计（只记录，不作通过条件）",
                        {"n": len([r for r in rows if r.get("e_abs_mm") is not None]),
                         "median_mm": _ilc_abs_stats([r["e_abs_mm"] for r in rows
                                                      if r.get("e_abs_mm") is not None]).get("median")}))
    if True:
        exp_never = ILC_EXPECT_NEVER_ENABLE_LEG
        exp_learn = None
        for _leg, _la in leg_analysis.items():
            if _la.get("expected_learn"):
                exp_learn = _leg
                break
        timing_bad = []
        if exp_never in leg_analysis and leg_analysis[exp_never].get("enabled_ever"):
            timing_bad.append({"leg": exp_never, "reason": "expected_never_enable"})
        if exp_learn and not (leg_analysis.get(exp_learn) or {}).get("enabled_ever"):
            timing_bad.append({"leg": exp_learn, "reason": "expected_enable_missing"})
        elif (exp_learn and (leg_analysis.get(exp_learn) or {}).get("enabled_first_round")
              != ILC_EXPECT_ENABLE_ROUND):
            warnings.append("ilc_enable_round_unexpected: %s 首启轮=%s 期望=%d"
                            % (exp_learn,
                               (leg_analysis.get(exp_learn) or {}).get("enabled_first_round"),
                               ILC_EXPECT_ENABLE_ROUND))
        checks.append(check("ilc.10", "ilc_expected_timing", not timing_bad,
                            "验收期望：%s 全程未启用、期望学习腿启用（期望首启轮=%d）"
                            % (exp_never, ILC_EXPECT_ENABLE_ROUND),
                            {"failed": timing_bad, "expected_never": exp_never,
                             "expected_learn": exp_learn,
                             "per_leg": {k: {"enabled_ever": v.get("enabled_ever"),
                                             "enabled_first_round":
                                                 v.get("enabled_first_round")}
                                         for k, v in leg_analysis.items()}}))
    violations = [c for c in checks if c["pass"] is False]
    return checks, warnings, violations



def _ilc_event_sig(v):
    if not isinstance(v, dict):
        return None
    return (v.get("at"), v.get("reason"), v.get("result"), v.get("dpsi_cdeg"),
            v.get("valid"), v.get("action"), v.get("x"), v.get("y"), v.get("yaw_deg"))


def _ilc_get_status(client):
    try:
        r = client.get("/status", timeout=STATUS_TIMEOUT_S)
    except ExecError:
        return {}
    return r.get("json") or {}


def _ilc_wait_event(client, key, before, timeout):
    """等待 /status.<key> 的新事件（按 at/内容签名变化）；返回 (value, dt)。"""
    t0 = time.time()
    before_sig = _ilc_event_sig(before)
    while True:
        st = _ilc_get_status(client)
        val = st.get(key)
        if val is not None and _ilc_event_sig(val) != before_sig:
            return val, time.time() - t0
        if time.time() - t0 >= timeout:
            return None, time.time() - t0
        time.sleep(0.05)


def _ilc_parse_st_line(text):
    """解析固件 [ST] 行：psi/ref/e/h_true/target。返回 dict 或 None。"""
    m = re.search(r"\[ST\]\s*psi=(-?[\d.]+)\s+ref=(-?[\d.]+)\s+e=(-?[\d.]+)"
                  r"\s+h_true=(-?[\d.]+)\s+target=(-?[\d.]+)", text or "")
    if not m:
        return None
    return {"psi_deg": float(m.group(1)), "ref_deg": float(m.group(2)),
            "e_deg": float(m.group(3)), "h_true_deg": float(m.group(4)),
            "target_deg": float(m.group(5)), "line": (text or "")[:240]}


def _ilc_read_last_st_line(client, max_age_s=10.0):
    """读 rawlog 里最近一条 [ST]/[ST!] 行（0x17 结果的真值证据；不伪造）。"""
    try:
        _, raw = read_rawlog(client)
    except Exception:
        return None
    lines = raw.get("lines") or []
    # age_s 小 = 新：按 age 升序取最新一条 [ST]（勿倒序，否则会读到上一站的旧行）
    order = sorted(range(len(lines)), key=lambda i: lines[i].get("age_s", 1e9))
    for idx in order:
        text = lines[idx].get("text") or ""
        age = lines[idx].get("age_s")
        if isinstance(age, (int, float)) and age > max_age_s:
            continue
        if "[ST]" in text:
            parsed = _ilc_parse_st_line(text)
            if parsed:
                return parsed
        if "[ST!]" in text:
            return {"fail": True, "line": text[:240]}
    return None


def ilc_locate_rings(client, timeout):
    """0x20 MANIP_ACTION action=8（LOCATE_RINGS）：一次扫描交付三环位姿；等 0x29 结果。"""
    out = {"ok": False, "http": None, "action": 8, "error": None, "dt_s": None,
           "result": None}
    st = _ilc_get_status(client)
    before = st.get("action_result")
    try:
        r = client.post("/locate_start", {"ring_no": 0, "action": 8},
                        timeout=STATUS_TIMEOUT_S)
    except ExecError as exc:
        out["error"] = "http: %r" % (exc,)
        return out
    out["http"] = r["status"]
    js = r.get("json") or {}
    if r["status"] != 200 or not (js.get("ok") is True or js.get("acked") is True):
        out["error"] = (js.get("error") or ("http_%s" % r["status"]))[:160]
        return out
    ev, dt = _ilc_wait_event(client, "action_result", before, timeout)
    out["dt_s"] = round(dt, 3)
    out["result"] = ev
    out["ok"] = bool(isinstance(ev, dict) and ev.get("action") == 8
                     and ev.get("result") == 0)
    if not out["ok"]:
        out["error"] = "0x29 action=8 结果=%r（期望 0）" % (
            None if not isinstance(ev, dict) else ev.get("result"))
    return out


def ilc_heading_measure(client, sid, timeout):
    """0x17 STATION_HEADING：target=站点名义航向，读 [ST] e/h_true（纯量测，不动车）。"""
    nominal = float(bparams.STATION_ARRIVAL_HEADING_DEG[int(sid)])
    out = {"ok": False, "target_deg": nominal, "http": None, "error": None,
           "e_deg": None, "h_true_deg": None, "st_line": None, "st_fail_line": None,
           "turnmeas": None, "arrived": None, "wait_dt_s": None}
    st = _ilc_get_status(client)
    tm_before = st.get("turnmeas")
    arr_before = st.get("last_arrived")
    t0 = time.time()
    try:
        r = client.post("/station_heading", {"heading_deg": nominal},
                        timeout=STATUS_TIMEOUT_S)
    except ExecError as exc:
        out["error"] = "http: %r" % (exc,)
        return out
    out["http"] = r["status"]
    js = r.get("json") or {}
    if r["status"] != 200 or not (js.get("ok") is True or js.get("acked") is True):
        out["error"] = (js.get("error") or ("http_%s" % r["status"]))[:160]
        return out
    arr, dt = _ilc_wait_event(client, "last_arrived", arr_before,
                              min(timeout, HEADING_MEAS_ARRIVED_TIMEOUT_S))
    out["arrived"] = arr
    tm, tm_dt = _ilc_wait_event(client, "turnmeas", tm_before, timeout)
    out["turnmeas"] = tm
    out["wait_dt_s"] = round(time.time() - t0, 3)
    if isinstance(tm, dict):
        out["e_deg"] = tm.get("dpsi_deg")
    if isinstance(arr, dict) and arr.get("reason") != 0:
        out["error"] = "0x17 ARRIVED reason=%r（未量测）" % arr.get("reason")
    st_line = _ilc_read_last_st_line(client, max_age_s=max(5.0, out["wait_dt_s"] + 2.0))
    if isinstance(st_line, dict) and st_line.get("fail"):
        out["st_fail_line"] = st_line.get("line")
        out["error"] = out["error"] or "0x17 [ST!] 量测失败"
    elif isinstance(st_line, dict):
        out["st_line"] = st_line.get("line")
        out["e_deg"] = st_line.get("e_deg")
        out["h_true_deg"] = st_line.get("h_true_deg")
    else:
        out["error"] = out["error"] or "0x17 无 [ST] 行（不伪造航向）"
    tm_valid = bool(isinstance(tm, dict) and (tm.get("valid") is True
                                              or tm.get("flags", 0) & 1))
    out["ok"] = bool(isinstance(arr, dict) and arr.get("reason") == 0
                     and out["e_deg"] is not None and out["h_true_deg"] is not None
                     and (tm_valid or out["st_line"] is not None))
    # ── 声明前自检（Lead 2026-10-27 必加）：ref_psi 只在粗加工 target=0 标定过，
    # 跨站/三环端点识别反 180° 时环心距/共线门拦不住 ⇒ 比较 h_true 与当前 Map 航向。
    # >30° 判 heading_meas_invalid：不发 0x06、不做航向重锚，如实记录并中止该 visit。
    # 正常累积漂移 <15°，30° 只挡"量测明显不可信"，不是看门狗/配额。
    if out["ok"]:
        st_map = _ilc_get_status(client)
        map_h = _ilc_num(st_map.get("heading_deg"))
        out["map_heading_deg"] = map_h
        if map_h is None:
            out["ok"] = False
            out["error"] = "声明前自检：/status.heading_deg 缺失"
        else:
            san = norm180(float(out["h_true_deg"]) - float(map_h))
            out["sanity_err_deg"] = round(san, 3)
            out["sanity_ok"] = bool(abs(san) <= HEADING_SANITY_MAX_DEG)
            if not out["sanity_ok"]:
                out["invalid"] = True
                out["ok"] = False
                out["error"] = ("heading_meas_invalid: |h_true−Map_h|=%.2f° > %.0f°"
                                "（0x17 量测不可信；不发 0x06/不重锚，中止本次 visit）"
                                % (san, HEADING_SANITY_MAX_DEG))
    return out


def ilc_heading_correct(client, sid, h_true_deg, timeout):
    """0x06(当前 Map x,y,h_true) → 0x08 TURN_TO(名义航向) → 读矫正后 heading。

    只在 0x17 成功后才调用；h_true 来自 [ST] 行（绝不伪造）。
    """
    nominal = float(bparams.STATION_ARRIVAL_HEADING_DEG[int(sid)])
    out = {"ok": False, "calibrate_ok": False, "turn_ok": False,
           "h_true_deg": h_true_deg, "target_deg": nominal,
           "calibrate_http": None, "turn_http": None,
           "heading_after_deg": None, "heading_after_err_deg": None,
           "heading_after_ok": False, "error": None, "turn_dt_s": None}
    st = _ilc_get_status(client)
    x, y = _ilc_num(st.get("x")), _ilc_num(st.get("y"))
    if x is None or y is None:
        out["error"] = "0x06 前置：/status 位姿缺失"
        return out
    try:
        r = client.post("/calibrate", {"x": int(round(x)), "y": int(round(y)),
                                       "heading_deg": float(h_true_deg)},
                        timeout=STATUS_TIMEOUT_S)
    except ExecError as exc:
        out["error"] = "0x06 http: %r" % (exc,)
        return out
    out["calibrate_http"] = r["status"]
    js = r.get("json") or {}
    out["calibrate_ok"] = bool(r["status"] == 200
                               and (js.get("ok") is True or js.get("acked") is True))
    if not out["calibrate_ok"]:
        out["error"] = "0x06 失败（%s）" % ((js.get("error") or r["status"]),)
        return out
    arr_before = _ilc_get_status(client).get("last_arrived")
    t0 = time.time()
    try:
        r = client.post("/turn", {"heading_deg": nominal}, timeout=STATUS_TIMEOUT_S)
    except ExecError as exc:
        out["error"] = "0x08 http: %r" % (exc,)
        return out
    out["turn_http"] = r["status"]
    js = r.get("json") or {}
    if r["status"] != 200 or not (js.get("ok") is True or js.get("acked") is True):
        out["error"] = "0x08 失败（%s）" % ((js.get("error") or r["status"]),)
        return out
    arr, dt = _ilc_wait_event(client, "last_arrived", arr_before, timeout)
    out["turn_dt_s"] = round(dt, 3)
    out["turn_ok"] = bool(isinstance(arr, dict) and arr.get("reason") == 1)
    if not out["turn_ok"]:
        out["error"] = "0x08 未完成（ARRIVED reason=%r）" % (
            None if not isinstance(arr, dict) else arr.get("reason"))
        return out
    st2 = _ilc_get_status(client)
    h_after = _ilc_num(st2.get("heading_deg"))
    out["heading_after_deg"] = h_after
    if h_after is None:
        out["error"] = "0x08 后 /status.heading_deg 缺失"
        return out
    err = norm180(h_after - nominal)
    out["heading_after_err_deg"] = round(err, 3)
    out["heading_after_ok"] = bool(abs(err) <= HEADING_TOL_DEG)
    if not out["heading_after_ok"]:
        out["error"] = "矫正后 heading 偏差 %.2f° > %.1f°" % (err, HEADING_TOL_DEG)
    out["ok"] = bool(out["heading_after_ok"])
    return out


def _ilc_execute_visits(client, visits_plan, support, phase_enforced, speed,
                        station_timeout, align_timeout):
    visits, warnings = [], []
    active_phase = None
    for pv in visits_plan:
        i, sid = pv["i"], pv["target_sid"]
        name = bprotocol.GOTO_STATIONS[sid]
        rec = {"i": i, "station_id": sid, "name": name, "round": pv["round"],
               "phase": pv["phase"], "leg": pv["leg"], "from_sid": pv["from_sid"],
               "leg_in_round": pv["leg_in_round"]}
        if pv["phase"] != active_phase:
            if support.get("available") is not True:
                # 固件无 /status.ilc（无阶段开关）：不发未定义协议；相位按轮次窗口观测
                if phase_enforced:
                    phase_enforced = False
                    warnings.append("ilc_phase_not_enforced: 固件未提供 ILC 阶段状态/开关；"
                                    "不发 /ilc_control，baseline/learn/freeze 按轮次窗口观测")
                active_phase = pv["phase"]
            else:
                sw = ilc_switch_try(client, pv["phase"], support)
                sw["visit"] = i
                support["calls"].append(sw)
                if sw.get("applied"):
                    active_phase = pv["phase"]
                elif phase_enforced:
                    phase_enforced = False
                    warnings.append("ilc_phase_switch_failed: 阶段 %s 未生效（%s）；"
                                    "本趟降级为纯测量，统计类判据记 N/A"
                                    % (pv["phase"], sw.get("error")))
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
        route = read_goto_route(client, sid)
        rec["goto"]["route"] = route.get("route")
        rec["goto"]["legs"] = route.get("legs") or []
        rec["goto"]["rawlog_line"] = route.get("route_line")
        rec["goto"]["rawlog_error_line"] = read_goto_error_line(client, sid) if not goto_ok else None
        if not goto_ok and "in_zone=0" in (rec["goto"]["rawlog_error_line"] or ""):
            _raise_with_visits(ExecError(
                "vehicle_off_station",
                "0x1A 规划拒绝（起点不在站点声明区 in_zone=0）：%s；"
                "车辆需人工复位到站点后重新采集（已保留已跑 visits）"
                % (rec["goto"]["rawlog_error_line"] or "")[:160]), visits, rec)
        if not goto_ok:
            rec["align"] = {"skipped": True, "reason": "goto_not_ok_no_align"}
            rec["heading_calib"] = {"ok": False, "measure_ok": False,
                                    "error": "goto_not_ok（未执行航向量测）"}
            warnings.append("visit%d(%s): goto 未成功；按到站门不发 0x16，继续本轮" % (i, name))
            rec["ilc_state"] = ilc_read_state(client)
            rec["ilc_lines"] = ilc_read_lines(client)
            rec["rawlog_matched"] = read_rawlog_window(client, visit_t0)
            rec["reanchor"] = build_reanchor_record(rec.get("align") or {},
                                                    rec["rawlog_matched"], sid)
            if (rec.get("ilc_state") or {}).get("state") is None:
                rec["ilc_state"] = {"source": "rawlog[ILC]",
                                    "state": ilc_state_from_log_lines(rec["rawlog_matched"])}
            visits.append(rec)
            continue
        # ── 每站航向量测+矫正（按 Lead：0x20 action=8 → 0x17 → 0x06(h_true) → 0x08 → 0x16）──
        # 与桥 routine.py 既有站点序列同语义（ROUND_TRIP :85 的 LOCATE→STOW→HEADING→
        # ARM→ALIGN→CALIB；_heading_correct :518-545 的 0x17→turnmeas→_calib(x,y,h_true)
        # →_turn_to）。此处经 HTTP 端点复用同一协议序列与 turnmeas/h_true 口径，不另立
        # 符号；仅补验收侧 30° 量测合理性自检与报表字段。
        hc = {"target_deg": float(bparams.STATION_ARRIVAL_HEADING_DEG[sid]),
              "ok": False, "measure_ok": False}
        rec["heading_calib"] = hc
        loc = ilc_locate_rings(client, HEADING_LOCATE_TIMEOUT_S)
        hc["locate"] = loc
        if not loc.get("ok"):
            hc["error"] = "0x20 action=8 定位失败：%s" % loc.get("error")
            warnings.append("visit%d(%s): 0x20 action=8 失败（%s）；跳过 0x17/0x06/0x08，"
                            "不发 0x06、不伪造航向" % (i, name, loc.get("error")))
        else:
            meas = ilc_heading_measure(client, sid, HEADING_MEAS_TIMEOUT_S)
            hc["measure"] = meas
            hc.update({"measure_ok": bool(meas.get("ok")),
                       "e_deg": meas.get("e_deg"),
                       "h_true_deg": meas.get("h_true_deg"),
                       "st_line": meas.get("st_line"),
                       "st_fail_line": meas.get("st_fail_line"),
                       "measure_wait_s": meas.get("wait_dt_s")})
            if not meas.get("ok"):
                hc["error"] = "0x17 航向量测失败：%s" % meas.get("error")
                hc["invalid"] = bool(meas.get("invalid"))
                hc["sanity_err_deg"] = meas.get("sanity_err_deg")
                hc["map_heading_deg"] = meas.get("map_heading_deg")
                if hc["invalid"]:
                    warnings.append("visit%d(%s): heading_meas_invalid（%s）；"
                                    "不发 0x06、不做航向重锚，中止本次 visit（不伪造航向）"
                                    % (i, name, meas.get("error")))
                    rec["align"] = {"skipped": True,
                                    "reason": "heading_meas_invalid_abort_visit"}
                    rec["ilc_state"] = ilc_read_state(client)
                    rec["ilc_lines"] = ilc_read_lines(client)
                    rec["rawlog_matched"] = read_rawlog_window(client, visit_t0)
                    rec["reanchor"] = build_reanchor_record(rec.get("align") or {},
                                                            rec["rawlog_matched"], sid)
                    if (rec.get("ilc_state") or {}).get("state") is None:
                        rec["ilc_state"] = {"source": "rawlog[ILC]",
                                            "state": ilc_state_from_log_lines(
                                                rec["rawlog_matched"])}
                    visits.append(rec)
                    continue
                warnings.append("visit%d(%s): 0x17 失败（%s）；跳过 0x06/0x08，"
                                "继续 0x16（不伪造航向）" % (i, name, meas.get("error")))
            else:
                corr = ilc_heading_correct(client, sid, hc["h_true_deg"],
                                           HEADING_TURN_TIMEOUT_S)
                hc["correct"] = corr
                hc.update({"calibrate_ok": bool(corr.get("calibrate_ok")),
                           "turn_ok": bool(corr.get("turn_ok")),
                           "heading_after_deg": corr.get("heading_after_deg"),
                           "heading_after_err_deg": corr.get("heading_after_err_deg"),
                           "heading_after_ok": bool(corr.get("heading_after_ok")),
                           "ok": bool(corr.get("ok"))})
                if not hc["ok"]:
                    hc["error"] = "航向矫正失败：%s" % corr.get("error")
                    warnings.append("visit%d(%s): 航向矫正失败（%s）；继续 0x16（如实记录）"
                                    % (i, name, corr.get("error")))
                else:
                    hc["error"] = None
        if not hc.get("measure_ok"):
            hc["ok"] = False
        try:
            obs = arm_observe(client)
        except ExecError as exc:
            _raise_with_visits(exc, visits, rec)
        rec["align"] = {"arm_observe": obs}
        if not obs.get("ok"):
            rec["align"]["skipped"] = True
            rec["align"]["reason"] = "arm_observe_failed"
            warnings.append("visit%d(%s): arm_observe 失败；不发 0x16，继续本轮" % (i, name))
            rec["ilc_state"] = ilc_read_state(client)
            rec["ilc_lines"] = ilc_read_lines(client)
            rec["rawlog_matched"] = read_rawlog_window(client, visit_t0)
            rec["reanchor"] = build_reanchor_record(rec.get("align") or {},
                                                    rec["rawlog_matched"], sid)
            if (rec.get("ilc_state") or {}).get("state") is None:
                rec["ilc_state"] = {"source": "rawlog[ILC]",
                                    "state": ilc_state_from_log_lines(rec["rawlog_matched"])}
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
            warnings.append("visit%d(%s): 0x16 无新 0x3B（超时）；继续本轮" % (i, name))
        else:
            rec["align"]["post_residual_mm"] = read_align_post_mm(
                client, sa.get("du_px"), sa.get("dv_px"))
            map_after = map_snapshot(client)
            rec["align"]["map"] = {"before": map_before, "after": map_after,
                                   "delta": map_delta(map_before, map_after)}
            if sa.get("code") == 0:
                rec["align"]["reanchor"] = read_reanchor(client, sid)
                if rec["align"]["reanchor"] is None:
                    warnings.append("visit%d(%s): 0x16 code=0 但未找到 [M] 0x16 站点重锚 行"
                                    "（固件版本/日志丢失；只记 warning）" % (i, name))
        rec["ilc_state"] = ilc_read_state(client)
        rec["ilc_lines"] = ilc_read_lines(client)
        rec["rawlog_matched"] = read_rawlog_window(client, visit_t0)
        rec["reanchor"] = build_reanchor_record(rec.get("align") or {},
                                                rec["rawlog_matched"], sid)
        if (rec.get("ilc_state") or {}).get("state") is None:
            rec["ilc_state"] = {"source": "rawlog[ILC]",
                                "state": ilc_state_from_log_lines(rec["rawlog_matched"])}
        visits.append(rec)
    return visits, warnings, phase_enforced, support


def run_ilc_loop(client, ev, pair, baseline_rounds, learn_rounds, freeze_rounds,
                 speed, station_timeout, align_timeout, start_sid=None,
                 rolling_window=ILC_ROLLING_WINDOW, boot_iters=ILC_BOOT_ITERS,
                 alpha=ILC_BOOT_ALPHA, skip_first_leg=ILC_SKIP_FIRST_LEG):
    if start_sid is None:
        start_sid = ilc_detect_start_sid(client)
    visits_plan, rounds_plan, plan_warn = ilc_build_plan(
        pair, start_sid, baseline_rounds, learn_rounds, freeze_rounds)
    t_all = time.time()
    probe = ilc_read_state(client)
    support = {"available": (True if probe.get("state") is not None else None),
               "source": probe.get("source"), "state": probe.get("state"),
               "calls": [], "errors": []}
    initial_state = probe.get("state")
    phase_enforced = True
    visits, loop_warn, phase_enforced, support = _ilc_execute_visits(
        client, visits_plan, support, phase_enforced, speed, station_timeout, align_timeout)
    elapsed = time.time() - t_all
    rows = [ilc_visit_row(v, skip_first_leg) for v in visits]
    protocol_info = ilc_scan_protocol(rows)
    protocol_hits = protocol_info["hits"]
    leg_analysis = ilc_leg_analysis(rows, rolling_window, boot_iters, alpha)
    stage_stats = ilc_stage_stats(rows, rolling_window)
    state_consistency = ilc_state_consistency(rows, initial_state)
    checks, extra_warn, violations = ilc_checks(
        rows, visits_plan, support, phase_enforced, leg_analysis, stage_stats,
        state_consistency, protocol_info, ev)
    warnings = list(plan_warn) + list(loop_warn) + list(extra_warn)
    if int(baseline_rounds) + int(learn_rounds) + int(freeze_rounds) == 12:
        warnings.append("ilc_quick_12r: 12 轮仅作定性快检（统计验收建议 14 轮；"
                        "抽样说明：12 轮下统计漏检约 4~8%）")
    ok = all(c["pass"] is not False for c in checks)
    meta = {
        "schema": ILC_SCHEMA, "mode": "ilc", "speed": speed,
        "plan": {"pair": [int(pair[0]), int(pair[1])], "start_sid": int(start_sid),
                 "baseline_rounds": int(baseline_rounds),
                 "learn_rounds": int(learn_rounds), "freeze_rounds": int(freeze_rounds),
                 "total_rounds": int(baseline_rounds) + int(learn_rounds) + int(freeze_rounds),
                 "visits": visits_plan, "rounds": rounds_plan},
        "switch": {"available": support.get("available"), "source": support.get("source"),
                   "errors": support.get("errors"),
                   "calls": [{"phase": c.get("phase"), "op": c.get("op"),
                              "attempted": c.get("attempted"), "applied": c.get("applied"),
                              "http": c.get("http"), "error": c.get("error"),
                              "visit": c.get("visit")} for c in support.get("calls")]},
        "phase_enforced": bool(phase_enforced),
        "rows": rows, "leg_analysis": leg_analysis, "stage_stats": stage_stats,
        "state_consistency": state_consistency, "protocol_hits": protocol_hits,
        "protocol_info": protocol_info,
        "stats_config": {"rolling_window": int(rolling_window),
                         "boot_iters": int(boot_iters), "alpha": float(alpha),
                         "bias_sigmas": ILC_BIAS_SIGMAS,
                         "t_stat_min": ILC_T_STAT_MIN,
                         "learn_rolling_limit_mm": ILC_LEARN_ROLLING_LIMIT_MM,
                         "min_learn_freeze_samples": ILC_MIN_LEARN_FREEZE_SAMPLES,
                         "no_degrade_mm": ILC_NO_DEGRADE_MM,
                         "osc_rise_mm": ILC_OSC_RISE_MM,
                         "osc_flips_max": ILC_OSC_FLIPS_MAX,
                         "freeze_c_delta_mm": ILC_FREEZE_C_DELTA_MM,
                         "skip_first_leg": int(skip_first_leg)},
        "initial_state": initial_state,
        "e_convention": "e_landing=-Rot(h)(df0,dr0)（验收）; c_comp=+Rot(h)(df0,dr0)=-e_landing（固件）",
        "limits": {"learn_e_mm": ILC_LEARN_E_LIMIT_MM,
                   "step_mm": ILC_STEP_LIMIT_MM, "total_mm": ILC_TOTAL_LIMIT_MM,
                   "single_abs_e_reference_mm": ILC_FREEZE_E_LIMIT_MM},
        "aborted": False, "elapsed_s": round(elapsed, 3),
    }
    return ok, checks, warnings, violations, elapsed, visits, meta


def run_ilc_repeat(client, ev, pair, rounds, speed, station_timeout, align_timeout,
                   start_sid=None, rolling_window=ILC_ROLLING_WINDOW,
                   skip_first_leg=ILC_SKIP_FIRST_LEG):
    if start_sid is None:
        start_sid = ilc_detect_start_sid(client)
    visits_plan, rounds_plan, plan_warn = ilc_build_plan(
        pair, start_sid, 0, int(rounds), 0, repeat_mode=True)
    t_all = time.time()
    probe = ilc_read_state(client)
    support = {"available": (True if probe.get("state") is not None else None),
               "source": probe.get("source"), "state": probe.get("state"),
               "calls": [], "errors": []}
    phase_enforced = True
    visits, loop_warn, phase_enforced, support = _ilc_execute_visits(
        client, visits_plan, support, phase_enforced, speed, station_timeout, align_timeout)
    elapsed = time.time() - t_all
    rows = [ilc_visit_row(v, skip_first_leg) for v in visits]
    stage = ilc_stage_stats(rows, rolling_window)
    repeat = ilc_repeat_stats(rows)
    learning_disabled = None
    if support.get("available"):
        last = None
        for r in reversed(rows):
            last = r.get("ilc_state")
            if isinstance(last, dict):
                break
        if isinstance(last, dict):
            learning_disabled = bool(int(last.get("mode", -1)) == 0)
            for v in (last.get("legs") or {}).values():
                if isinstance(v, dict) and bool(v.get("enabled")):
                    learning_disabled = False
    warnings = list(plan_warn) + list(loop_warn)
    checks = []
    for row in rows:
        i = row["i"]
        checks.append(check("kf.1", "visit%d.goto_tx" % i, bool(row["goto_tx_ok"]),
                            "POST /goto_station ok", {"http": row["goto_http"]}))
        checks.append(check("kf.1", "visit%d.reason" % i, row["reason"] == 0,
                            "arrived.reason", row["reason"]))
        checks.append(check("kf.2", "visit%d.align" % i, bool(row["align_ok"]),
                            "0x16 code==0 且 |df0|,|dr0|<=150mm", {"code": row["align_code"]}))
    a16 = stage.get("align_16") or {}
    checks.append(check("ilc.2", "ilc_16_success", bool(a16.get("rate") == 1.0),
                        "0x16 成功率 100%", a16))
    checks.append(check("ilc.1", "ilc_sequence", len(rows) == len(visits_plan),
                        "planned visits 全部执行",
                        {"planned": len(visits_plan), "got": len(rows)}))
    checks.append(check("ilc.repeat.1", "ilc_repeat_learning_disabled",
                        True if learning_disabled else None,
                        "重复性测量要求不学习（/status.ilc mode=0 且无 enabled）",
                        {"learning_disabled": learning_disabled,
                         "switch_available": support.get("available")}))
    if learning_disabled is False:
        warnings.append("ilc_repeat_learning_active: 固件 ILC 学习未关闭；std 可能被学习污染")
    if support.get("available") is False:
        warnings.append("ilc_repeat_off_unavailable: 固件未提供阶段开关；无法确认学习关闭，"
                        "std 解释需谨慎")
    violations = [c for c in checks if c["pass"] is False]
    ok = all(c["pass"] is not False for c in checks)
    meta = {"schema": ILC_SCHEMA, "mode": "repeat", "speed": speed,
            "plan": {"pair": [int(pair[0]), int(pair[1])], "start_sid": int(start_sid),
                     "rounds": int(rounds), "visits": visits_plan, "rounds_plan": rounds_plan},
            "switch": {"available": support.get("available"),
                       "source": support.get("source"),
                       "calls": [{"phase": c.get("phase"), "op": c.get("op"),
                                  "applied": c.get("applied"), "http": c.get("http"),
                                  "error": c.get("error")} for c in support.get("calls")]},
            "phase_enforced": bool(phase_enforced),
            "rows": rows, "stage_stats": stage, "repeat_stats": repeat,
            "stats_config": {"rolling_window": int(rolling_window),
                             "skip_first_leg": int(skip_first_leg)},
            "e_convention": "e_landing=-Rot(h)(df0,dr0)（物理落点偏差）",
            "learning_disabled": learning_disabled,
            "elapsed_s": round(elapsed, 3), "aborted": False}
    return ok, checks, warnings, violations, elapsed, visits, meta


def run_ilc_dry_run(client, pair, baseline_rounds, learn_rounds, freeze_rounds,
                    speed, start_sid=None, rolling_window=ILC_ROLLING_WINDOW,
                    boot_iters=ILC_BOOT_ITERS, alpha=ILC_BOOT_ALPHA,
                    skip_first_leg=ILC_SKIP_FIRST_LEG):
    started = time.time()
    if start_sid is None:
        start_sid = ilc_detect_start_sid(client)
    visits_plan, rounds_plan, plan_warn = ilc_build_plan(
        pair, start_sid, baseline_rounds, learn_rounds, freeze_rounds)
    probe = ilc_read_state(client)
    checks = [check("ilc.0", "ilc_plan",
                    len(visits_plan) == 2 * (int(baseline_rounds) + int(learn_rounds)
                                             + int(freeze_rounds)),
                    "visits=2*(baseline+learn+freeze)",
                    {"visits": len(visits_plan), "rounds": len(rounds_plan),
                     "start_sid": start_sid, "rolling_window": rolling_window,
                     "boot_iters": boot_iters, "alpha": alpha,
                     "skip_first_leg": skip_first_leg,
                     "sequence": "%d+%d+%d" % (baseline_rounds, learn_rounds, freeze_rounds)})]
    warnings = list(plan_warn)
    if probe.get("state") is None:
        warnings.append("ilc_phase_not_enforced: dry-run 未发现 /status.ilc（固件未提供阶段开关）；"
                        "实跑将降级为纯测量+计划阶段标注")
    print("[accept_1a ilc-dry-run] pair=%s start=%s 阶段=baseline%d/learn%d/freeze%d visits=%d "
          "rolling=%d boot=%d alpha=%.2f"
          % (pair, start_sid, baseline_rounds, learn_rounds, freeze_rounds, len(visits_plan),
             rolling_window, boot_iters, alpha))
    for v in visits_plan:
        print("  visit %2d round %2d %-8s %s  -> sid=%d(%s)"
              % (v["i"], v["round"], v["phase"], v["leg"],
                 v["target_sid"], bprotocol.GOTO_STATIONS[v["target_sid"]]))
    if probe.get("state") is not None:
        print("  [ilc] /status.ilc 可读：%s" % json.dumps(probe["state"], ensure_ascii=False)[:200])
    else:
        print("  [ilc] /status.ilc 不可读（阶段开关未落地）")
    meta = {"schema": ILC_SCHEMA, "mode": "ilc_dry_run", "speed": speed,
            "plan": {"visits": visits_plan, "rounds": rounds_plan, "pair": list(pair),
                     "start_sid": start_sid, "baseline_rounds": baseline_rounds,
                     "learn_rounds": learn_rounds, "freeze_rounds": freeze_rounds},
            "switch": {"available": probe.get("state") is not None,
                       "source": probe.get("source"), "state": probe.get("state")},
            "stats_config": {"rolling_window": rolling_window, "boot_iters": boot_iters,
                             "alpha": alpha, "skip_first_leg": skip_first_leg},
            "elapsed_s": round(time.time() - started, 3)}
    return True, checks, warnings, [], meta
def _csv_num(v, nd=3):
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        return ""
    return ("%%.%df" % nd) % float(v)


def ilc_repeat_checks(rows, visits_plan, stage):
    """重复性模式离线复算判据（物理 + 0x16 + 序列；无学习判据）。"""
    checks, violations = [], []
    for row in rows:
        i = row["i"]
        checks.append(check("kf.1", "visit%d.goto_tx" % i, bool(row["goto_tx_ok"]),
                            "POST /goto_station ok", {"http": row["goto_http"]}))
        checks.append(check("kf.1", "visit%d.reason" % i, row["reason"] == 0,
                            "arrived.reason", row["reason"]))
        checks.append(check("kf.2", "visit%d.align" % i, bool(row["align_ok"]),
                            "0x16 code==0 且 |df0|,|dr0|<=150mm",
                            {"code": row["align_code"]}))
    a16 = stage.get("align_16") or {}
    checks.append(check("ilc.2", "ilc_16_success", bool(a16.get("rate") == 1.0),
                        "0x16 成功率 100%", a16))
    checks.append(check("ilc.1", "ilc_sequence", len(rows) == len(visits_plan),
                        "planned visits 全部执行",
                        {"planned": len(visits_plan), "got": len(rows)}))
    violations = [c for c in checks if c["pass"] is False]
    return checks, violations



def ilc_requests_summary(client):
    if client is None:
        return {"GET": 0, "POST": 0, "post_paths": {}, "other": []}
    return {"GET": client.counts["GET"], "POST": client.counts["POST"],
            "post_paths": dict(client.counts["posts"]),
            "other": [p for p in client.counts["posts"] if p not in ILC_ALLOWED_POST_PATHS]}


def _ilc_write_csv(base, suffix, header, data):
    path = os.path.join(EVID_DIR, base + suffix)
    with open(path, "w", encoding="utf-8", newline="") as f:
        w = csv.writer(f)
        w.writerow(header)
        for row in data:
            w.writerow(row)
    return path


def write_ilc_evidence(ev):
    os.makedirs(EVID_DIR, exist_ok=True)
    pair = "".join(str(x) for x in (ev.get("pair") or []))
    ilc = ev.get("ilc") or {}
    mode = ilc.get("mode") or "ilc"
    base = ("%s_%s_pair%s" % ("ilc_repeat" if mode == "repeat" else "ilc",
                              stamp(), pair))
    json_path = os.path.join(EVID_DIR, base + ".json")
    with open(json_path, "w", encoding="utf-8") as f:
        json.dump(ev, f, ensure_ascii=False, indent=1)
    rows = ilc.get("rows") or []
    paths = {"json": json_path, "base": base}
    paths["curve_csv"] = _ilc_write_csv(
        base, "_curve.csv",
        ["visit", "round", "phase", "leg", "from_sid", "to_sid", "station", "align_code",
         "df0_mm", "dr0_mm", "e_abs_mm", "e_landing_x_mm", "e_landing_y_mm",
         "c_comp_x_mm", "c_comp_y_mm", "heading_deg", "wait_dt_s", "excluded_sample",
         "valid", "heading_measure_ok", "heading_e_deg", "h_true_deg",
         "heading_after_deg", "heading_after_err_deg", "heading_correct_ok"],
        [[r.get("i"), r.get("round"), r.get("phase"), r.get("leg"), r.get("from_sid"),
          r.get("to_sid"), r.get("station_name"), r.get("align_code"),
          _csv_num(r.get("df0_mm")), _csv_num(r.get("dr0_mm")),
          _csv_num(r.get("e_abs_mm")), _csv_num(r.get("e_landing_x_mm")),
          _csv_num(r.get("e_landing_y_mm")), _csv_num(r.get("c_comp_x_mm")),
          _csv_num(r.get("c_comp_y_mm")), _csv_num(r.get("heading_deg")),
          _csv_num(r.get("wait_dt_s")), int(bool(r.get("excluded_sample"))),
          int(bool(r.get("valid"))), int(bool(r.get("heading_measure_ok"))),
          _csv_num(r.get("heading_e_deg")), _csv_num(r.get("h_true_deg")),
          _csv_num(r.get("heading_after_deg")),
          _csv_num(r.get("heading_after_err_deg")),
          int(bool(r.get("heading_correct_ok")))] for r in rows])
    rounds = {}
    for r in rows:
        rounds.setdefault(r.get("round"), []).append(r)
    paths["rounds_csv"] = _ilc_write_csv(
        base, "_rounds.csv",
        ["round", "phase", "leg", "visit", "from_sid", "to_sid", "align_code",
         "df0_mm", "dr0_mm", "e_abs_mm", "e_landing_x_mm", "e_landing_y_mm",
         "excluded_sample", "valid"],
        [[round_i, r.get("phase"), r.get("leg"), r.get("i"), r.get("from_sid"),
          r.get("to_sid"), r.get("align_code"), _csv_num(r.get("df0_mm")),
          _csv_num(r.get("dr0_mm")), _csv_num(r.get("e_abs_mm")),
          _csv_num(r.get("e_landing_x_mm")), _csv_num(r.get("e_landing_y_mm")),
          int(bool(r.get("excluded_sample"))), int(bool(r.get("valid")))]
         for round_i in sorted(rounds.keys(), key=lambda x: (x is None, x))
         for r in rounds[round_i]])
    stage = ilc.get("stage_stats") or {}
    phase_rows = []
    for ph in ("baseline", "learn", "freeze", "repeat"):
        st = (stage.get("per_phase") or {}).get(ph)
        if not st:
            continue
        ea = st.get("e_abs") or {}
        phase_rows.append([ph, "ALL", st.get("n"), _csv_num(st.get("mean_x_mm")),
                           _csv_num(st.get("mean_y_mm")), _csv_num(st.get("mean_norm_mm")),
                           _csv_num(st.get("sd_comb_mm")),
                           _csv_num(st.get("bias_limit_mm")),
                           int(bool(st.get("bias_significant"))), _csv_num(st.get("t")),
                           _csv_num(ea.get("median")), _csv_num(ea.get("max")),
                           st.get("excluded", "")])
        for key, lst in (stage.get("per_phase_leg") or {}).items():
            if not isinstance(lst, dict) or "|" not in key:
                continue
            k_ph, k_leg = key.split("|", 1)
            if k_ph != ph:
                continue
            phase_rows.append([ph, k_leg, lst.get("n"), _csv_num(lst.get("mean_x_mm")),
                               _csv_num(lst.get("mean_y_mm")),
                               _csv_num(lst.get("mean_norm_mm")),
                               _csv_num(lst.get("sd_comb_mm")),
                               _csv_num(lst.get("bias_limit_mm")),
                               int(bool(lst.get("bias_significant"))),
                               _csv_num(lst.get("t")), "", "", ""])
    paths["phase_csv"] = _ilc_write_csv(
        base, "_phases.csv",
        ["phase", "leg", "n", "mean_x_mm", "mean_y_mm", "mean_norm_mm", "sd_comb_mm",
         "bias_limit_mm", "bias_significant", "t", "median_abs_e_mm", "max_abs_e_mm",
         "excluded"], phase_rows)
    leg_rows = []
    for leg, la in (ilc.get("leg_analysis") or {}).items():
        fw = la.get("fw_final") or {}
        c = _ilc_fw_c(fw)
        c_norm = round(math.hypot(c[0], c[1]), 3) if c else ""
        leg_rows.append([
            leg, int(bool(la.get("expected_learn"))), int(bool(la.get("enabled_ever"))),
            la.get("enabled_first_round"), la.get("n_learn_freeze_samples"),
            (la.get("post_enable") or {}).get("n"),
            _csv_num((la.get("post_enable") or {}).get("mean_norm_mm")),
            _csv_num((la.get("final") or {}).get("mean_norm_mm")),
            _csv_num((la.get("pre_enable") or {}).get("mean_norm_mm")),
            _csv_num((la.get("pre_enable") or {}).get("sd_comb_mm")),
            _csv_num(la.get("fw_learn_t")),
            _csv_num((la.get("learn_bootstrap") or {}).get("low")),
            _csv_num((la.get("learn_bootstrap") or {}).get("high")),
            _csv_num(la.get("post_roll_rise_mm")), la.get("rolling_sign_flips"),
            _csv_num(la.get("freeze_c_delta_mm")), _csv_num(c_norm),
            ("" if fw.get("enabled") is None else int(bool(fw.get("enabled")))),
            fw.get("n"), _csv_num(la.get("median_abs_all_mm")),
            _csv_num(la.get("median_abs_final_window_mm")),
            ("learned" if la.get("enabled_ever") else
             ("not_learned" if not la.get("expected_learn") else "not_enabled"))])
    paths["legs_csv"] = _ilc_write_csv(
        base, "_legs.csv",
        ["leg", "expected_learn", "enabled_ever", "enabled_first_round",
         "n_learn_freeze_samples", "post_enable_n", "post_enable_mean_mm",
         "final_window_mean_mm_trend", "pre_enable_mean_mm",
         "pre_enable_sd_comb_mm", "fw_learn_t", "learn_bootstrap_low",
         "learn_bootstrap_high", "post_roll_rise_mm", "rolling_sign_flips",
         "freeze_c_delta_mm", "c_mm_fw", "enabled_fw", "n_fw", "median_abs_all_mm",
         "median_abs_final_window_mm", "verdict"], leg_rows)
    paths["rolling_csv"] = _ilc_write_csv(
        base, "_rolling.csv",
        ["leg", "visit", "round", "phase", "n_in_window", "mean_x_mm", "mean_y_mm",
         "mean_norm_mm"],
        [[leg, p.get("visit"), p.get("round"), p.get("phase"), p.get("n_in_window"),
          _csv_num(p.get("mean_x_mm")), _csv_num(p.get("mean_y_mm")),
          _csv_num(p.get("mean_norm_mm"))]
         for leg, la in (ilc.get("leg_analysis") or {}).items()
         for p in (la.get("rolling") or [])])
    repeat = ilc.get("repeat_stats") or {}
    if repeat.get("per_leg"):
        paths["repeat_csv"] = _ilc_write_csv(
            base, "_repeat.csv",
            ["leg", "n", "mean_x_mm", "mean_y_mm", "mean_norm_mm", "sd_comb_mm",
             "sd_x_mm", "sd_y_mm", "median_abs_e_mm", "max_abs_e_mm",
             "first_half_mean_norm_mm", "second_half_mean_norm_mm", "drift_norm_mm"],
            [[leg, v.get("n"), _csv_num(v.get("mean_x_mm")),
              _csv_num(v.get("mean_y_mm")), _csv_num(v.get("mean_norm_mm")),
              _csv_num(v.get("sd_comb_mm")), _csv_num(v.get("sd_x_mm")),
              _csv_num(v.get("sd_y_mm")), _csv_num(v.get("median_abs_e_mm")),
              _csv_num(v.get("max_abs_e_mm")),
              _csv_num(v.get("first_half_mean_norm_mm")),
              _csv_num(v.get("second_half_mean_norm_mm")),
              _csv_num(v.get("drift_norm_mm"))]
             for leg, v in repeat["per_leg"].items()])
    return paths


def print_ilc_report(ev, paths=None):
    ilc = ev.get("ilc") or {}
    plan = ilc.get("plan") or {}
    rows = ilc.get("rows") or []
    stage = ilc.get("stage_stats") or {}
    legs = ilc.get("leg_analysis") or {}
    cfg = ilc.get("stats_config") or {}
    mode = ilc.get("mode") or "ilc"
    if mode == "repeat":
        print("[ilc-repeat] pair=%s start=%s rounds=%s speed=%s 学习关闭=%s"
              % (plan.get("pair"), plan.get("start_sid"), plan.get("rounds"),
                 ilc.get("speed"), ilc.get("learning_disabled")))
        print("  leg     n   mean_norm  sd_comb  median|e|  max|e|  前半mean 后半mean 漂移")
        for leg, v in (ilc.get("repeat_stats") or {}).get("per_leg", {}).items():
            print("  %-6s %3s  %9s  %7s  %8s  %7s  %8s  %8s  %7s"
                  % (leg, v.get("n"), _csv_num(v.get("mean_norm_mm")),
                     _csv_num(v.get("sd_comb_mm")), _csv_num(v.get("median_abs_e_mm")),
                     _csv_num(v.get("max_abs_e_mm")),
                     _csv_num(v.get("first_half_mean_norm_mm")),
                     _csv_num(v.get("second_half_mean_norm_mm")),
                     _csv_num(v.get("drift_norm_mm"))))
    else:
        if plan:
            print("[ilc] pair=%s start=%s 阶段=baseline%s/learn%s/freeze%s speed=%s 阶段开关=%s "
                  "rolling=%s boot=%s"
                  % (plan.get("pair"), plan.get("start_sid"),
                     plan.get("baseline_rounds"), plan.get("learn_rounds"),
                     plan.get("freeze_rounds"), ilc.get("speed"),
                     "enforced" if ilc.get("phase_enforced") else
                     "NOT-enforced(measurement-only)",
                     cfg.get("rolling_window"), cfg.get("boot_iters")))
        print("[ilc] 逐站记录（单次 |e| 只记录；e_landing=−Rot(h)(df0,dr0)；c_comp=+Rot(h)(df0,dr0)）")
        print("  visit round phase    leg    code  df0_mm  dr0_mm  |e|mm  e_landing(x,y)  "
              "c_comp(x,y)  e_hdg  h_true  hdg_after  hdg_err")
        for r in rows:
            print("  %5s %5s %-8s %-6s %4s  %7s %7s %6s  (%s,%s)  (%s,%s)  "
                  "%6s %7s %9s %7s%s"
                  % (r.get("i"), r.get("round"), r.get("phase"), r.get("leg"),
                     r.get("align_code"), _csv_num(r.get("df0_mm"), 1),
                     _csv_num(r.get("dr0_mm"), 1), _csv_num(r.get("e_abs_mm"), 1),
                     _csv_num(r.get("e_landing_x_mm"), 1),
                     _csv_num(r.get("e_landing_y_mm"), 1),
                     _csv_num(r.get("c_comp_x_mm"), 1),
                     _csv_num(r.get("c_comp_y_mm"), 1),
                     _csv_num(r.get("heading_e_deg"), 2),
                     _csv_num(r.get("h_true_deg"), 2),
                     _csv_num(r.get("heading_after_deg"), 2),
                     _csv_num(r.get("heading_after_err_deg"), 2),
                     "  [首腿剔除]" if r.get("excluded_sample") else ""))
        print("[ilc] 每有向腿：N/mean/sd/滚动均值/c/显著性与判据")
        for leg, la in legs.items():
            pre = la.get("pre_enable") or {}
            fin = la.get("final") or {}
            fw = la.get("fw_final") or {}
            c = _ilc_fw_c(fw)
            c_norm = round(math.hypot(c[0], c[1]), 2) if c else None
            print("  %-6s 期望学习=%-5s 已启用=%-5s 首启轮=%-3s 样本(learn+freeze)=%s"
                  % (leg, la.get("expected_learn"), la.get("enabled_ever"),
                     la.get("enabled_first_round"), la.get("n_learn_freeze_samples")))
            print("         基线(启用前) n=%-3s mean_norm=%6smm sd=%6smm" %
                  (pre.get("n"), _csv_num(pre.get("mean_norm_mm")),
                   _csv_num(pre.get("sd_comb_mm"))))
            post = la.get("post_enable") or {}
            print("         主判据 post-enable n=%s mean_norm=%6smm (<=%smm, n>=%s) 学习末t=%s"
                  % (post.get("n"), _csv_num(post.get("mean_norm_mm")),
                     ILC_LEARN_ROLLING_LIMIT_MM, ILC_MIN_POST_ENABLE_SAMPLES,
                     _csv_num(la.get("fw_learn_t"))))
            print("         趋势参考(learn+freeze末3窗) n=%s mean_norm=%6smm（不作判据）"
                  % (fin.get("n"), _csv_num(fin.get("mean_norm_mm"))))
            print("         c_fw=%smm enabled=%s N_fw=%s freeze_dc=%smm osc(flips=%s,rise=%smm)"
                  % (_csv_num(c_norm), fw.get("enabled"), fw.get("n"),
                     _csv_num(la.get("freeze_c_delta_mm")),
                     la.get("rolling_sign_flips"), _csv_num(la.get("post_roll_rise_mm"))))
            roll = la.get("rolling") or []
            if roll:
                print("         滚动均值(visit:norm mm)=" + " ".join(
                    "%s:%s" % (p.get("visit"), _csv_num(p.get("mean_norm_mm"), 1))
                    for p in roll))
        a16 = stage.get("align_16") or {}
        print("[ilc] 0x16 成功率 %s/%s (rate=%s)" %
              (a16.get("success"), a16.get("visits"), a16.get("rate")))
        hm = [r for r in rows if r.get("heading_measure_ok")]
        hc_ok = [r for r in hm if r.get("heading_correct_ok")]
        e_vals = [abs(r.get("heading_e_deg")) for r in hm
                  if r.get("heading_e_deg") is not None]
        after_vals = [abs(r.get("heading_after_err_deg")) for r in hc_ok
                      if r.get("heading_after_err_deg") is not None]
        print("[ilc] 航向：0x17 量测成功 %d/%d；矫正后回到名义 %d/%d；"
              "|e| 最大=%s°；矫正后|err| 最大=%s°（容差 %.1f°）"
              % (len(hm), len(rows), len(hc_ok), len(hm),
                 _csv_num(max(e_vals) if e_vals else None, 2),
                 _csv_num(max(after_vals) if after_vals else None, 2),
                 HEADING_TOL_DEG))
        print("[ilc] 三段统计（e_landing 均值向量模；单次|e|仅参考）")
        print("  phase     n   mean_norm  sd_comb  t      mean|e|  max|e|  剔除")
        for ph in ("baseline", "learn", "freeze"):
            st = (stage.get("per_phase") or {}).get(ph) or {}
            ea = st.get("e_abs") or {}
            print("  %-8s %3s  %9s  %7s  %5s  %6s  %6s  %s"
                  % (ph, st.get("n"), _csv_num(st.get("mean_norm_mm")),
                     _csv_num(st.get("sd_comb_mm")), _csv_num(st.get("t")),
                     _csv_num(ea.get("mean")), _csv_num(ea.get("max")),
                     st.get("excluded", "")))
        pinfo = ilc.get("protocol_info") or {}
        phits = pinfo.get("hits") or []
        print("[ilc] 协议：合法 0x06=%s（0x17 成功 visit=%s）；非法 calibrate=%d%s"
              % (pinfo.get("legal_06"),
                 sum(1 for r in rows if r.get("heading_measure_ok")),
                 len(phits), "" if not phits else " -> 协议无效"))
    analysis = ev.get("analysis") or {}
    print("[ilc] 判据: pass=%s fail=%s na=%s"
          % (analysis.get("pass"), analysis.get("fail"), analysis.get("na")))
    if analysis.get("fail"):
        for c in analysis.get("checks") or []:
            if c.get("pass") is False:
                print("  FAIL %s %s value=%s"
                      % (c.get("criterion"), c.get("name"),
                         json.dumps(c.get("value"), ensure_ascii=False)[:240]))
    if paths:
        print("[ilc] evidence: json=%s" % paths.get("json"))
        for k in ("curve_csv", "rounds_csv", "phase_csv", "legs_csv", "rolling_csv",
                  "repeat_csv"):
            if paths.get(k):
                print("[ilc]           %s=%s" % (k[:-4], paths.get(k)))


def analyze_ilc_evidence(ev):
    ilc = ev.get("ilc") or {}
    rows = ilc.get("rows") or [ilc_visit_row(v, 0) for v in ev.get("visits") or []]
    plan = ilc.get("plan") or {}
    support = {"available": (ilc.get("switch") or {}).get("available"),
               "source": (ilc.get("switch") or {}).get("source"),
               "calls": (ilc.get("switch") or {}).get("calls") or [], "errors": []}
    cfg = ilc.get("stats_config") or {}
    phase_enforced = bool(ilc.get("phase_enforced"))
    stage = ilc_stage_stats(rows, cfg.get("rolling_window", ILC_ROLLING_WINDOW))
    ilc["stage_stats"] = stage
    if (ilc.get("mode") or "ilc") == "repeat":
        checks, violations = ilc_repeat_checks(rows, plan.get("visits") or [], stage)
        ilc["repeat_stats"] = ilc_repeat_stats(rows)
        ev["ilc"] = ilc
        return (all(c["pass"] is not False for c in checks), checks, [], violations)
    leg_analysis = ilc_leg_analysis(rows, cfg.get("rolling_window", ILC_ROLLING_WINDOW),
                                    cfg.get("boot_iters", ILC_BOOT_ITERS),
                                    cfg.get("alpha", ILC_BOOT_ALPHA))
    state_consistency = ilc_state_consistency(rows, ilc.get("initial_state"))
    protocol_info = ilc.get("protocol_info")
    if not isinstance(protocol_info, dict):
        protocol_info = ilc_scan_protocol(rows)
    checks, warnings, violations = ilc_checks(
        rows, plan.get("visits") or [], support, phase_enforced, leg_analysis, stage,
        state_consistency, protocol_info, ev)
    ilc["leg_analysis"] = leg_analysis
    ilc["state_consistency"] = state_consistency
    ilc["protocol_info"] = protocol_info
    ilc["protocol_hits"] = protocol_info.get("hits") or []
    ev["ilc"] = ilc
    return (all(c["pass"] is not False for c in checks), checks, warnings, violations)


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

def ilc_load_shared_vectors():
    try:
        with open(ILC_SHARED_VECTORS_PATH, "r", encoding="utf-8") as f:
            return json.load(f)
    except Exception:
        return {}


def ilc_gate_2d(samples, min_n=ILC_MIN_SAMPLES, t_min=ILC_BIAS_SIGMAS):
    """验收工具复算门（与固件 shared_vectors 对齐）：N>=8 且 t_2D>3（2D，RMS 合并方差）。

    只看 2D；en_x/en_y（逐轴）**不作判据**（Lead 2026-10-27 裁决）。
    """
    n = len(samples)
    if n < min_n:
        return False, {"n": n, "t_2d": None}
    mx = sum(x for x, _ in samples) / n
    my = sum(y for _, y in samples) / n
    vx = sum((x - mx) ** 2 for x, _ in samples) / max(1, n - 1)
    vy = sum((y - my) ** 2 for _, y in samples) / max(1, n - 1)
    sd2 = math.sqrt(0.5 * (vx + vy))
    t2 = math.hypot(mx, my) / (sd2 / math.sqrt(n)) if sd2 > 1.0e-9 else 0.0
    return bool(t2 > t_min), {"n": n, "t_2d": round(t2, 3), "sd_2d": round(sd2, 3)}


def ilc_gate_per_axis(samples, min_n=ILC_MIN_SAMPLES, t_min=ILC_BIAS_SIGMAS):
    """逐轴门（**禁止用于真实判据**；仅 selftest 反向用例，证明不能用逐轴口径）。"""
    n = len(samples)
    if n < min_n:
        return False, {"n": n, "t_x": None, "t_y": None}
    mx = sum(x for x, _ in samples) / n
    my = sum(y for _, y in samples) / n
    vx = sum((x - mx) ** 2 for x, _ in samples) / max(1, n - 1)
    vy = sum((y - my) ** 2 for _, y in samples) / max(1, n - 1)
    tx = (abs(mx) / (math.sqrt(vx) / math.sqrt(n))) if vx > 1.0e-9 else 0.0
    ty = (abs(my) / (math.sqrt(vy) / math.sqrt(n))) if vy > 1.0e-9 else 0.0
    return bool(tx > t_min or ty > t_min), {"n": n, "t_x": round(tx, 3),
                                            "t_y": round(ty, 3)}


def ilc_samples_from_vector(vec, n=9):
    """由 shared vector 生成确定性 u 样本（mean 分配 + ±sd/2 交替，避免随机性）。"""
    mx = float((vec.get("bias_landing_mm") or [0.0, 0.0])[0])
    my = float((vec.get("bias_landing_mm") or [0.0, 0.0])[1])
    sx = float(vec.get("sigma_x_mm", 0.0))
    sy = float(vec.get("sigma_y_mm", 0.0))
    out = []
    for k in range(int(n)):
        sign = 1.0 if (k % 2 == 0) else -1.0
        out.append((mx + sign * sx / 2.0, my + sign * sy / 2.0))
    return out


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
        # ── ILC mock：按 temp/ilc/shared_vectors.json 模拟固件学习状态（2D 门）──
        self.ilc_supported = bool(scen.get("ilc") or scen.get("ilc_repeat")
                                  or scen.get("ilc_dry_run")
                                  or scen.get("ilc_legs")) and not scen.get("ilc_no_switch")
        self.ilc_mode = 0
        self.ilc_calls = []
        self.ilc_reset_count = 0
        self.ilc_vectors = ilc_load_shared_vectors()
        self.ilc_sigma_scale = float(scen.get("ilc_sigma_scale", 1.0))
        self.ilc_series = [tuple(x) for x in (scen.get("ilc_series") or [])]
        self.ilc_disable_learning = bool(scen.get("ilc_disable_learning"))
        self.ilc_freeze_c_reset = bool(scen.get("ilc_freeze_c_reset"))
        self.ilc_freeze_c_drift = float(scen.get("ilc_freeze_c_drift", 0.0))
        self.ilc_comp_scale = float(scen.get("ilc_comp_scale", 1.0))
        self.ilc_calibrate_at_visit = scen.get("ilc_calibrate_at_visit")
        self.ilc_align_idx = 0
        self.arrived = None
        self.action_result = None
        self.turnmeas = None
        self.station_heading_actual = None
        self.ilc_heading_fail_at = list(scen.get("ilc_heading_fail_at") or [])
        self.ilc_heading_invalid_at = list(scen.get("ilc_heading_invalid_at") or [])
        self.calibrate_calls = 0
        self.ilc_locate_fail_at = list(scen.get("ilc_locate_fail_at") or [])
        self.ilc_stray_calibrate_at = scen.get("ilc_stray_calibrate_at")
        self.ilc_heading_physics = bool(scen.get("ilc") or scen.get("ilc_repeat")
                                         or scen.get("ilc_dry_run") is not None
                                         or scen.get("ilc_legs"))
        self.ilc_rnd = random.Random(int(scen.get("ilc_seed", 20261027)))
        self.ilc_legs = {}
        leg_cfg = scen.get("ilc_legs") or {}
        for _leg, cfg in leg_cfg.items():
            _b = cfg.get("bias_landing_mm") or [0.0, 0.0]
            self.ilc_legs[str(_leg)] = {
                "bias": (float(_b[0]), float(_b[1])),
                "sx": float(cfg.get("sigma_x_mm", 8.0)) * self.ilc_sigma_scale,
                "sy": float(cfg.get("sigma_y_mm", 8.0)) * self.ilc_sigma_scale,
                "enable_from_visit": cfg.get("enable_from_visit"),
                "n": 0, "mean_u": [0.0, 0.0], "sd_u": 0.0,
                "c": [0.0, 0.0], "enabled": False, "samples": [],
            }
        self.prev_sid = scen.get("start_sid")

    def add_log(self, text):
        """mock rawlog：按时间戳存，读时再换算 age_s（与真实桥一致）。"""
        self.rawlog.append({"ts": time.time(), "text": text})
        self.rawlog = self.rawlog[-500:]

    def status(self):
        with self.lock:
            if self.ilc_heading_physics and self.station_heading_actual is not None:
                h = float(self.station_heading_actual)
            else:
                h = float(self.scen.get("heading_deg", 180.0 + float(self.scen.get("heading_off", 0.0))))
            st = {
                "x": self.map_x, "y": self.map_y,
                "heading_deg": h, "calibrated": not self.scen.get("uncalibrated"),
                "moving": False,
                "serial": {"open": True, "frame_age_s": 0.02, "frames": 1000},
                "cmds": {"sent": 10, "acked": 10, "timeouts": 0},
                "last_arrived": dict(self.arrived) if self.arrived else None,
                "action_result": dict(self.action_result) if self.action_result else None,
                "turnmeas": dict(self.turnmeas) if self.turnmeas else None,
                "station_align": dict(self.station_align) if self.station_align else None,
                "arm_pos": ({"axis": self.last_arm_axis, "present": self.arm_present,
                             "busy": False, "failed": False, "calibrated": True, "pos": 0,
                             "pos_mm": (self.lift_mm if self.last_arm_axis == 0 else self.retract_mm)}
                            if self.last_arm_axis is not None else None),
            }
            if self.scen.get("moving"):
                st["moving"] = True
            if self.ilc_supported:
                legs = {}
                for k, v in self.ilc_legs.items():
                    legs[k] = {"n": v["n"],
                               "mean_x_mm": round(v["mean_u"][0], 3),
                               "mean_y_mm": round(v["mean_u"][1], 3),
                               "sd_mm": round(v["sd_u"], 3),
                               "cx_mm": round(v["c"][0], 3),
                               "cy_mm": round(v["c"][1], 3),
                               "enabled": bool(v["enabled"])}
                st["ilc"] = {"mode": self.ilc_mode,
                             "mode_name": ILC_MODE_NAME.get(self.ilc_mode, "?"),
                             "legs": legs, "reset_count": self.ilc_reset_count}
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
        if self.path.startswith(ILC_CTRL_PATH):
            with b.lock:
                if not b.ilc_supported:
                    return self._send(404, {"ok": False, "error": "not found"})
                try:
                    op = int(body.get("op"))
                except Exception:
                    return self._send(400, {"ok": False, "error": "bad op"})
                b.ilc_calls.append(op)
                if op in ILC_MODE_NAME:
                    b.ilc_mode = op
                    if op == 2 and b.ilc_freeze_c_reset:
                        for v in b.ilc_legs.values():
                            v["c"] = [0.0, 0.0]
                    if op == 2 and b.ilc_freeze_c_drift:
                        for v in b.ilc_legs.values():
                            v["c"] = [v["c"][0] + b.ilc_freeze_c_drift, v["c"][1]]
                elif op == 3:
                    b.ilc_mode = 0
                    b.ilc_reset_count += 1
                    for v in b.ilc_legs.values():
                        v.update({"n": 0, "mean_u": [0.0, 0.0], "sd_u": 0.0,
                                  "c": [0.0, 0.0], "enabled": False, "samples": []})
                else:
                    return self._send(400, {"ok": False, "error": "bad op"})
                legs = {}
                for k, v in b.ilc_legs.items():
                    legs[k] = {"n": v["n"],
                               "mean_x_mm": round(v["mean_u"][0], 3),
                               "mean_y_mm": round(v["mean_u"][1], 3),
                               "sd_mm": round(v["sd_u"], 3),
                               "cx_mm": round(v["c"][0], 3),
                               "cy_mm": round(v["c"][1], 3),
                               "enabled": bool(v["enabled"])}
                return self._send(200, {"ok": True, "ilc": {
                    "mode": b.ilc_mode,
                    "mode_name": ILC_MODE_NAME.get(b.ilc_mode, "?"),
                    "legs": legs, "reset_count": b.ilc_reset_count}})
        if self.path.startswith("/locate_start"):
            with b.lock:
                result = 0
                if b.goto_calls in b.ilc_locate_fail_at:
                    result = 1
                b.action_result = {"action": 8, "result": result, "at": time.time()}
                try:
                    b.add_log("[T] LOC_END action=8 rings=3 result=%d" % result)
                except Exception:
                    pass
                return self._send(200, {"ok": True, "acked": True,
                                        "action": 8, "result": result})
        if self.path.startswith("/station_heading"):
            with b.lock:
                try:
                    target = float(body.get("heading_deg"))
                except Exception:
                    return self._send(400, {"ok": False, "error": "bad heading"})
                visit = b.goto_calls
                actual = (b.station_heading_actual
                          if b.station_heading_actual is not None
                          else float(b.scen.get("heading_deg", 180.0)))
                e_deg = norm180(actual - target)
                h_true = norm180(target + e_deg)
                if visit in b.ilc_heading_fail_at:
                    b.turnmeas = {"kind": "turnmeas", "valid": False, "flags": 0,
                                  "dpsi_deg": None, "at": time.time()}
                    b.add_log("[ST!] 三环定位不足：1/3（不量测）")
                    b.arrived = {"reason": 2, "x": 0.0, "y": 0.0, "yaw_deg": actual,
                                 "at": time.time()}
                    return self._send(200, {"ok": True, "acked": True,
                                            "note": "mock 0x17 失败"})
                if visit in b.ilc_heading_invalid_at:
                    e_deg = 180.0   # mock：三环端点识别反 180°（应被 30° 自检拦下）
                    h_true = norm180(target + e_deg)
                b.turnmeas = {"kind": "turnmeas", "dpsi_cdeg": int(round(e_deg * 100)),
                              "dpsi_deg": e_deg, "dx_dmm": 0, "dy_dmm": 0,
                              "rmse_dmm": 0, "valid": True, "flags": 3,
                              "at": time.time()}
                b.add_log("[ST] psi=%.2f ref=%.2f e=%.2f h_true=%.2f target=%.2f（纯量测）"
                          % (0.0, 0.0, e_deg, h_true, target))
                b.arrived = {"reason": 0, "x": 0.0, "y": 0.0, "yaw_deg": h_true,
                             "at": time.time()}
                return self._send(200, {"ok": True, "acked": True,
                                        "heading_deg": target})
        if self.path.startswith("/calibrate"):
            with b.lock:
                try:
                    cx = int(round(float(body["x"])))
                    cy = int(round(float(body["y"])))
                    ch = float(body["heading_deg"])
                except Exception:
                    return self._send(400, {"ok": False, "error": "bad calibrate body"})
                b.calibrate_calls += 1
                b.map_x, b.map_y = float(cx), float(cy)
                if b.ilc_heading_physics:
                    b.station_heading_actual = norm180(ch)
                b.add_log("[M] Map calibrate pos+heading (%d.0, %d.0, %.2f deg)"
                          % (cx, cy, ch))
                if (b.ilc_stray_calibrate_at is not None
                        and b.goto_calls == int(b.ilc_stray_calibrate_at)):
                    b.add_log("[M] Map calibrate pos+heading (1200.0, 600.0, 12.30 deg)"
                              "   # mock 无 0x17 佐证的 0x06（应判协议无效）")
                return self._send(200, {"ok": True, "acked": True, "written": True,
                                        "calibrated": True})
        if self.path.startswith("/turn"):
            with b.lock:
                try:
                    target = float(body.get("heading_deg"))
                except Exception:
                    return self._send(400, {"ok": False, "error": "bad turn body"})
                if b.ilc_heading_physics:
                    b.station_heading_actual = norm180(target)
                    b.arrived = {"reason": 1, "x": 0.0, "y": 0.0,
                                 "yaw_deg": b.station_heading_actual, "at": time.time()}
                return self._send(200, {"ok": True, "acked": True, "written": True,
                                        "heading_deg": target})
        if self.path.startswith("/goto_station"):
            with b.lock:
                idx = b.goto_calls
                b.goto_calls += 1
                sid = int(body.get("station_id"))
                b.current_sid = sid
                time.sleep(0.005 if b.ilc_heading_physics else 0.08)   # ILC 场景加速；非 ILC 保持隔离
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
                if b.ilc_heading_physics:
                    b.station_heading_actual = (float(bparams.STATION_ARRIVAL_HEADING_DEG[sid])
                                                + float(b.scen.get("heading_off", 0.0)))
                    b.arrived = {"reason": reason, "x": 0.0, "y": 0.0,
                                 "yaw_deg": b.station_heading_actual, "at": time.time()}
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
                b.ilc_align_idx += 1
                leg = None
                f_sid = int(b.prev_sid) if b.prev_sid is not None else None
                t_sid = int(b.current_sid) if b.current_sid is not None else None
                if f_sid is not None and t_sid is not None:
                    leg = "%d->%d" % (f_sid, t_sid)
                hdg_rad = math.radians(float(bparams.STATION_ARRIVAL_HEADING_DEG[b.current_sid])
                                       + float(b.scen.get("heading_off", 0.0)))
                df0 = float(b.scen.get("df0_mm", 12.0))
                dr0 = float(b.scen.get("dr0_mm", -8.0))
                st_leg = b.ilc_legs.get(leg) if leg else None
                if b.ilc_series and idx < len(b.ilc_series):
                    df0, dr0 = float(b.ilc_series[idx][0]), float(b.ilc_series[idx][1])
                elif st_leg is not None:
                    e_x = (st_leg["bias"][0] + st_leg["c"][0]
                           + b.ilc_rnd.gauss(0.0, st_leg["sx"]))
                    e_y = (st_leg["bias"][1] + st_leg["c"][1]
                           + b.ilc_rnd.gauss(0.0, st_leg["sy"]))
                    w_x, w_y = -e_x, -e_y
                    cc, ss = math.cos(hdg_rad), math.sin(hdg_rad)
                    df0 = w_x * cc + w_y * ss
                    dr0 = -w_x * ss + w_y * cc
                    if (b.ilc_mode != 2 and not b.ilc_disable_learning and code == 0
                            and math.hypot(df0, dr0) <= ILC_LEARN_E_LIMIT_MM):
                        # 真实固件无阶段开关：统计从第 1 轮积累（前 7 轮 N<8 天然无补偿）
                        u = (w_x + st_leg["c"][0], w_y + st_leg["c"][1])
                        st_leg["samples"].append(u)
                        n = len(st_leg["samples"])
                        mux = sum(q[0] for q in st_leg["samples"]) / n
                        muy = sum(q[1] for q in st_leg["samples"]) / n
                        vx = (sum((q[0] - mux) ** 2 for q in st_leg["samples"]) / (n - 1)
                              if n > 1 else 0.0)
                        vy = (sum((q[1] - muy) ** 2 for q in st_leg["samples"]) / (n - 1)
                              if n > 1 else 0.0)
                        st_leg["n"] = n
                        st_leg["mean_u"] = [mux, muy]
                        st_leg["sd_u"] = math.sqrt(0.5 * (vx + vy))
                        learning_active = ((b.ilc_mode == 1) or (not b.ilc_supported))
                        if learning_active:
                            gate_ok, ginfo = ilc_gate_2d(st_leg["samples"])
                            forced_ok = True
                            if st_leg.get("enable_from_visit") is not None:
                                forced_ok = b.goto_calls >= int(st_leg["enable_from_visit"])
                            if gate_ok and forced_ok and not st_leg["enabled"]:
                                st_leg["enabled"] = True
                            if st_leg["enabled"]:
                                # 固件语义：c = mean(u)（2D 赋值，两轴同时；总量限幅）
                                # ilc_comp_scale<1 = mock 只施加部分补偿（用于判据 FAIL 用例）
                                nc = [mux * b.ilc_comp_scale, muy * b.ilc_comp_scale]
                                mag = math.hypot(nc[0], nc[1])
                                if mag > ILC_TOTAL_LIMIT_MM and mag > 1.0e-6:
                                    k = ILC_TOTAL_LIMIT_MM / mag
                                    nc = [nc[0] * k, nc[1] * k]
                                st_leg["c"] = [round(nc[0], 3), round(nc[1], 3)]
                if (st_leg is not None and b.ilc_mode == 2
                        and b.ilc_freeze_c_drift):
                    st_leg["c"] = [st_leg["c"][0] + b.ilc_freeze_c_drift,
                                   st_leg["c"][1]]
                b.prev_sid = b.current_sid
                b.station_align = {"kind": "station_align", "code": code, "iters": 1,
                                   "du_px": 1.0, "dv_px": -1.0,
                                   "df0_mm": round(df0, 3), "dr0_mm": round(dr0, 3),
                                   "note": "mock", "at": time.time() + idx * 0.001}
                if st_leg is not None:
                    # 固件日志口径：c_comp = 固件累计补偿 c（PeekComp），e_landing = −c
                    # （验收报表侧 e_landing 由 df0/dr0 独立换算，不依赖本行）
                    ccx, ccy = st_leg["c"]
                    b.add_log("[ILC] %u→%u df0=%.1f dr0=%.1f h=%.1f rc=0 n=%u "
                              "c_comp=(%.1f,%.1f) e_landing=(%.1f,%.1f) t=(0.00,0.00) "
                              "en=%u/%u fz=0 apply=1"
                              % (f_sid, t_sid,
                                 df0, dr0, math.degrees(hdg_rad), st_leg["n"],
                                 ccx, ccy, -ccx, -ccy,
                                 int(bool(st_leg["enabled"])),
                                 int(bool(st_leg["enabled"]))))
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
                if (b.ilc_calibrate_at_visit is not None
                        and b.goto_calls == int(b.ilc_calibrate_at_visit)):
                    b.add_log("[ILC] 0x06 重播种：清统计、保留已验证 c_comp、首腿不学"
                              "   # mock 非法 calibrate")
                time.sleep(0.002 if b.ilc_heading_physics else 0.05)   # ILC 场景加速；非 ILC 隔离            return self._send(200, {"ok": True, "op": 0, "note": "ACK"})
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
    RAWLOG_WINDOW_MARGIN_S = (0.002
                              if (scen.get("ilc") or scen.get("ilc_repeat")
                                  or scen.get("ilc_dry_run") is not None)
                              else 0.02)   # ILC mock 访问更快（~5ms），用更小容差隔离 visit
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
                if (scen.get("ilc") or scen.get("ilc_repeat")
                        or scen.get("ilc_dry_run") is not None):
                    m = scen.get("ilc") or {}
                    rw = int(scen.get("ilc_rolling_window", ILC_ROLLING_WINDOW))
                    bi = int(scen.get("ilc_boot_iters", ILC_BOOT_ITERS))
                    al = float(scen.get("ilc_alpha", ILC_BOOT_ALPHA))
                    sk = int(scen.get("ilc_skip_first_leg", ILC_SKIP_FIRST_LEG))
                    elapsed = 0.0
                    if scen.get("ilc_repeat"):
                        ok, checks, warn, viol, elapsed, visits, meta = run_ilc_repeat(
                            client, ev, m.get("pair") or [4, 5],
                            int(scen.get("repeat_rounds", m.get("repeat_rounds", 6))),
                            scen.get("speed", DEFAULT_SPEED),
                            scen.get("station_timeout", 5.0),
                            scen.get("align_timeout", 5.0), None, rw, sk)
                        ev["visits"] = visits
                    elif scen.get("ilc_dry_run") is not None:
                        ok, checks, warn, viol, meta = run_ilc_dry_run(
                            client, m.get("pair") or [4, 5],
                            int(m.get("baseline_rounds", 2)),
                            int(m.get("learn_rounds", 10)),
                            int(m.get("freeze_rounds", 2)),
                            scen.get("speed", DEFAULT_SPEED), None, rw, bi, al, sk)
                        visits = []
                    else:
                        ok, checks, warn, viol, elapsed, visits, meta = run_ilc_loop(
                            client, ev, m.get("pair") or [4, 5],
                            int(m.get("baseline_rounds", 2)),
                            int(m.get("learn_rounds", 10)),
                            int(m.get("freeze_rounds", 2)),
                            scen.get("speed", DEFAULT_SPEED),
                            scen.get("station_timeout", 5.0),
                            scen.get("align_timeout", 5.0), None, rw, bi, al, sk)
                        ev["visits"] = visits
                    ev["ilc"] = meta
                    ev["elapsed_s"] = round(elapsed, 3)
                    exit_code = 0 if ok else 1
                elif scen.get("kf"):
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
        meta_ilc = ev.get("ilc") or {}
        if "expect_phase_enforced" in scen:
            got = bool(meta_ilc.get("phase_enforced"))
            if got != bool(scen["expect_phase_enforced"]):
                problems.append("phase_enforced=%r expect=%r"
                                % (got, scen["expect_phase_enforced"]))
        la = meta_ilc.get("leg_analysis") or {}
        if "expect_enabled_legs" in scen:
            got = sorted(k for k, v in la.items() if v.get("enabled_ever"))
            want = sorted(scen["expect_enabled_legs"])
            if got != want:
                problems.append("enabled_legs=%r expect=%r" % (got, want))
        if "expect_not_enabled_legs" in scen:
            for leg in scen["expect_not_enabled_legs"]:
                v = la.get(leg) or {}
                if v.get("enabled_ever"):
                    problems.append("leg %s unexpectedly enabled" % leg)
        if "expect_enabled_first_round" in scen:
            for leg, want in scen["expect_enabled_first_round"].items():
                got = (la.get(leg) or {}).get("enabled_first_round")
                if got != want:
                    problems.append("%s enabled_first_round=%r expect=%r"
                                    % (leg, got, want))
        if "expect_protocol_hits" in scen:
            got = len(meta_ilc.get("protocol_hits") or [])
            if got != int(scen["expect_protocol_hits"]):
                problems.append("protocol_hits=%d expect=%d"
                                % (got, int(scen["expect_protocol_hits"])))
        if "expect_post_enable" in scen:
            for leg, want in scen["expect_post_enable"].items():
                v = (la.get(leg) or {}).get("post_enable") or {}
                if (v.get("n") or 0) < int(want.get("n_min", 0)):
                    problems.append("%s post_enable_n=%r expect>=%r"
                                    % (leg, v.get("n"), want.get("n_min")))
                if v.get("mean_norm_mm") is None or float(v["mean_norm_mm"]) > float(
                        want.get("mean_max", 1e9)):
                    problems.append("%s post_enable_mean=%r expect<=%r"
                                    % (leg, v.get("mean_norm_mm"), want.get("mean_max")))
        if "expect_heading_measure_all" in scen or "expect_heading_ok_all" in scen \
                or "expect_heading_e_abs_min" in scen:
            hrows = meta_ilc.get("rows") or []
            if "expect_heading_measure_all" in scen:
                bad = [r.get("i") for r in hrows if not r.get("heading_measure_ok")]
                if bool(scen["expect_heading_measure_all"]) != (not bad):
                    problems.append("heading_measure_all bad_visits=%r" % bad)
            if "expect_heading_ok_all" in scen:
                bad = [r.get("i") for r in hrows
                       if not (r.get("heading_measure_ok")
                               and r.get("heading_correct_ok"))]
                if bool(scen["expect_heading_ok_all"]) != (not bad):
                    problems.append("heading_ok_all bad_visits=%r" % bad)
            if "expect_heading_e_abs_min" in scen:
                vals = [abs(r.get("heading_e_deg")) for r in hrows
                        if r.get("heading_e_deg") is not None]
                if not vals or min(vals) < float(scen["expect_heading_e_abs_min"]):
                    problems.append("heading_e_abs_min=%r expect>=%r"
                                    % (min(vals) if vals else None,
                                       scen["expect_heading_e_abs_min"]))
        if "expect_calibrate_calls" in scen:
            got = bridge.calibrate_calls
            if got != int(scen["expect_calibrate_calls"]):
                problems.append("calibrate_calls=%d expect=%d"
                                % (got, int(scen["expect_calibrate_calls"])))
        if "expect_repeat_legs" in scen:
            got = sorted((meta_ilc.get("repeat_stats") or {}).get("per_leg", {}).keys())
            want = sorted(scen["expect_repeat_legs"])
            if got != want:
                problems.append("repeat_legs=%r expect=%r" % (got, want))
        if "expect_goto_calls" in scen and bridge.goto_calls != scen["expect_goto_calls"]:
            problems.append("goto_calls=%d expect=%d"
                            % (bridge.goto_calls, scen["expect_goto_calls"]))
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
        # ---- ILC（2D 门；默认 2+10+2=14 轮；4->5 全程不启用、5->4 第 8 轮启用）----
        ("ilc_14r_clean_ok", {"zone": 2, "start_mode": "zone", "map_x": 1200.0,
                              "map_y": 2050.0, "heading_deg": 0.0,
                              "ilc": {"pair": [4, 5], "baseline_rounds": 2,
                                      "learn_rounds": 10, "freeze_rounds": 2},
                              "ilc_legs": {
                                  "4->5": {"bias_landing_mm": [0.5, -0.5],
                                           "sigma_x_mm": 3.0, "sigma_y_mm": 3.0},
                                  "5->4": {"bias_landing_mm": [20.0, 12.0],
                                           "sigma_x_mm": 3.0, "sigma_y_mm": 3.0,
                                           "enable_from_visit": 16}},
                              "expect_visits": 28, "expect_goto_calls": 28,
                              "expect_align_calls": 28, "expect_phase_enforced": True,
                              "expect_enabled_legs": ["5->4"],
                              "expect_not_enabled_legs": ["4->5"],
                              "expect_enabled_first_round": {"5->4": 8},
                              "expect_protocol_hits": 0,
                              "expect_calibrate_calls": 28,
                              "expect_heading_ok_all": True}, 0),
        ("ilc_12r_quick", {"zone": 2, "start_mode": "zone", "map_x": 1200.0,
                           "map_y": 2050.0, "heading_deg": 0.0,
                           "ilc": {"pair": [4, 5], "baseline_rounds": 2,
                                   "learn_rounds": 8, "freeze_rounds": 2},
                           "ilc_legs": {
                               "4->5": {"bias_landing_mm": [0.5, -0.5],
                                        "sigma_x_mm": 3.0, "sigma_y_mm": 3.0},
                               "5->4": {"bias_landing_mm": [20.0, 12.0],
                                        "sigma_x_mm": 3.0, "sigma_y_mm": 3.0,
                                        "enable_from_visit": 16}},
                           "expect_visits": 24, "expect_goto_calls": 24,
                           "expect_phase_enforced": True,
                           "expect_enabled_legs": ["5->4"],
                           "expect_enabled_first_round": {"5->4": 8}}, 0),
        ("ilc_calibrate_midrun_invalid",
         {"zone": 2, "start_mode": "zone", "map_x": 1200.0, "map_y": 2050.0,
          "heading_deg": 0.0, "ilc_calibrate_at_visit": 10,
          "ilc": {"pair": [4, 5], "baseline_rounds": 2, "learn_rounds": 10,
                  "freeze_rounds": 2},
          "ilc_legs": {
              "4->5": {"bias_landing_mm": [0.5, -0.5], "sigma_x_mm": 3.0,
                       "sigma_y_mm": 3.0},
              "5->4": {"bias_landing_mm": [20.0, 12.0], "sigma_x_mm": 3.0,
                       "sigma_y_mm": 3.0, "enable_from_visit": 16}},
          "expect_protocol_hits": 1, "expect_fail_token": "protocol"}, 1),
        ("ilc_freeze_c_drift", {"zone": 2, "start_mode": "zone", "map_x": 1200.0,
                                "map_y": 2050.0, "heading_deg": 0.0,
                                "ilc_freeze_c_drift": 15.0,
                                "ilc": {"pair": [4, 5], "baseline_rounds": 2,
                                        "learn_rounds": 10, "freeze_rounds": 2},
                                "ilc_legs": {
                                    "4->5": {"bias_landing_mm": [0.5, -0.5],
                                             "sigma_x_mm": 3.0, "sigma_y_mm": 3.0},
                                    "5->4": {"bias_landing_mm": [20.0, 12.0],
                                             "sigma_x_mm": 3.0, "sigma_y_mm": 3.0,
                                             "enable_from_visit": 16}},
                                "expect_fail_token": "freeze"}, 1),
        ("ilc_learn_disabled", {"zone": 2, "start_mode": "zone", "map_x": 1200.0,
                                "map_y": 2050.0, "heading_deg": 0.0,
                                "ilc_disable_learning": True,
                                "ilc": {"pair": [4, 5], "baseline_rounds": 2,
                                        "learn_rounds": 10, "freeze_rounds": 2},
                                "ilc_legs": {
                                    "4->5": {"bias_landing_mm": [0.5, -0.5],
                                             "sigma_x_mm": 3.0, "sigma_y_mm": 3.0},
                                    "5->4": {"bias_landing_mm": [20.0, 12.0],
                                             "sigma_x_mm": 3.0, "sigma_y_mm": 3.0}},
                                "expect_enabled_legs": [],
                                "expect_fail_token": "learn"}, 1),
        ("ilc_16_fail", {"zone": 2, "start_mode": "zone", "map_x": 1200.0,
                         "map_y": 2050.0, "heading_deg": 0.0,
                         "align_codes": [1],
                         "ilc": {"pair": [4, 5], "baseline_rounds": 2,
                                 "learn_rounds": 10, "freeze_rounds": 2},
                         "ilc_legs": {
                             "4->5": {"bias_landing_mm": [0.5, -0.5],
                                      "sigma_x_mm": 3.0, "sigma_y_mm": 3.0},
                             "5->4": {"bias_landing_mm": [20.0, 12.0],
                                      "sigma_x_mm": 3.0, "sigma_y_mm": 3.0,
                                      "enable_from_visit": 16}},
                         "expect_fail_token": "ilc_16"}, 1),
        ("ilc_measurement_only_no_switch",
         {"zone": 2, "start_mode": "zone", "map_x": 1200.0, "map_y": 2050.0,
          "heading_deg": 0.0, "ilc_no_switch": True,
          "ilc": {"pair": [4, 5], "baseline_rounds": 2, "learn_rounds": 10,
                  "freeze_rounds": 2},
          "ilc_legs": {
              "4->5": {"bias_landing_mm": [0.5, -0.5], "sigma_x_mm": 3.0,
                       "sigma_y_mm": 3.0},
              "5->4": {"bias_landing_mm": [20.0, 12.0], "sigma_x_mm": 3.0,
                       "sigma_y_mm": 3.0}},
          "expect_phase_enforced": False,
          "expect_warning_token": "ilc_phase"}, 0),
        ("ilc_repeat_6r", {"zone": 2, "start_mode": "zone", "map_x": 1200.0,
                           "map_y": 2050.0, "heading_deg": 0.0, "ilc_repeat": True,
                           "ilc": {"pair": [4, 5], "repeat_rounds": 6},
                           "ilc_legs": {
                               "4->5": {"bias_landing_mm": [0.5, -0.5],
                                        "sigma_x_mm": 3.0, "sigma_y_mm": 3.0},
                               "5->4": {"bias_landing_mm": [20.0, 12.0],
                                        "sigma_x_mm": 3.0, "sigma_y_mm": 3.0}},
                           "expect_visits": 12, "expect_goto_calls": 12,
                           "expect_repeat_legs": ["4->5", "5->4"]}, 0),
        ("ilc_post_mean_pass", {"zone": 2, "start_mode": "zone", "map_x": 1200.0,
                                 "map_y": 2050.0, "heading_deg": 0.0,
                                 "ilc": {"pair": [4, 5], "baseline_rounds": 2,
                                         "learn_rounds": 10, "freeze_rounds": 2},
                                 "ilc_legs": {
                                     "4->5": {"bias_landing_mm": [0.5, -0.5],
                                              "sigma_x_mm": 3.0, "sigma_y_mm": 3.0},
                                     "5->4": {"bias_landing_mm": [16.0, 10.0],
                                              "sigma_x_mm": 3.0, "sigma_y_mm": 3.0,
                                              "enable_from_visit": 16}},
                                 "expect_phase_enforced": True,
                                 "expect_enabled_legs": ["5->4"],
                                 "expect_post_enable": {"5->4": {"n_min": 4,
                                                                "mean_max": 20.0}}}, 0),
        ("ilc_post_mean_fail", {"zone": 2, "start_mode": "zone", "map_x": 1200.0,
                                 "map_y": 2050.0, "heading_deg": 0.0,
                                 "ilc_comp_scale": 0.2,
                                 "ilc": {"pair": [4, 5], "baseline_rounds": 2,
                                         "learn_rounds": 10, "freeze_rounds": 2},
                                 "ilc_legs": {
                                     "4->5": {"bias_landing_mm": [0.5, -0.5],
                                              "sigma_x_mm": 3.0, "sigma_y_mm": 3.0},
                                     "5->4": {"bias_landing_mm": [40.0, 30.0],
                                              "sigma_x_mm": 3.0, "sigma_y_mm": 3.0,
                                              "enable_from_visit": 16}},
                                 "expect_fail_token": "learn"}, 1),
        ("ilc_heading_stray_06_invalid",
         {"zone": 2, "start_mode": "zone", "map_x": 1200.0, "map_y": 2050.0,
          "heading_deg": 0.0, "ilc_stray_calibrate_at": 7,
          "ilc": {"pair": [4, 5], "baseline_rounds": 2, "learn_rounds": 10,
                  "freeze_rounds": 2},
          "ilc_legs": {
              "4->5": {"bias_landing_mm": [0.5, -0.5], "sigma_x_mm": 3.0,
                       "sigma_y_mm": 3.0},
              "5->4": {"bias_landing_mm": [20.0, 12.0], "sigma_x_mm": 3.0,
                       "sigma_y_mm": 3.0, "enable_from_visit": 16}},
          "expect_protocol_hits": 1, "expect_calibrate_calls": 28,
          "expect_fail_token": "protocol"}, 1),
        ("ilc_heading_err_over_tol",
         {"zone": 2, "start_mode": "zone", "map_x": 1200.0, "map_y": 2050.0,
          "heading_deg": 0.0, "heading_off": 2.5,
          "ilc": {"pair": [4, 5], "baseline_rounds": 2, "learn_rounds": 10,
                  "freeze_rounds": 2},
          "ilc_legs": {
              "4->5": {"bias_landing_mm": [0.5, -0.5], "sigma_x_mm": 3.0,
                       "sigma_y_mm": 3.0},
              "5->4": {"bias_landing_mm": [20.0, 12.0], "sigma_x_mm": 3.0,
                       "sigma_y_mm": 3.0, "enable_from_visit": 16}},
          "expect_heading_e_abs_min": 2.0,
          "expect_heading_ok_all": True,
          "expect_calibrate_calls": 28}, 1),
        ("ilc_heading_sanity_invalid",
         {"zone": 2, "start_mode": "zone", "map_x": 1200.0, "map_y": 2050.0,
          "heading_deg": 0.0, "ilc_heading_invalid_at": [10, 20],
          "ilc": {"pair": [4, 5], "baseline_rounds": 2, "learn_rounds": 10,
                  "freeze_rounds": 2},
          "ilc_legs": {
              "4->5": {"bias_landing_mm": [0.5, -0.5], "sigma_x_mm": 3.0,
                       "sigma_y_mm": 3.0},
              "5->4": {"bias_landing_mm": [20.0, 12.0], "sigma_x_mm": 3.0,
                       "sigma_y_mm": 3.0, "enable_from_visit": 16}},
          "expect_calibrate_calls": 26, "expect_align_calls": 26,
          "expect_fail_token": "heading_sanity"}, 1),
        ("ilc_heading_measure_fail",
         {"zone": 2, "start_mode": "zone", "map_x": 1200.0, "map_y": 2050.0,
          "heading_deg": 0.0, "ilc_heading_fail_at": [5],
          "ilc": {"pair": [4, 5], "baseline_rounds": 2, "learn_rounds": 10,
                  "freeze_rounds": 2},
          "ilc_legs": {
              "4->5": {"bias_landing_mm": [0.5, -0.5], "sigma_x_mm": 3.0,
                       "sigma_y_mm": 3.0, "enable_from_visit": 16},
              "5->4": {"bias_landing_mm": [20.0, 12.0], "sigma_x_mm": 3.0,
                       "sigma_y_mm": 3.0, "enable_from_visit": 16}},
          "expect_calibrate_calls": 27, "expect_fail_token": "heading_measure"}, 1),
        ("ilc_dry_run_14", {"zone": 2, "start_mode": "zone", "map_x": 1200.0,
                            "map_y": 2050.0, "heading_deg": 0.0,
                            "ilc_dry_run": {"pair": [4, 5], "baseline_rounds": 2,
                                            "learn_rounds": 10, "freeze_rounds": 2},
                            "expect_goto_calls": 0, "expect_visits": 0}, 0),
        ("ilc_start_not_in_pair", {"zone": 2, "start_mode": "zone",
                                   "map_x": 2250.0, "map_y": 2250.0,
                                   "heading_deg": 180.0,
                                   "ilc": {"pair": [4, 5], "baseline_rounds": 2,
                                           "learn_rounds": 10, "freeze_rounds": 2}}, 2),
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
    # ── shared_vectors.json：2D 门复现固件期望（4->5 全程不启用；5->4 第 8 个样本起启用）──
    try:
        vec = ilc_load_shared_vectors()
        if not vec.get("legs"):
            fails.append("shared_vectors_missing")
            print("  [FAIL] shared_vectors_missing (%s)" % ILC_SHARED_VECTORS_PATH)
        else:
            for leg_name, exp in (vec.get("expected") or {}).items():
                w = ((vec.get("legs") or {}).get(leg_name) or {}).get("w") or []
                samples, c = [], [0.0, 0.0]
                en = []
                for wxy in w:
                    samples.append((wxy[0] + c[0], wxy[1] + c[1]))
                    ok, info = ilc_gate_2d(samples)
                    en.append(1 if ok else 0)
                    if ok:
                        n = len(samples)
                        mx = sum(q[0] for q in samples) / n
                        my = sum(q[1] for q in samples) / n
                        c = [mx, my]
                want = exp.get("en_2d")
                if en != want:
                    fails.append("shared_vector_%s" % leg_name)
                    print("  [FAIL] shared_vector %s en=%r expect=%r"
                          % (leg_name, en, want))
                else:
                    print("  [PASS] shared_vector %s en=%r" % (leg_name, en))
            rv = vec.get("per_axis_false_enable_reverse") or {}
            ws = rv.get("samples") or rv.get("w") or []
            samples = [(float(q[0]), float(q[1])) for q in ws]
            ok2d, info2d = ilc_gate_2d(samples)
            okax, infoax = ilc_gate_per_axis(samples)
            if ok2d or not okax:
                fails.append("per_axis_reverse_case")
                print("  [FAIL] per_axis_reverse 2d=%r (%r) axis=%r (%r)"
                      % (ok2d, info2d, okax, infoax))
            else:
                print("  [PASS] per_axis_reverse 2D=%r axis=%r（逐轴会误启用，2D 不启用）"
                      % (ok2d, okax))
        # 纯噪声 200 腿误启用率（pooled sd_2D; N>=8, t_2D>=3；要求 <=5%）
        rng = random.Random(20261027)
        false_en = 0
        for _ in range(200):
            smp = [(rng.gauss(0.0, 30.0), rng.gauss(0.0, 30.0)) for _k in range(8)]
            okg, _info = ilc_gate_2d(smp)
            if okg:
                false_en += 1
        rate = false_en / 200.0
        if rate > 0.05:
            fails.append("noise_false_enable_rate")
            print("  [FAIL] noise_false_enable rate=%.3f (>0.05)" % rate)
        else:
            print("  [PASS] noise_false_enable rate=%.3f (<=0.05)" % rate)
    except Exception as exc:
        fails.append("shared_vectors_exception")
        print("  [FAIL] shared_vectors_exception %r" % (exc,))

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
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass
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
    ap.add_argument("--ilc", action="store_true",
                    help="ILC 重复测量：pair 往返 baseline->learn->freeze（默认 2+10+2=14 轮；"
                         "快速 12 轮用 --baseline-rounds 2 --learn-rounds 8 --freeze-rounds 2）")
    ap.add_argument("--ilc-repeat", action="store_true",
                    help="重复性测量模式：同一上电/固件、不学习、默认 6 轮，输出会话内 std")
    ap.add_argument("--repeat-rounds", type=int, default=6,
                    help="重复性测量回合数（默认 6）")
    ap.add_argument("--baseline-rounds", type=int, default=2,
                    help="ILC 基线回合数（默认 2，不学习/不补偿）")
    ap.add_argument("--learn-rounds", type=int, default=10,
                    help="ILC 学习回合数（默认 10；快速 12 轮用 8）")
    ap.add_argument("--freeze-rounds", type=int, default=2,
                    help="ILC 冻结回合数（默认 2，补偿但不学习）")
    ap.add_argument("--ilc-rolling-window", type=int, default=ILC_ROLLING_WINDOW,
                    help="滚动均值窗口（默认 3）")
    ap.add_argument("--ilc-boot-iters", type=int, default=ILC_BOOT_ITERS,
                    help="bootstrap 重采样次数（默认 2000）")
    ap.add_argument("--ilc-alpha", type=float, default=ILC_BOOT_ALPHA,
                    help="bootstrap 置信水平（默认 0.05=95%% 区间）")
    ap.add_argument("--ilc-skip-first-leg", type=int, default=ILC_SKIP_FIRST_LEG,
                    help="剔除会话首 N 条腿样本（人工摆放/3参calibrate 后首腿，默认 1）")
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
        schema = str(ev.get("schema") or "")
        if schema.startswith("ilc/"):
            ok, checks, warnings, fails = analyze_ilc_evidence(ev)
            ev["analysis"] = {
                "ok": bool(ok), "pass": sum(1 for c in checks if c["pass"] is True),
                "fail": sum(1 for c in checks if c["pass"] is False),
                "na": sum(1 for c in checks if c["pass"] is None),
                "checks": checks, "warnings": warnings, "violations": fails,
            }
            print_ilc_report(ev)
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
        if args.ilc:
            args.zone = 2
            print("[accept_1a] ILC 模式未给 --zone：证据字段记 zone=2（仅元数据；"
                  "起点门按站点声明区/--pair 判定）")
        else:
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
    ilc_pair = None
    ilc_repeat = bool(args.ilc_repeat)
    if args.ilc or ilc_repeat:
        if args.kf_loop:
            print("ERROR: --ilc/--ilc-repeat 与 --kf-loop 不能同时使用")
            return 2
        if args.ilc and ilc_repeat:
            print("ERROR: --ilc 与 --ilc-repeat 不能同时使用")
            return 2
        if subset:
            print("ERROR: --ilc/--ilc-repeat 与 --stations 不能同时使用")
            return 2
        try:
            ilc_pair = parse_stations(args.pair)
        except ValueError as exc:
            print("ERROR: %s" % exc)
            return 2
        bad = [x for x in (ilc_pair or []) if x not in bparams.ALIGN_STATION_IDS]
        if not ilc_pair or len(ilc_pair) != 2 or bad:
            print("ERROR: ILC 需要且仅需要 2 个站点（默认 --pair 4,5；必须都在 ALIGN_STATION_IDS=%s）"
                  "，得到 %r" % (list(bparams.ALIGN_STATION_IDS), ilc_pair))
            return 2
        if not ilc_repeat:
            for _name, _val in (("--baseline-rounds", args.baseline_rounds),
                                ("--learn-rounds", args.learn_rounds),
                                ("--freeze-rounds", args.freeze_rounds)):
                if int(_val) < 1:
                    print("ERROR: %s 需 >=1（得到 %r）" % (_name, _val))
                    return 2
            _total = (int(args.baseline_rounds) + int(args.learn_rounds)
                      + int(args.freeze_rounds))
            print("[accept_1a] ILC 重复测量：pair=%s 序列=%d+%d+%d=%d 轮 visits=%d 速度=%d"
                  % (ilc_pair, args.baseline_rounds, args.learn_rounds,
                     args.freeze_rounds, _total, 2 * _total, args.speed))
            if _total not in (14, 12):
                print("[accept_1a] 注意：总轮数 %d 非标准（14 标准 / 12 快速），"
                      "统计类判据可能因样本不足记 N/A" % _total)
        else:
            if int(args.repeat_rounds) < 1:
                print("ERROR: --repeat-rounds 需 >=1")
                return 2
            print("[accept_1a] 重复性测量：pair=%s rounds=%d 速度=%d（不学习；同一上电/固件）"
                  % (ilc_pair, args.repeat_rounds, args.speed))
        print("[accept_1a] 起点需在 pair 站点声明区内；会话开头一次性完成校准/摆放；"
              "期间禁止 0x06/0x11/0x12（会清统计）；阶段开关协议见文件头")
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
        start_mode="zone" if (args.kf_loop or args.ilc) else "dock")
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
    if args.ilc or ilc_repeat:
        ev["schema"] = ILC_SCHEMA
        ev["mode"] = ("repeat" if ilc_repeat else "ilc")
        ev["pair"] = list(ilc_pair)
        ev["ilc_config"] = {
            "pair": list(ilc_pair), "speed": args.speed,
            "mode": ev["mode"],
            "baseline_rounds": int(args.baseline_rounds),
            "learn_rounds": int(args.learn_rounds),
            "freeze_rounds": int(args.freeze_rounds),
            "repeat_rounds": int(args.repeat_rounds),
            "skip_first_leg": int(args.ilc_skip_first_leg),
            "e_convention": ILC_E_CONVENTION,
            "forbidden_cmds": ["0x06", "0x11", "0x12"],
            "shared_vectors": ILC_SHARED_VECTORS_PATH,
            "switch_protocol": {"status_key": ILC_STATUS_KEY, "ctrl_path": ILC_CTRL_PATH,
                                "ops": {"off": 0, "learn": 1, "freeze": 2, "reset": 3},
                                "note": "建议协议（待 Lead 批准）；固件未提供即降级为纯测量+计划阶段标注"},
        }
        start_sid = ilc_detect_start_sid(client)
        ev["start_zone"] = {"station_id": start_sid,
                            "pair_ok": (start_sid in ilc_pair) if start_sid is not None else False,
                            "note": "起点门按站点声明区（工具不 0x06 重播种）"}
        if start_sid is None or start_sid not in ilc_pair:
            pf_viol = list(pf_viol) + [
                "ilc_start: 起点最近站=%r 不在 --pair %s 的站点声明区内；先人工把车摆到 %s 或 %s"
                "（工具不做 0x06 重播种）" % (start_sid, list(ilc_pair), ilc_pair[0], ilc_pair[1])]
            ev["visits"] = []
            if args.dry_run:
                ev["requests_summary"] = ilc_requests_summary(client)
                finish_evidence(ev, False, pf_checks, pf_warn, pf_viol, 0.0)
                paths = write_ilc_evidence(ev)
                print("[accept_1a ilc-dry-run] exit=1 preflight 违例=%d evidence=%s"
                      % (len(pf_viol), paths["json"]))
                return 1
            os.makedirs(EVID_DIR, exist_ok=True)
            finish_evidence(ev, False, pf_checks, pf_warn, pf_viol, 0.0)
            paths = write_ilc_evidence(ev)
            print("[accept_1a ilc] exit=1 preflight 违例=%d evidence=%s"
                  % (len(pf_viol), paths["json"]))
            return 1
        if args.dry_run:
            if ilc_repeat:
                visits_plan, rounds_plan, plan_warn = ilc_build_plan(
                    ilc_pair, start_sid, 0, int(args.repeat_rounds), 0, repeat_mode=True)
                meta = {"schema": ILC_SCHEMA, "mode": "repeat_dry_run", "speed": args.speed,
                        "plan": {"pair": list(ilc_pair), "start_sid": start_sid,
                                 "rounds": int(args.repeat_rounds),
                                 "visits": visits_plan, "rounds_plan": rounds_plan},
                        "switch": {"available": None}, "stats_config": {},
                        "elapsed_s": 0.0}
                ok, checks, warnings, viol = True, [], list(plan_warn), []
                print("[accept_1a ilc-repeat-dry-run] pair=%s rounds=%d visits=%d"
                      % (ilc_pair, args.repeat_rounds, len(visits_plan)))
                for v in visits_plan:
                    print("  visit %2d round %2d %-8s %s" % (v["i"], v["round"],
                                                             v["phase"], v["leg"]))
            else:
                ok, checks, warnings, viol, meta = run_ilc_dry_run(
                    client, ilc_pair, args.baseline_rounds, args.learn_rounds,
                    args.freeze_rounds, args.speed, start_sid,
                    args.ilc_rolling_window, args.ilc_boot_iters, args.ilc_alpha,
                    args.ilc_skip_first_leg)
            ev["ilc"] = meta
            ev["visits"] = []
            ev["requests_summary"] = ilc_requests_summary(client)
            finish_evidence(ev, ok, pf_checks + checks, pf_warn + warnings, pf_viol + viol, 0.0)
            paths = write_ilc_evidence(ev)
            print("[accept_1a ilc-dry-run] exit=%d pair=%s visits=%d evidence=%s"
                  % (0 if ok else 1, ilc_pair,
                     len((meta.get("plan") or {}).get("visits") or []), paths["json"]))
            return 0 if ok else 1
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
            if ilc_repeat:
                ok, checks, warnings, viol, elapsed, visits, meta = run_ilc_repeat(
                    client, ev, ilc_pair, args.repeat_rounds, args.speed,
                    args.station_timeout, args.align_timeout, start_sid,
                    args.ilc_rolling_window, args.ilc_skip_first_leg)
            else:
                ok, checks, warnings, viol, elapsed, visits, meta = run_ilc_loop(
                    client, ev, ilc_pair, args.baseline_rounds, args.learn_rounds,
                    args.freeze_rounds, args.speed, args.station_timeout,
                    args.align_timeout, start_sid, args.ilc_rolling_window,
                    args.ilc_boot_iters, args.ilc_alpha, args.ilc_skip_first_leg)
            ev["visits"] = visits
            ev["ilc"] = meta
            context_after(client, ev)
            ev["requests_summary"] = ilc_requests_summary(client)
            finish_evidence(ev, ok, pf_checks + checks, pf_warn + warnings, pf_viol + viol, elapsed)
            paths = write_ilc_evidence(ev)
            print_ilc_report(ev, paths)
            print("[accept_1a %s] exit=%d pair=%s visits=%d pass=%d fail=%d na=%d "
                  "elapsed=%.2fs evidence=%s"
                  % ("ilc-repeat" if ilc_repeat else "ilc", 0 if ok else 1, ilc_pair,
                     len(visits),
                     sum(1 for c in checks if c["pass"] is True),
                     sum(1 for c in checks if c["pass"] is False),
                     sum(1 for c in checks if c["pass"] is None), elapsed, paths["json"]))
            return 0 if ok else 1
        except ExecError as exc:
            d = exc.detail if isinstance(exc.detail, dict) else {}
            ev["exec_error"] = {"kind": exc.kind, "message": str(exc),
                                "detail": d.get("visit") or exc.detail}
            ev["visits"] = d.get("visits") or ev.get("visits") or []
            rows = [ilc_visit_row(v, args.ilc_skip_first_leg) for v in ev["visits"]]
            meta = ev.setdefault("ilc", {})
            meta.update({"schema": ILC_SCHEMA, "mode": ev.get("mode") or "ilc",
                         "rows": rows, "stage_stats": ilc_stage_stats(rows),
                         "leg_analysis": ilc_leg_analysis(rows),
                         "state_consistency": {"available": False},
                         "protocol_info": ilc_scan_protocol(rows),
                         "phase_enforced": False, "speed": args.speed,
                         "e_convention": ILC_E_CONVENTION})
            finish_evidence(ev, False, pf_checks,
                            pf_warn + ["ilc_exec_error: %s" % exc],
                            pf_viol + [str(exc)], 0.0)
            try:
                context_after(client, ev)
            except Exception:
                pass
            paths = write_ilc_evidence(ev)
            print("[accept_1a ilc] exit=2 执行失败(%s)：%s evidence=%s"
                  % (exc.kind, exc, paths["json"]))
            return 2
        except KeyboardInterrupt:
            ev["interrupted"] = True
            finish_evidence(ev, False, pf_checks, pf_warn, pf_viol + ["SIGINT"], 0.0)
            paths = write_ilc_evidence(ev)
            print("[accept_1a ilc] exit=130 SIGINT；部分证据：%s" % paths["json"])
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

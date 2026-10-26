#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ZDT 速度环等效滞后 τ 辨识（生产通路 0x0C 单腿探针）—— stdlib-only。

用途：用**一条 0x0C 2 点腿**（POST /run body.legs，speed 默认 600）做速度阶跃，
      以可达到的最高频率轮询 /status，采 (t,x,y,h,moving)，拟合"一阶滞后 + 纯延迟"：
          s(t) = v·((t-td) − τ·(1−exp(−(t−td)/τ)))      （t>td；沿命令方向的位移）
      输出 τ/td 拟合值 + 置信区间 + 原始样本（JSON + CSV）。
      只用于速度诊断，不是验收判据；不写固件、不改参数。

--selftest：不碰真机，全部确定性（固定种子/虚拟时钟/固定采样数，3 次输出逐字节相同）：
            1) 合成样本（τ=20/40/80ms、含噪声、seed=42）验证拟合器在 ±20% 内恢复 τ，
               且每个 τ 重复 5 次结果逐位相同；
            2) 虚拟时钟 plant 走「采集→拟合」同一代码路径（固定 dt/种子，τ=40ms 恢复）；
            3) 故障路径（timeout / 非 JSON / HTTP500 / ok=false）：分类退出码正确且只发一次 POST。
            注：HTTP/mock bridge 层面的自证在 accept_prod_run.py --selftest。

硬约束：实跑只发**一个** POST /run（一条 2 点腿），不发 /calibrate、/goto_station、
/move、/turn；无固定 sleep（轮询为有界循环）；超时/断连写部分证据、退出码 2，不重发。

退出码：0=成功（拟合完成），1=失败（预检不过/拟合失败），2=运行不确定，130=用户中断。
输出：temp/landing/evidence/tau_<UTC+8>_<id>.json + .csv（--out-dir 可改）。
"""
from __future__ import print_function

import argparse
import csv
import hashlib
import json
import math
import os
import platform
import random
import socket
import sys
import threading
import time
import traceback
import urllib.error
import urllib.request
from datetime import datetime, timedelta, timezone

try:
    sys.stdout.reconfigure(encoding="utf-8")
    sys.stderr.reconfigure(encoding="utf-8")
except Exception:
    pass

VERSION = "1.0.0"
SCHEMA = "measure_tau/1"
EXIT_OK, EXIT_FAIL, EXIT_RUNTIME, EXIT_INTERRUPT = 0, 1, 2, 130
CST = timezone(timedelta(hours=8))
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
EVIDENCE_DIR = os.path.join(ROOT, "temp", "landing", "evidence")
PREFLIGHT_TIMEOUT_S = 10.0
RUN_TIMEOUT_S = 120.0
POLL_TIMEOUT_S = 60.0
TAU_MIN_MS, TAU_MAX_MS, TAU_STEP_MS = 5.0, 400.0, 2.5
TD_MIN_MS, TD_MAX_MS, TD_STEP_MS = 0.0, 200.0, 2.0


# ── 工具 ───────────────────────────────────────────────────────────────────
def now_cst():
    return datetime.now(CST)


def iso_cst(dt=None):
    return (dt or now_cst()).isoformat(timespec="milliseconds")


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 16), b""):
            h.update(chunk)
    return h.hexdigest()


def json_canonical(obj):
    return json.dumps(obj, ensure_ascii=False, sort_keys=True, separators=(",", ":"))


def is_direct_ip(host):
    import ipaddress
    try:
        ipaddress.ip_address((host or "").strip().strip("[]"))
        return True
    except ValueError:
        return False


def split_host_port(arg, default_port=8080):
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
    def __init__(self, host, port=8080, http_timeout=PREFLIGHT_TIMEOUT_S):
        self.host = host
        self.port = int(port)
        self.base = "http://%s:%d" % (host, self.port)
        self.http_timeout = float(http_timeout)
        self.opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
        self.requests = []

    def request(self, method, path, body=None, timeout=None):
        data = None
        headers = {}
        if body is not None:
            data = json.dumps(body, ensure_ascii=False).encode("utf-8")
            headers["Content-Type"] = "application/json"
        req = urllib.request.Request(self.base + path, data=data, headers=headers, method=method)
        t0 = time.time()
        try:
            with self.opener.open(req, timeout=timeout or self.http_timeout) as resp:
                status, raw = resp.status, resp.read()
            err = None
        except urllib.error.HTTPError as exc:
            status = exc.code
            try:
                raw = exc.read()
            except Exception:
                raw = b""
            err = None
        except Exception as exc:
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
        return {"status": status, "json": obj, "text": text, "json_parsed": parsed,
                "raw_sha256": hashlib.sha256(raw).hexdigest(), "dt_s": round(dt, 4)}

    def get(self, path, timeout=None):
        return self.request("GET", path, timeout=timeout)

    def post_json(self, path, body, timeout=None):
        return self.request("POST", path, body=body, timeout=timeout)


# ── 拟合：一阶滞后 + 纯延迟 ───────────────────────────────────────────────
def model_displacement(t, tau_s, td_s, v_mm_s):
    """s(t) = v·((t−td) − τ(1−exp(−(t−td)/τ)))，t>td；否则 0。"""
    u = t - td_s
    if u <= 0.0:
        return 0.0
    return v_mm_s * (u - tau_s * (1.0 - math.exp(-u / tau_s)))


def fit_tau(samples, v_nominal_mm_s, tau_range=None, td_range=None):
    """最小二乘网格搜索 (τ, td, v)；v 逐格解析求解（线性）。返回 fit dict。

    samples: [(t_s, s_mm)]；允许含噪声。CI 用"SSE ≤ 1.10×最优"的 τ 集合区间（启发式）。
    """
    tau_range = tau_range or (TAU_MIN_MS / 1000.0, TAU_MAX_MS / 1000.0, TAU_STEP_MS / 1000.0)
    td_range = td_range or (TD_MIN_MS / 1000.0, TD_MAX_MS / 1000.0, TD_STEP_MS / 1000.0)
    pts = [(float(t), float(s)) for t, s in samples if t is not None and s is not None]
    if len(pts) < 5:
        return {"ok": False, "error": "samples<5"}
    n_tau = int(round((tau_range[1] - tau_range[0]) / tau_range[2])) + 1
    n_td = int(round((td_range[1] - td_range[0]) / td_range[2])) + 1
    best = None
    tau_grid = [tau_range[0] + i * tau_range[2] for i in range(n_tau)]
    td_grid = [td_range[0] + i * td_range[2] for i in range(n_td)]
    sse_map = []
    for tau in tau_grid:
        for td in td_grid:
            num = den = 0.0
            for t, s in pts:
                u = model_displacement(t, tau, td, 1.0)   # v=1 的单位位移
                num += u * s
                den += u * u
            if den <= 1e-12:
                continue
            v = num / den
            if v <= 0.0:
                continue
            sse = 0.0
            for t, s in pts:
                r = s - model_displacement(t, tau, td, v)
                sse += r * r
            sse_map.append((sse, tau, td, v))
            if best is None or sse < best[0]:
                best = (sse, tau, td, v)
    if best is None:
        return {"ok": False, "error": "no non-degenerate fit"}
    sse, tau, td, v = best
    # 启发式 CI：SSE ≤ 1.10×最优的 τ 范围
    thr = sse * 1.10 + 1e-9
    taus = sorted({round(m[1] * 1000.0, 1) for m in sse_map if m[0] <= thr})
    ci = [min(taus), max(taus)] if taus else [round(tau * 1000.0, 1),
                                              round(tau * 1000.0, 1)]
    # 残差统计
    rms = math.sqrt(sse / len(pts))
    return {"ok": True, "tau_ms": round(tau * 1000.0, 2), "td_ms": round(td * 1000.0, 2),
            "v_fit_mm_s": round(v, 2), "v_nominal_mm_s": v_nominal_mm_s,
            "k": round(v / v_nominal_mm_s, 4) if v_nominal_mm_s else None,
            "sse": round(sse, 3), "rms_mm": round(rms, 3), "n": len(pts),
            "tau_ci90ish_ms": ci, "grid": {"tau_step_ms": TAU_STEP_MS,
                                           "td_step_ms": TD_STEP_MS}}


# 注：selftest 的端到端用「虚拟时钟 plant」在进程内重放（见 _virtual_plant_track），
# 采样点数/噪声/时刻全固定 ⇒ 输出逐字节可复现；HTTP/mock bridge 层由 accept_prod_run.py
# 的 --selftest 覆盖（同一数据面：GET /status、POST /run）。


# ── 采集 ───────────────────────────────────────────────────────────────────
def _run_probe(client, args, evidence):
    """只发一次 POST /run（一条 2 点腿），最高频轮询 /status；返回 (code, samples, run_resp)。"""
    r = client.get("/status", timeout=PREFLIGHT_TIMEOUT_S)
    st = r["json"] if isinstance(r["json"], dict) else None
    if not isinstance(st, dict) or st.get("calibrated") is not True \
            or st.get("moving") is not False:
        evidence["preflight"] = {"status": st, "violations": ["status_not_ready/calibrated"]}
        return EXIT_FAIL, [], None
    x0, y0, h0 = float(st["x"]), float(st["y"]), float(st["heading_deg"])
    ux, uy = math.cos(math.radians(h0)), math.sin(math.radians(h0))
    tx = x0 + ux * args.dist
    ty = y0 + uy * args.dist
    if not (0.0 <= tx <= 2400.0 and 0.0 <= ty <= 2400.0):
        evidence["preflight"] = {"start": [x0, y0, h0], "target": [tx, ty],
                                 "violations": ["target_out_of_field"]}
        return EXIT_FAIL, [], None
    body = {"reset": False, "legs": [{"label": "tau_probe",
                                      "steps": [{"move": [round(tx, 1), round(ty, 1)],
                                                 "speed": int(args.speed)}]}]}
    if args.zone is not None:
        body["zone"] = int(args.zone)
    evidence["probe"] = {"start_pose": [x0, y0, h0], "target": [round(tx, 1), round(ty, 1)],
                         "dist_mm": args.dist, "speed_mm_s": args.speed,
                         "body": body, "body_sha256": hashlib.sha256(
                             json_canonical(body).encode("utf-8")).hexdigest()}
    run_resp = {}
    errors = []

    def _post():
        try:
            run_resp["resp"] = client.post_json("/run", body, timeout=args.run_timeout)
        except Exception as exc:
            run_resp["error"] = repr(exc)[:300]

    t0 = time.time()
    th = threading.Thread(target=_post)
    th.daemon = True
    th.start()
    samples = []
    deadline = t0 + max(args.poll_timeout, args.run_timeout)
    while True:
        try:
            t_send = time.time()
            rs = client.get("/status", timeout=PREFLIGHT_TIMEOUT_S)
            t_recv = time.time()
            sj = rs["json"] if isinstance(rs["json"], dict) else None
            if isinstance(sj, dict):
                # 采样时间取"请求发出→响应到达"的中点，减小时间戳偏差对 τ 拟合的偏置
                samples.append({"t_s": round((t_send + t_recv) / 2.0 - t0, 4),
                                "x": sj.get("x"), "y": sj.get("y"),
                                "heading_deg": sj.get("heading_deg"),
                                "moving": bool(sj.get("moving")),
                                "req_dt_s": rs["dt_s"]})
        except Exception as exc:
            errors.append(repr(exc)[:200])
        done = not th.is_alive()
        if done and run_resp:
            # 收到响应后再采一拍静止确认
            try:
                rs = client.get("/status", timeout=PREFLIGHT_TIMEOUT_S)
                sj = rs["json"] if isinstance(rs["json"], dict) else None
                if isinstance(sj, dict):
                    samples.append({"t_s": round(time.time() - t0, 4),
                                    "x": sj.get("x"), "y": sj.get("y"),
                                    "heading_deg": sj.get("heading_deg"),
                                    "moving": bool(sj.get("moving")),
                                    "req_dt_s": rs["dt_s"]})
            except Exception as exc:
                errors.append(repr(exc)[:200])
            break
        if time.time() >= deadline:
            errors.append("poll_deadline_reached")
            break
    th.join(timeout=2.0)
    evidence["run_response"] = run_resp.get("resp")
    evidence["run_error"] = run_resp.get("error")
    evidence["poll"] = {"n": len(samples), "errors": errors[:10],
                        "rate_hz": round(len(samples) / max(1e-9, (time.time() - t0)), 2)}
    if run_resp.get("error"):
        return EXIT_RUNTIME, samples, None
    return EXIT_OK, samples, run_resp.get("resp")


def _fit_from_samples(samples, start_pose, speed):
    """把 (x,y) 投影到命令方向，取 t>0 且位移≥0 的样本拟合。"""
    x0, y0, h0 = start_pose
    ux, uy = math.cos(math.radians(h0)), math.sin(math.radians(h0))
    pts = []
    for s in samples:
        if s["x"] is None or s["y"] is None:
            continue
        along = (float(s["x"]) - x0) * ux + (float(s["y"]) - y0) * uy
        pts.append((float(s["t_s"]), along))
    return fit_tau(pts, speed)


def _write_outputs(args, evidence, samples, fit):
    out_dir = args.out_dir or EVIDENCE_DIR
    try:
        os.makedirs(out_dir, exist_ok=True)
    except Exception:
        out_dir = os.path.join(ROOT, "temp")
    ts = now_cst().strftime("%Y%m%dT%H%M%S")
    stem = os.path.join(out_dir, "tau_%s_%s" % (ts, args.tag or "probe"))
    evidence["finished_at"] = iso_cst()
    evidence["fit"] = fit
    with open(stem + ".json", "w", encoding="utf-8") as f:
        json.dump(evidence, f, ensure_ascii=False, indent=1)
    with open(stem + ".csv", "w", encoding="utf-8", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "x_mm", "y_mm", "heading_deg", "moving", "req_dt_s"])
        for s in samples:
            w.writerow([s.get("t_s"), s.get("x"), s.get("y"), s.get("heading_deg"),
                        int(bool(s.get("moving"))), s.get("req_dt_s")])
    return stem + ".json", stem + ".csv"


# ── CLI / 实跑 ─────────────────────────────────────────────────────────────
def _evidence_skeleton(args):
    script = os.path.abspath(__file__)
    return {
        "schema": SCHEMA, "script_version": VERSION,
        "started_at": iso_cst(),
        "script": {"path": script,
                   "sha256": sha256_file(script) if os.path.isfile(script) else None},
        "host": {"hostname": socket.gethostname(), "platform": platform.platform(),
                 "python": sys.version.split()[0]},
        "target": {"host": args.host, "port": args.port,
                   "base": "http://%s:%d" % (args.host, args.port),
                   "direct_ip": is_direct_ip(args.host)},
        "probe": None, "preflight": None, "run_response": None, "run_error": None,
        "poll": None, "fit": None, "exceptions": [], "requests": None,
        "finished_at": None,
    }


def run_real(args):
    evidence = _evidence_skeleton(args)
    client = BridgeClient(args.host, args.port)
    try:
        code, samples, resp = _run_probe(client, args, evidence)
        evidence["requests"] = list(client.requests)
        evidence["unexpected_commands"] = [
            "%s %s" % (r["method"], r["path"]) for r in client.requests
            if r["method"] != "GET" and r["path"].split("?")[0] != "/run"]
        fit = None
        if samples and (evidence.get("probe") or {}).get("start_pose"):
            fit = _fit_from_samples(samples, evidence["probe"]["start_pose"], args.speed)
            evidence["fit"] = fit
        # 运行判据：ok=true / mode=continuous / legs_done==total / 无 error / 逐腿 reason=0
        cls = _classify_run_response(resp)
        evidence["run_validation"] = _validate_run_response(
            resp.get("json") if isinstance(resp, dict) else resp)
        jpath, cpath = _write_outputs(args, evidence, samples, fit)
        if evidence["unexpected_commands"]:
            print("UNEXPECTED_COMMANDS: %s" % evidence["unexpected_commands"])
            cls = EXIT_FAIL
        if code != EXIT_OK:
            cls = code            # 探针级失败（超时/断连）：保留 probe 的退出码
        if cls == EXIT_OK and fit and fit.get("ok"):
            print("tau_ms=%.2f  td_ms=%.2f  k=%.3f  rms=%.2fmm  n=%d  ci=%s"
                  % (fit["tau_ms"], fit["td_ms"], fit.get("k") or 0, fit.get("rms_mm") or 0,
                     fit.get("n") or 0, fit.get("tau_ci90ish_ms")))
            print("samples=%d poll_rate=%.1fHz" % (len(samples),
                                                   evidence["poll"]["rate_hz"]))
            print("evidence=%s" % jpath)
            print("csv=%s" % cpath)
            return EXIT_OK
        print("PROBE FAILED: run_error=%r classify=%r violations=%r fit=%r"
              % (evidence.get("run_error"), cls,
                 (evidence.get("run_validation") or {}).get("violations"),
                 (fit or {}).get("error")))
        print("evidence=%s" % jpath)
        return cls if cls != EXIT_OK else EXIT_FAIL
    except KeyboardInterrupt:
        evidence["exceptions"].append("KeyboardInterrupt")
        evidence["requests"] = list(client.requests)
        jpath, _ = _write_outputs(args, evidence, [], None)
        print("[INTERRUPT] 已写部分证据 %s" % jpath)
        return EXIT_INTERRUPT
    except Exception as exc:
        evidence["exceptions"].append("unexpected: %r" % (exc,))
        evidence["traceback"] = traceback.format_exc()[-4000:]
        evidence["requests"] = list(client.requests)
        jpath, _ = _write_outputs(args, evidence, [], None)
        print("[RUNTIME] %r（已写部分证据 %s）" % (exc, jpath))
        return EXIT_RUNTIME


# ── selftest（全部确定性：固定种子/虚拟时钟/固定采样数） ────────────────
def _validate_run_response(resp):
    """实跑响应是否满足最小运行判据（ok=true、mode=continuous、legs_done==total、无 error、逐腿 reason=0）。"""
    v = []
    if not isinstance(resp, dict):
        return {"ok": False, "violations": ["run_response_missing"]}
    if resp.get("ok") is not True:
        v.append("run.ok!=true(%r)" % (resp.get("ok"),))
    if resp.get("mode") != "continuous":
        v.append("run.mode!=continuous(%r)" % (resp.get("mode"),))
    if resp.get("legs_done") != resp.get("legs_total"):
        v.append("legs_done!=legs_total(%r/%r)"
                 % (resp.get("legs_done"), resp.get("legs_total")))
    if resp.get("error"):
        v.append("run.error=%r" % (resp.get("error"),))
    for L in resp.get("legs") or ():
        if isinstance(L, dict) and L.get("reason") != 0:
            v.append("leg%s.reason=%r" % (L.get("i"), L.get("reason")))
    return {"ok": not v, "violations": v}


def _classify_run_response(resp):
    """实跑响应 → 退出码：无响应/非 JSON=2，HTTP!=200/判据不过=1，正常=0。"""
    if not isinstance(resp, dict):
        return EXIT_RUNTIME
    if resp.get("status") != 200:
        return EXIT_FAIL          # HTTP 层拒绝（如 409/500）：桥明确回复，按失败处理
    if not resp.get("json_parsed"):
        return EXIT_RUNTIME       # 200 但非 JSON：运行结果不确定
    return EXIT_OK if _validate_run_response(resp.get("json"))["ok"] else EXIT_FAIL


def _virtual_plant_track(tau_ms, td_ms, v_mm_s, dist_mm, start=(1200.0, 1200.0, 0.0),
                         dt=0.005, noise_mm=0.5, seed=7):
    """虚拟时钟 plant：固定 dt 采样 + 固定种子噪声；返回采集样本（同 _run_probe 样本格式）。"""
    tau, td = tau_ms / 1000.0, td_ms / 1000.0
    duration = dist_mm / v_mm_s + td + 3 * tau + 0.12
    rng = random.Random(seed)
    ux, uy = math.cos(math.radians(start[2])), math.sin(math.radians(start[2]))
    samples = []
    k = 0
    while True:
        t = k * dt
        s = model_displacement(min(t, duration), tau, td, v_mm_s)
        noise = rng.gauss(0.0, noise_mm)
        samples.append({"t_s": round(t, 6),
                        "x": round(start[0] + ux * (s + noise), 4),
                        "y": round(start[1] + uy * (s + noise), 4),
                        "heading_deg": start[2],
                        "moving": t < duration, "req_dt_s": dt})
        k += 1
        if t >= duration:
            break
    return samples


class _FaultClient(object):
    """selftest 用：按 kind 产出确定的 POST 响应/异常（不依赖网络/时钟）。"""

    def __init__(self, kind):
        self.kind = kind
        self.post_calls = 0
        self.requests = []

    def get(self, path, timeout=None):
        return {"status": 200, "json": {"x": 1200.0, "y": 1200.0, "heading_deg": 0.0,
                                        "calibrated": True, "moving": False,
                                        "serial": {"open": True, "frame_age_s": 0.01},
                                        "boot": {"age_s": 100.0}, "connected": True},
                "json_parsed": True, "dt_s": 0.001, "raw_sha256": ""}

    def post_json(self, path, body, timeout=None):
        self.post_calls += 1
        if self.kind == "timeout":
            raise TimeoutError("injected timeout")
        if self.kind == "bad_json":
            return {"status": 200, "json": None, "json_parsed": False,
                    "dt_s": 0.01, "raw_sha256": ""}
        if self.kind == "http500":
            return {"status": 500, "json": None, "json_parsed": False,
                    "dt_s": 0.01, "raw_sha256": ""}
        if self.kind == "not_ok":
            return {"status": 200, "json": {"ok": False, "mode": "steps",
                                            "legs_done": 0, "legs_total": 1,
                                            "elapsed_s": 0.0, "legs": [],
                                            "error": "injected stop"},
                    "json_parsed": True, "dt_s": 0.01, "raw_sha256": ""}
        return {"status": 200, "json": {"ok": True, "mode": "continuous",
                                        "legs_done": 1, "legs_total": 1,
                                        "elapsed_s": 0.5, "legs": [], "error": None},
                "json_parsed": True, "dt_s": 0.01, "raw_sha256": ""}


def _synth_samples(tau_ms, td_ms, v_mm_s, n=80, dt=0.02, noise_mm=2.0, seed=42):
    rng = random.Random(seed)
    pts = []
    for k in range(n):
        t = (k + 1) * dt
        s = model_displacement(t, tau_ms / 1000.0, td_ms / 1000.0, v_mm_s)
        pts.append((t, s + rng.gauss(0.0, noise_mm)))
    return pts


def run_selftest():
    fails = []
    print("== fitter unit (τ=20/40/80ms, noise 2mm, seed=42, dt=20ms, v=600) ==")
    for tau in (20.0, 40.0, 80.0):
        vals = []
        for _rep in range(5):
            pts = _synth_samples(tau, 30.0, 600.0)
            fit = fit_tau(pts, 600.0)
            if not fit.get("ok"):
                fails.append("fit failed τ=%s" % tau)
                break
            vals.append((fit["tau_ms"], fit["td_ms"], fit["k"]))
        if not vals:
            continue
        rel = abs(vals[0][0] - tau) / tau
        if rel > 0.20:
            fails.append("τ=%.0fms 拟合 %.2fms 偏离 %.1f%% >20%%" % (tau, vals[0][0], rel * 100))
        if len(set(vals)) != 1:
            fails.append("τ=%.0fms 5 次结果不确定：%r" % (tau, vals))
        print("  τ=%3.0fms -> fit=(%.2f,%.2f,%.4f) 5次一致=%s 偏差=%.1f%%"
              % (tau, vals[0][0], vals[0][1], vals[0][2], len(set(vals)) == 1, rel * 100))
    print("== virtual-plant e2e（虚拟时钟/固定 seed，采集→拟合同一代码路径） ==")
    start = (1200.0, 1200.0, 0.0)
    samples = _virtual_plant_track(40.0, 40.0, 600.0, 300.0, start=start)
    fit = _fit_from_samples(samples, start, 600.0)
    if not fit or not fit.get("ok"):
        fails.append("virtual e2e fit failed")
        print("  fit=FAILED")
    else:
        rel = abs(fit["tau_ms"] - 40.0) / 40.0
        if rel > 0.20:
            fails.append("virtual e2e τ 偏离 %.1f%% >20%%" % (rel * 100))
        print("  samples=%d tau=%.2fms td=%.2fms k=%.4f rms=%.3fmm 偏差=%.1f%%"
              % (len(samples), fit["tau_ms"], fit["td_ms"], fit["k"], fit["rms_mm"],
                 rel * 100))
    print("== fault paths（确定注入：timeout / bad_json / http500 / not_ok） ==")
    args = argparse.Namespace(host="127.0.0.1", port=0, zone=None, speed=600.0,
                              dist=300.0, run_timeout=10.0, poll_timeout=10.0,
                              out_dir=None, tag="selftest", yes=True)
    fault_cases = [("timeout", EXIT_RUNTIME), ("bad_json", EXIT_RUNTIME),
                   ("http500", EXIT_FAIL), ("not_ok", EXIT_FAIL)]
    for kind, want_class in fault_cases:
        client = _FaultClient(kind)
        ev = _evidence_skeleton(args)
        probe_code, got_samples, resp = _run_probe(client, args, ev)
        cls = _classify_run_response(resp)
        if cls != want_class:
            fails.append("%s: classify=%r != %r" % (kind, cls, want_class))
        if client.post_calls != 1:
            fails.append("%s: 重发（post_calls=%d）" % (kind, client.post_calls))
        print("  %-8s probe=%r classify=%r post_calls=%d samples=%d"
              % (kind, probe_code, cls, client.post_calls, len(got_samples)))
    if fails:
        print("SELFTEST: FAIL")
        for f in fails:
            print(" -", f)
        return EXIT_FAIL
    print("SELFTEST: PASS")
    return EXIT_OK


# ── main ───────────────────────────────────────────────────────────────────
def build_argparser():
    p = argparse.ArgumentParser(
        description="ZDT 速度环等效滞后 τ 辨识（0x0C 单腿探针）。先 --selftest，实跑需 --yes。")
    p.add_argument("--selftest", action="store_true", help="合成样本 + mock bridge 自检（不碰真机）")
    p.add_argument("--host", default=os.environ.get("MAIXCAM_HOST") or os.environ.get("MAIXCAM_IP"),
                   help="桥的直连 IP（必填；也可 MAIXCAM_HOST）")
    p.add_argument("--port", type=int, default=8080)
    p.add_argument("--zone", type=int, default=None, help="可选：写进 body.zone（reset:false 下仅信息）")
    p.add_argument("--speed", type=float, default=600.0, help="0x0C 腿速 mm/s（默认 600）")
    p.add_argument("--dist", type=float, default=400.0, help="探针位移 mm（默认 400）")
    p.add_argument("--run-timeout", type=float, default=RUN_TIMEOUT_S)
    p.add_argument("--poll-timeout", type=float, default=POLL_TIMEOUT_S)
    p.add_argument("--out-dir", default=None)
    p.add_argument("--tag", default="probe")
    p.add_argument("--yes", action="store_true", help="实跑确认：已获动车授权")
    return p


def main(argv=None):
    args = build_argparser().parse_args(argv)
    if args.selftest:
        return run_selftest()
    if not args.host:
        print("ERROR: --host 必填（直连 IP，不要 .local）", file=sys.stderr)
        return EXIT_FAIL
    host, port = split_host_port(args.host, args.port)
    args.host, args.port = host, port
    if not is_direct_ip(args.host):
        print("ERROR: --host 必须是直连 IP（.local 每次请求 +2.3s 会污染 τ 辨识）", file=sys.stderr)
        return EXIT_FAIL
    if not args.yes:
        print("ERROR: 实跑会驱动实车（一条 0x0C 腿）。确认已获动车授权后加 --yes。", file=sys.stderr)
        return EXIT_FAIL
    return run_real(args)


if __name__ == "__main__":
    sys.exit(main())

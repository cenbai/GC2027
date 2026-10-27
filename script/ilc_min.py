#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""最小 ILC 测量脚本（单文件、无框架）：每站 goto→arm_observe→0x16→0x20→0x17→0x06→0x08。

只记录每站 6 类字段：0x16 残差(df0/dr0)、0x17 航向 e/h_true、矫正后 heading、时间。
失败如实打印并继续下一站；不做任何重试/配额/中断判据。
用法：python script/ilc_min.py --host 192.168.100.101 --visits 5,4 --rounds 14
"""
import argparse, json, re, sys, time, urllib.request, urllib.error, io, os

HEADING = {4: 0.0, 5: 90.0}
NAMES = {4: "粗加工", 5: "暂存"}
OP = urllib.request.build_opener(urllib.request.ProxyHandler({}))


class C:
    def __init__(self, host):
        self.b = "http://%s:8080" % host

    def _req(self, path, data=None, timeout=60):
        if data is None:
            return json.loads(OP.open(self.b + path, timeout=timeout).read())
        req = urllib.request.Request(self.b + path, data=json.dumps(data).encode(),
                                     headers={"Content-Type": "application/json"}, method="POST")
        return json.loads(OP.open(req, timeout=timeout).read())

    def get(self, path, timeout=20):
        return self._req(path, None, timeout)

    def post(self, path, body, timeout=120, lock_wait=120):
        """POST；桥返回 409（序列忙）时等待重试，不算失败。"""
        t0 = time.time()
        while True:
            try:
                return self._req(path, body, timeout)
            except urllib.error.HTTPError as exc:
                if exc.code == 409 and (time.time() - t0) < lock_wait:
                    time.sleep(1.0)
                    continue
                raise
            except urllib.error.URLError:
                if (time.time() - t0) < lock_wait:
                    time.sleep(1.0)
                    continue
                raise

    def status(self):
        return self.get("/status")

    def rawlog(self, n=120):
        try:
            return self.get("/rawlog?n=%d" % n, 10).get("lines") or []
        except Exception:
            return []


def norm180(a):
    while a > 180.0:
        a -= 360.0
    while a <= -180.0:
        a += 360.0
    return a


def wait_new(c, key, before_at, timeout):
    """等待某个事件对象的 at 时间戳**严格变新**（不能用"字典不相等"，否则空值时会拿到旧结果）。"""
    t0 = time.time()
    while time.time() - t0 < timeout:
        v = c.status().get(key)
        if isinstance(v, dict) and float(v.get("at") or 0) > float(before_at or 0):
            return v, time.time() - t0
        time.sleep(0.1)
    return None, time.time() - t0


def wait_arm_idle(c, timeout=20.0):
    """等两轴 busy 都清零（0x28 回读）；避免下一条臂/底盘命令与臂动作重叠。"""
    t0 = time.time()
    while time.time() - t0 < timeout:
        busy = False
        for ax in (0, 1):
            try:
                r = c.post("/arm_pos", {"axis": ax}, 10)
                a = (r or {}).get("arm_pos") or {}
                if a.get("busy"):
                    busy = True
            except Exception:
                busy = True
        if not busy:
            return True
        time.sleep(0.2)
    return False


def parse_st(c, max_age=15.0):
    for ln in reversed(c.rawlog(200)):
        txt = ln.get("text", "")
        if "[ST] psi=" in txt and float(ln.get("age_s", 999)) <= max_age:
            m = {}
            for kv in re.findall(r"(\w+)=(-?[0-9.]+)", txt):
                m[kv[0]] = float(kv[1])
            return m
    return None


def visit(c, sid, speed, log, position_only=False, no_goto=False, no_move=False):
    t_start = time.time()
    rec = {"ts": time.strftime("%H:%M:%S"), "sid": sid}
    # 1) goto（--no-goto：只做臂流程，不动底盘，用于定位哪一步触发臂异常）
    if no_goto or no_move:
        log("  [no-move] 跳过底盘移动（goto），保留全流程")
        r = {"ok": True, "arrived": {"reason": 0,
                                     "x": (c.status() or {}).get("x"),
                                     "y": (c.status() or {}).get("y"),
                                     "heading_deg": (c.status() or {}).get("heading_deg")},
             "elapsed_s": 0.0}
    else:
        r = c.post("/goto_station", {"station_id": sid, "speed": speed}, timeout=300)
    arr = (r or {}).get("arrived") or {}
    rec["goto_ok"] = bool(r.get("ok") is True and arr.get("reason") == 0)
    rec["goto_reason"] = arr.get("reason")
    rec["arr_x"], rec["arr_y"] = arr.get("x"), arr.get("y")
    rec["arr_h"] = arr.get("heading_deg")
    rec["goto_s"] = r.get("elapsed_s")
    log("goto %s ok=%s reason=%s (%.1f,%.1f,%.2f) %.2fs" % (
        NAMES.get(sid, sid), rec["goto_ok"], rec["goto_reason"],
        rec["arr_x"] or 0, rec["arr_y"] or 0, rec["arr_h"] or 0, rec["goto_s"] or 0))
    if not rec["goto_ok"]:
        rec["total_s"] = round(time.time() - t_start, 2)
        return rec
    st = c.status()
    rec["map_before"] = [st.get("x"), st.get("y"), st.get("heading_deg")]

    def _lift():
        try:
            r = c.post("/arm_pos", {"axis": 0}, 10)
            return ((r or {}).get("arm_pos") or {}).get("pos_mm")
        except Exception:
            return None

    rec["lift_start"] = _lift()
    # 2) arm OBS pose
    try:
        ao = c.post("/arm_observe", {}, timeout=90)
        info = (ao or {}).get("arm_observe") or {}
        rec["arm_ok"] = bool(ao.get("ok"))
        rec["arm_lift"] = info.get("lift_read_mm")
        rec["arm_ext"] = info.get("ext_read_mm")
    except Exception as exc:
        rec["arm_ok"] = False
        rec["arm_err"] = str(exc)[:80]
    rec["lift_after_obs"] = _lift()
    # 3) 0x16 位置精定位
    before = (c.status().get("station_align") or {})
    try:
        c.post("/align_station", {"op": 0}, timeout=30)
    except Exception as exc:
        rec["align_err"] = str(exc)[:80]
    sa, dt = wait_new(c, "station_align", (before or {}).get("at"), 40)
    sa = sa or {}
    rec["align_code"] = sa.get("code")
    rec["df0"], rec["dr0"] = sa.get("df0_mm"), sa.get("dr0_mm")
    rec["align_iters"] = sa.get("iters")
    rec["align_wait_s"] = round(dt, 2)
    log("  0x16 code=%s df0=%s dr0=%s iters=%s (%.1fs)" % (
        rec["align_code"], rec["df0"], rec["dr0"], rec["align_iters"], dt))
    if position_only:
        rec["total_s"] = round(time.time() - t_start, 2)
        log("  position-only total=%.1fs" % rec["total_s"])
        return rec
    rec["lift_after_16"] = _lift()
    # 4) 0x20 三环定位
    try:
        ar_before = (c.status().get("action_result") or {}).get("at", 0.0)
        c.post("/locate_start", {"ring_no": 0, "action": 8}, timeout=30)
        # 与桥 _locate_rings 的等待上限一致（240s）：定位链按设计没有时长门，
        # 提前放弃会把"仍在跑的定位动作"丢在后台，下一条命令必 504。
        ev, ldt = wait_new(c, "action_result", ar_before, 245)
        ev = ev or {}
        wait_arm_idle(c, 20.0)   # 扫描结束等臂两轴停稳，再发后续命令
        rec["locate_ok"] = bool(ev.get("action") == 8 and ev.get("result") == 0)
        rec["locate_wait_s"] = round(ldt, 2)
    except Exception as exc:
        rec["locate_ok"] = False
        rec["locate_err"] = str(exc)[:80]
    rec["lift_after_20"] = _lift()
    # 5) 0x17 航向量测
    nominal = HEADING.get(sid, 0.0)
    if rec.get("locate_ok"):
        try:
            tm_before = (c.status().get("turnmeas") or {}).get("at", 0.0)
            arr_before = (c.status().get("last_arrived") or {}).get("at", 0.0)
            c.post("/station_heading", {"heading_deg": nominal}, timeout=30)
            ev, _ = wait_new(c, "last_arrived", arr_before, 40)
            tm, _ = wait_new(c, "turnmeas", tm_before, 40)
            wait_arm_idle(c, 10.0)
            off = (ev or {}).get("reason")
            stl = parse_st(c)
            # [ST] 行可能晚到：短轮询补一次
            for _ in range(20):
                if stl or off != 0:
                    break
                time.sleep(0.2)
                stl = parse_st(c)
            rec["meas_reason"] = off
            rec["e_deg"] = (stl or {}).get("e")
            rec["h_true"] = (stl or {}).get("h_true")
            if rec["h_true"] is None and isinstance(tm, dict) and tm.get("dpsi_deg") is not None:
                # 回退：0x3E 量测帧（dpsi=e ⇒ h_true = 名义 + e）
                rec["e_deg"] = float(tm["dpsi_deg"])
                rec["h_true"] = norm180(nominal + float(tm["dpsi_deg"]))
                rec["meas_src"] = "turnmeas"
            rec["meas_ok"] = bool(off == 0 and rec["h_true"] is not None)
        except Exception as exc:
            rec["meas_ok"] = False
            rec["meas_err"] = str(exc)[:80]
        h_now = c.status().get("heading_deg")
        rec["map_h_before_calib"] = h_now
        rec["dev"] = (norm180((rec.get("h_true") or 0) - (h_now or 0))
                      if rec.get("h_true") is not None and h_now is not None else None)
        if rec.get("meas_ok") and rec["dev"] is not None and abs(rec["dev"]) <= 30.0:
            # 6) 0x06 声明航向真值
            st = c.status()
            try:
                c.post("/calibrate", {"x": int(round(st.get("x") or 0)),
                                      "y": int(round(st.get("y") or 0)),
                                      "heading_deg": float(rec["h_true"])}, timeout=30)
                rec["calib_ok"] = True
            except Exception as exc:
                rec["calib_ok"] = False
                rec["calib_err"] = str(exc)[:80]
            # 7) 0x08 摆正到名义航向
            if rec.get("calib_ok") and no_move:
                rec["turn_ok"] = None
                rec["turn_skip"] = "no-move（底盘移动已注释）"
            elif rec.get("calib_ok"):
                try:
                    arr_before = (c.status().get("last_arrived") or {}).get("at", 0.0)
                    c.post("/turn", {"heading_deg": nominal}, timeout=30)
                    ev, _ = wait_new(c, "last_arrived", arr_before, 60)
                    rec["turn_reason"] = (ev or {}).get("reason")
                    rec["turn_ok"] = bool(rec["turn_reason"] == 1)
                except Exception as exc:
                    rec["turn_ok"] = False
                    rec["turn_err"] = str(exc)[:80]
                h_after = c.status().get("heading_deg")
                rec["h_after"] = h_after
                rec["h_after_err"] = (round(norm180((h_after or 0) - nominal), 2)
                                      if h_after is not None else None)
        else:
            rec["calib_ok"] = False
            if rec.get("meas_ok"):
                rec["calib_skip"] = "dev>%.1f" % abs(rec.get("dev") or 0)
    rec["lift_after"] = _lift()
    rec["total_s"] = round(time.time() - t_start, 2)
    log("  lift: start=%s obs=%s 16=%s 20=%s 17=%s end=%s" % (
        rec.get("lift_start"), rec.get("lift_after_obs"), rec.get("lift_after_16"),
        rec.get("lift_after_20"), rec.get("lift_after_20"), rec.get("lift_after")))
    log("  e=%s h_true=%s dev=%s h_after_err=%s total=%.1fs" % (
        rec.get("e_deg"), rec.get("h_true"), rec.get("dev"),
        rec.get("h_after_err"), rec["total_s"]))
    return rec


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="maixcam-714d.local")
    ap.add_argument("--visits", default="5,4")
    ap.add_argument("--rounds", type=int, default=14)
    ap.add_argument("--speed", type=int, default=1000)
    ap.add_argument("--out", default=None)
    ap.add_argument("--no-move", action="store_true",
                    help="跳过所有底盘移动（goto 与 0x08 转向），只跑臂/视觉/量测全流程")
    ap.add_argument("--no-goto", action="store_true",
                    help="跳过 /goto_station（不动底盘），保留 arm_observe→0x16→0x20→0x17→0x06→0x08 全流程")
    ap.add_argument("--position-only", action="store_true",
                    help="只做 goto+arm_observe+0x16（跳过 0x20/0x17/0x06/0x08，避开扫描深降）")
    a = ap.parse_args()
    order = [int(x) for x in a.visits.split(",") if x.strip()]
    c = C(a.host)
    dup = io.open(os.devnull, "w", encoding="utf-8")

    def log(msg):
        line = "[ilc_min] " + msg
        print(line, flush=True)

    log("visits=%s rounds=%d speed=%d" % (order, a.rounds, a.speed))
    rows = []
    for r in range(1, a.rounds + 1):
        for sid in order:
            log("=== round %d / station %s ===" % (r, NAMES.get(sid, sid)))
            try:
                rec = visit(c, sid, a.speed, log, a.position_only, a.no_goto, a.no_move)
            except Exception as exc:
                rec = {"sid": sid, "fatal": str(exc)[:120], "round": r}
                log("FATAL %s" % rec["fatal"])
            rec["round"] = r
            rows.append(rec)
    out = a.out or ("temp/landing/evidence/ilc_min_%s.json" % time.strftime("%Y%m%dT%H%M%S"))
    os.makedirs(os.path.dirname(out), exist_ok=True)
    io.open(out, "w", encoding="utf-8").write(json.dumps(rows, ensure_ascii=False, indent=1))
    log("saved %s (%d visits)" % (out, len(rows)))
    # 摘要
    ok = [x for x in rows if x.get("goto_ok") and x.get("align_code") == 0]
    meas = [x for x in rows if x.get("meas_ok")]
    turn = [x for x in rows if x.get("turn_ok")]
    log("SUMMARY visits=%d align_ok=%d meas_ok=%d turn_ok=%d" % (
        len(rows), len(ok), len(meas), len(turn)))


if __name__ == "__main__":
    main()

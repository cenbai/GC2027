#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""直行/蟹行误差测量：粗加工(1200,2050) -> 蟹行(1200,1200) -> 直行暂存(350,1200)
-> 直行回(1200,1200) -> 蟹行回粗加工；两端 0x16 测量并重锚。

只记录 odom 位移误差 + 两端 0x16 残差，看每轮是否收敛；不强行拆分直行/蟹行。
十字区内不转向。实跑需 --yes。
"""
import argparse, csv, json, os, re, socket, sys, time, urllib.error, urllib.request

try:
    sys.stdout.reconfigure(encoding="utf-8")
except Exception:
    pass


class C:
    def __init__(self, host):
        # .local 的 mDNS 解析每次 HTTP 请求会多 ~2s；只解析一次，后续用 IP。
        host_only = host.split(":", 1)[0]
        try:
            ip = socket.gethostbyname(host_only)
        except Exception:
            ip = host_only
        self.base = "http://%s:8080" % ip
        self.op = urllib.request.build_opener(urllib.request.ProxyHandler({}))

    def _req(self, path, data=None, timeout=60):
        if data is None:
            return json.loads(self.op.open(self.base + path, timeout=timeout).read())
        req = urllib.request.Request(self.base + path, data=json.dumps(data).encode(),
                                     headers={"Content-Type": "application/json"},
                                     method="POST")
        return json.loads(self.op.open(req, timeout=timeout).read())

    def get(self, path, timeout=20):
        return self._req(path, None, timeout)

    def post(self, path, body, timeout=180):
        t0 = time.time()
        while True:
            try:
                return self._req(path, body, timeout)
            except urllib.error.HTTPError as exc:
                if exc.code == 409 and time.time() - t0 < 120:
                    time.sleep(1.0)
                    continue
                raise
            except urllib.error.URLError:
                if time.time() - t0 < 120:
                    time.sleep(1.0)
                    continue
                raise

    def status(self):
        return self.get("/status")


def norm180(a):
    while a > 180.0:
        a -= 360.0
    while a <= -180.0:
        a += 360.0
    return a


def pose(c):
    s = c.status()
    return {"x": s.get("x"), "y": s.get("y"), "h": s.get("heading_deg"),
            "calibrated": s.get("calibrated")}


def wait_station_align(c, before_at, timeout=45):
    t0 = time.time()
    while time.time() - t0 < timeout:
        sa = c.status().get("station_align")
        if isinstance(sa, dict) and float(sa.get("at") or 0) > float(before_at or 0):
            return sa
        time.sleep(0.05)
    return None


def wait_event(c, key, before_at, timeout=45):
    t0 = time.time()
    while time.time() - t0 < timeout:
        ev = c.status().get(key)
        if isinstance(ev, dict) and float(ev.get("at") or 0) > float(before_at or 0):
            return ev
        time.sleep(0.05)
    return None


def wait_arrived(c, before_at, timeout=45):
    return wait_event(c, "last_arrived", before_at, timeout)


def rawlog(c, n=200):
    try:
        return c.get("/rawlog?n=%d" % n, 10).get("lines") or []
    except Exception:
        return []


def parse_st(c, max_age=15.0):
    """取固件 [ST] 行（0x17 的 e/h_true 真值），与 script/measure.py 同口径。"""
    for ln in reversed(rawlog(c)):
        txt = ln.get("text", "")
        if "[ST] psi=" in txt and float(ln.get("age_s", 999)) <= max_age:
            m = {}
            for kv in re.findall(r"(\w+)=(-?[0-9.]+)", txt):
                m[kv[0]] = float(kv[1])
            return m
    return None


def wait_arm_idle(c, timeout=20.0):
    """等两轴 busy 清零（0x28 回读）；避免下一条命令与 0x20 扫描/0x17 重叠。"""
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


def move_step(c, tx, ty, speed, label, rec):
    before = pose(c)
    t0 = time.time()
    r = c.post("/goto", {"zone": 2, "reset": False, "speed": speed,
                         "steps": [{"move": [tx, ty]}]}, timeout=240)
    step = ((r or {}).get("steps") or [{}])[0]
    after = pose(c)
    item = dict(rec, seg=label, kind="MOVE", tx=tx, ty=ty,
                start=before, end=after, elapsed_s=round(time.time() - t0, 3),
                reason=step.get("reason"), ok=(step.get("reason") == 0),
                bridge_err_mm=step.get("err_mm"))
    item["cmd_dx"] = round(tx - (before["x"] or 0), 2)
    item["cmd_dy"] = round(ty - (before["y"] or 0), 2)
    item["odom_dx"] = round((after["x"] or 0) - (before["x"] or 0), 2)
    item["odom_dy"] = round((after["y"] or 0) - (before["y"] or 0), 2)
    item["err_x"] = round(item["odom_dx"] - item["cmd_dx"], 2)
    item["err_y"] = round(item["odom_dy"] - item["cmd_dy"], 2)
    print("[%s] cmd=(%.1f,%.1f) odom=(%.1f,%.1f) err=(%.1f,%.1f) %.2fs reason=%s"
          % (label, item["cmd_dx"], item["cmd_dy"], item["odom_dx"], item["odom_dy"],
             item["err_x"], item["err_y"], item["elapsed_s"], item["reason"]), flush=True)
    return item


def turn_step(c, heading, label, rec):
    before = pose(c)
    t0 = time.time()
    r = c.post("/goto", {"zone": 2, "reset": False,
                         "steps": [{"turn": heading}]}, timeout=120)
    step = ((r or {}).get("steps") or [{}])[0]
    after = pose(c)
    item = dict(rec, seg=label, kind="TURN", target_h=heading,
                start=before, end=after, elapsed_s=round(time.time() - t0, 3),
                reason=step.get("reason"), ok=(step.get("reason") in (0, 1)),
                bridge_err_deg=step.get("err_deg"))
    item["cmd_dh"] = round(norm180(heading - (before["h"] or 0)), 2)
    item["odom_dh"] = round(norm180((after["h"] or 0) - (before["h"] or 0)), 2)
    item["err_h"] = round(norm180(item["odom_dh"] - item["cmd_dh"]), 2)
    print("[%s] TURN %.1f° err=%.2f %.2fs reason=%s"
          % (label, heading, item["err_h"], item["elapsed_s"], item["reason"]), flush=True)
    return item


def align_reanchor(c, x, y, h, label, rec):
    """arm_observe → 0x16 → 0x20 → 0x17 → 0x06 → 0x08（与 script/measure.py 同序同口径）。

    0x20/0x17 不以 0x16 成功为前提：位置精定位失败只放弃位置重锚，
    航向仍按 0x17 量测；只有 h_true 与 Map 航向差 ≤30° 才写 0x06（measure.py 的 dev 门）。
    """
    item = dict(rec, seg=label, kind="ALIGN", code=None, iters=None,
                df0_mm=None, dr0_mm=None, locate_ok=False, heading_cal=False,
                h_true=None, h_err=None, dev=None, meas_src=None,
                reanchored=False, reanchor_mode=None, turn_ok=None)
    try:
        c.post("/arm_observe", {}, timeout=90)
    except Exception as exc:
        print("[%s] arm_observe 失败：%s" % (label, exc), flush=True)

    # 1) 0x16 位置精定位
    before = (c.status().get("station_align") or {}).get("at", 0.0)
    try:
        c.post("/align_station", {"op": 0}, timeout=30)
    except Exception as exc:
        print("[%s] align_station 失败：%s" % (label, exc), flush=True)
    sa = wait_station_align(c, before, 45) or {}
    item.update(code=sa.get("code"), iters=sa.get("iters"),
                df0_mm=sa.get("df0_mm"), dr0_mm=sa.get("dr0_mm"))
    print("[%s] 0x16 code=%s df0=%s dr0=%s iters=%s"
          % (label, item["code"], item["df0_mm"], item["dr0_mm"], item["iters"]), flush=True)

    # 2) 0x20 三环定位（不看 0x16 结果，measure.py 同序）
    ar_before = (c.status().get("action_result") or {}).get("at", 0.0)
    try:
        c.post("/locate_start", {"ring_no": 0, "action": 8}, timeout=30)
        ev = wait_event(c, "action_result", ar_before, 245) or {}
        wait_arm_idle(c, 20.0)
        item["locate_ok"] = bool(ev.get("action") == 8 and ev.get("result") == 0)
    except Exception as exc:
        print("[%s] 0x20 失败：%s" % (label, exc), flush=True)

    # 3) 0x17 航向量测：[ST] 行优先，0x3E（turnmeas.dpsi）兜底
    if item["locate_ok"]:
        tm_before = (c.status().get("turnmeas") or {}).get("at", 0.0)
        arr_before = (c.status().get("last_arrived") or {}).get("at", 0.0)
        try:
            c.post("/station_heading", {"heading_deg": h}, timeout=30)
            arr = wait_arrived(c, arr_before, 40) or {}
            tm = wait_event(c, "turnmeas", tm_before, 40) or {}
            wait_arm_idle(c, 10.0)
            stl = parse_st(c)
            for _ in range(20):          # [ST] 行可能晚到：短轮询补一次
                if stl or arr.get("reason") != 0:
                    break
                time.sleep(0.2)
                stl = parse_st(c)
            e = None
            if stl:
                e = stl.get("e")
                item["h_true"] = stl.get("h_true")
            if item["h_true"] is None and tm.get("dpsi_deg") is not None:
                e = float(tm["dpsi_deg"])
                item["h_true"] = norm180(h + e)
                item["meas_src"] = "turnmeas"
            if arr.get("reason") == 0 and item["h_true"] is not None:
                item["h_err"] = round(float(e), 3) if e is not None else None
                item["h_true"] = round(float(item["h_true"]), 3)
                item["heading_cal"] = True
            else:
                print("[%s] 0x17 reason=%s" % (label, arr.get("reason")), flush=True)
        except Exception as exc:
            print("[%s] 0x17 失败：%s" % (label, exc), flush=True)

    h_now = c.status().get("heading_deg")
    if item["h_true"] is not None and h_now is not None:
        item["dev"] = round(norm180(item["h_true"] - h_now), 3)
    head_ok = bool(item["heading_cal"] and item["dev"] is not None
                   and abs(item["dev"]) <= 30.0)

    # 4) 0x06 重锚：位置只在 0x16 成功时写名义 x/y；航向只在 0x17 成功且 dev≤30° 时写
    st = c.status()
    xw, yw = (x, y) if item["code"] == 0 else (st.get("x"), st.get("y"))
    try:
        if item["code"] == 0 and head_ok:
            c.post("/calibrate", {"x": x, "y": y, "heading_deg": item["h_true"]}, timeout=30)
            item["reanchor_mode"] = "pos+heading"
        elif item["code"] == 0:
            c.post("/calibrate", {"x": x, "y": y}, timeout=30)     # 2 参数：只锚位置
            item["reanchor_mode"] = "pos-only"
        elif head_ok:
            c.post("/calibrate", {"x": xw, "y": yw, "heading_deg": item["h_true"]}, timeout=30)
            item["reanchor_mode"] = "heading-only"
        item["reanchored"] = item["reanchor_mode"] is not None
        if item["reanchored"]:
            print("[%s] 重锚 %s (%.0f,%.0f,%.1f°)"
                  % (label, item["reanchor_mode"], xw or 0, yw or 0,
                     item["h_true"] if head_ok else (h_now or 0)), flush=True)
        else:
            print("[%s] 0x16/0x17 均不可用：不改 Map" % label, flush=True)
        # 5) 0x08 摆到名义航向
        if head_ok and abs(norm180(item["h_true"] - h)) > 0.1:
            arr2 = (c.status().get("last_arrived") or {}).get("at", 0.0)
            c.post("/turn", {"heading_deg": h}, timeout=30)
            ev2 = wait_arrived(c, arr2, 45) or {}
            item["turn_ok"] = bool(ev2.get("reason") == 1)
    except Exception as exc:
        print("[%s] 重锚失败：%s" % (label, exc), flush=True)
    print("[%s] heading: 0x17=%s h_true=%s h_err=%s dev=%s turn_ok=%s"
          % (label, item["heading_cal"], item["h_true"], item["h_err"],
             item["dev"], item["turn_ok"]), flush=True)
    return item


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="maixcam-714d.local")
    ap.add_argument("--speed", type=int, default=600)
    ap.add_argument("--rounds", type=int, default=1)
    ap.add_argument("--out", default=None)
    ap.add_argument("--yes", action="store_true")
    a = ap.parse_args()
    c = C(a.host)
    if not a.yes:
        print("未加 --yes：只预检。", json.dumps(pose(c), ensure_ascii=False))
        return 0
    rows = []
    out = a.out or ("temp/landing/evidence/straight_crab_%s.json"
                    % time.strftime("%Y%m%dT%H%M%S"))
    csv_path = out[:-5] + ".csv"
    keys = ["round", "seg", "kind", "ok", "reason", "elapsed_s", "cmd_dx", "cmd_dy",
            "odom_dx", "odom_dy", "err_x", "err_y", "cmd_dh", "odom_dh", "err_h",
            "code", "df0_mm", "dr0_mm", "iters", "reanchored", "reanchor_mode",
            "locate_ok", "heading_cal", "h_true", "h_err", "dev", "meas_src",
            "turn_ok", "fatal"]

    def save():
        """每一步后落盘：即使后续中断也不丢已测轮次（脚本自身无重试判据）。"""
        os.makedirs(os.path.dirname(out), exist_ok=True)
        with open(out, "w", encoding="utf-8") as f:
            json.dump(rows, f, ensure_ascii=False, indent=1)
        with open(csv_path, "w", encoding="utf-8", newline="") as f:
            w = csv.DictWriter(f, fieldnames=keys, extrasaction="ignore")
            w.writeheader()
            for x in rows:
                w.writerow(x)

    for rnd in range(1, a.rounds + 1):
        rec = {"round": rnd}
        boot0 = (c.status().get("boot") or {}).get("at")

        def add(item):
            rows.append(item)
            save()
            # ESP32 POR 会把 Map 打回上电播种位姿；检测到就停跑，避免用错位姿继续走。
            boot = (c.status().get("boot") or {}).get("at")
            if boot and boot0 and float(boot) > float(boot0) + 0.5:
                raise RuntimeError("ESP32 复位（boot.at 变新）")
            return item

        def need(item):
            # 平移/转向失败后车不在预期位置，继续下一轮会从错误位姿出发：停跑并保全数据。
            if item.get("kind") in ("MOVE", "TURN") and not item.get("ok"):
                raise RuntimeError("%s 失败 reason=%s" % (item.get("seg"), item.get("reason")))
            return item

        try:
            # 起点：粗加工，车头朝东 0°，重锚基准
            c.post("/calibrate", {"x": 1200, "y": 2050, "heading_deg": 0}, timeout=30)
            add(align_reanchor(c, 1200, 2050, 0, "rough_start", rec))
            # 保持朝东：先蟹行（纯 -Y）到 (1200,1200)
            need(add(move_step(c, 1200, 1200, a.speed, "crab_out", rec)))
            # 保持朝东：直行（纯 -X，倒着走）到暂存 (350,1200)
            need(add(move_step(c, 350, 1200, a.speed, "straight_out", rec)))
            # 站端顺时针 90°，车头朝南 90°
            need(add(turn_step(c, 90, "turn_at_temp", rec)))
            # 朝南站姿下测量并重锚
            add(align_reanchor(c, 350, 1200, 90, "temp", rec))
            # 返程：先在暂存站端转回朝东 0°，原路反向返回
            need(add(turn_step(c, 0, "turn_back_east_at_temp", rec)))
            # 直行回 (1200,1200)（朝东，纯 +X）
            need(add(move_step(c, 1200, 1200, a.speed, "straight_back", rec)))
            # 蟹行回粗加工 (1200,2050)（朝东，纯 +Y）
            need(add(move_step(c, 1200, 2050, a.speed, "crab_back", rec)))
            add(align_reanchor(c, 1200, 2050, 0, "rough_end", rec))
        except Exception as exc:
            print("STOP round %d: %s" % (rnd, exc), flush=True)
            rows.append({"round": rnd, "seg": "fatal", "kind": "FATAL",
                         "fatal": str(exc)[:200]})
            save()
            break

    save()
    print("saved", out, csv_path, flush=True)
    for rnd in range(1, a.rounds + 1):
        rs = [x for x in rows if x.get("round") == rnd]
        for x in rs:
            if x.get("kind") == "MOVE":
                print("SUMMARY r%d %-12s err=(%.1f,%.1f)" %
                      (rnd, x["seg"], x["err_x"], x["err_y"]), flush=True)
            elif x.get("kind") == "ALIGN":
                print("SUMMARY r%d %-12s 0x16 code=%s df0=%s dr0=%s heading=%s dev=%s" %
                      (rnd, x["seg"], x["code"], x["df0_mm"], x["dr0_mm"],
                       x["heading_cal"], x["dev"]), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""直行/蟹行误差测量：粗加工(1200,2050) -> 蟹行(1200,1200) -> 直行暂存(350,1200)
-> 直行回(1200,1200) -> 蟹行回粗加工；两端 0x16 测量并重锚。

只记录 odom 位移误差 + 两端 0x16 残差，看每轮是否收敛；不强行拆分直行/蟹行。
十字区内不转向。实跑需 --yes。
"""
import argparse, csv, json, os, sys, time, urllib.error, urllib.request

try:
    sys.stdout.reconfigure(encoding="utf-8")
except Exception:
    pass


class C:
    def __init__(self, host):
        self.base = "http://%s:8080" % host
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
    try:
        c.post("/arm_observe", {}, timeout=90)
    except Exception as exc:
        print("[%s] arm_observe 失败：%s" % (label, exc), flush=True)
    before = (c.status().get("station_align") or {}).get("at", 0.0)
    try:
        c.post("/align_station", {"op": 0}, timeout=30)
    except Exception as exc:
        print("[%s] align_station 失败：%s" % (label, exc), flush=True)
    sa = wait_station_align(c, before, 45) or {}
    item = dict(rec, seg=label, kind="ALIGN", code=sa.get("code"),
                iters=sa.get("iters"), df0_mm=sa.get("df0_mm"),
                dr0_mm=sa.get("dr0_mm"), reanchored=False)
    print("[%s] 0x16 code=%s df0=%s dr0=%s iters=%s"
          % (label, item["code"], item["df0_mm"], item["dr0_mm"], item["iters"]), flush=True)
    if sa.get("code") == 0:
        try:
            c.post("/calibrate", {"x": x, "y": y, "heading_deg": h}, timeout=30)
            item["reanchored"] = True
            print("[%s] 重锚 (%.0f,%.0f,%.1f°)" % (label, x, y, h), flush=True)
        except Exception as exc:
            print("[%s] 重锚失败：%s" % (label, exc), flush=True)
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
    for rnd in range(1, a.rounds + 1):
        rec = {"round": rnd}
        c.post("/calibrate", {"x": 1200, "y": 2050, "heading_deg": 0}, timeout=30)
        rows.append(align_reanchor(c, 1200, 2050, 0, "rough_start", rec))
        rows.append(turn_step(c, 180, "turn_at_rough", rec))
        rows.append(move_step(c, 1200, 1200, a.speed, "crab_out", rec))
        rows.append(move_step(c, 350, 1200, a.speed, "straight_out", rec))
        rows.append(align_reanchor(c, 350, 1200, 90, "temp", rec))
        rows.append(turn_step(c, 0, "turn_at_temp", rec))
        rows.append(move_step(c, 1200, 1200, a.speed, "straight_back", rec))
        rows.append(move_step(c, 1200, 2050, a.speed, "crab_back", rec))
        rows.append(align_reanchor(c, 1200, 2050, 0, "rough_end", rec))

    out = a.out or ("temp/landing/evidence/straight_crab_%s.json"
                    % time.strftime("%Y%m%dT%H%M%S"))
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, "w", encoding="utf-8") as f:
        json.dump(rows, f, ensure_ascii=False, indent=1)
    csv_path = out[:-5] + ".csv"
    keys = ["round", "seg", "kind", "ok", "reason", "elapsed_s", "cmd_dx", "cmd_dy",
            "odom_dx", "odom_dy", "err_x", "err_y", "cmd_dh", "odom_dh", "err_h",
            "code", "df0_mm", "dr0_mm", "iters", "reanchored"]
    with open(csv_path, "w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys, extrasaction="ignore")
        w.writeheader()
        for x in rows:
            w.writerow(x)
    print("saved", out, csv_path, flush=True)
    for rnd in range(1, a.rounds + 1):
        rs = [x for x in rows if x.get("round") == rnd]
        for x in rs:
            if x.get("kind") == "MOVE":
                print("SUMMARY r%d %-12s err=(%.1f,%.1f)" %
                      (rnd, x["seg"], x["err_x"], x["err_y"]), flush=True)
            elif x.get("kind") == "ALIGN":
                print("SUMMARY r%d %-12s 0x16 code=%s df0=%s dr0=%s" %
                      (rnd, x["seg"], x["code"], x["df0_mm"], x["dr0_mm"]), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())

# -*- coding: utf-8 -*-
"""口字形单圈 —— 走**调试执行**接口 POST /goto（启停区必须显式传入）。

调试通路：绝对坐标 steps 只在 /goto 上走（0x07/0x08）；赛时执行链是 POST /run {zone}
（桥只发站点序列 0x1A），不用于这种自由坐标跑图。

用法：
    python script/square_lap.py <启停区> [--side 400] [--host maixcam-714d.local] [--dry]
      <启停区>  必填：1 或 2 —— 小车【当前所在】的启停区（决定 /goto 入口重置的坐标基准）
      --side    方框边长 mm（默认 400）
      --dry     只做路径自检（边界/闭合），不发送任何命令

跑圈前后位姿状态不变 —— 由三层保证：
  1) /goto 入口自动重置（航向+odom）：起点被明确定义为"启停区中心 + 发车朝向 180°"；
  2) 路径闭环：4 条等长边首尾相接 + 4 个 90° 转角（第 4 个转角把航向带回 180°）
     → 终点 = 起点（位置 + 航向）；
  3) 脚本跑完做闭合校验（位置/航向），超阈值判 FAIL 并如实报告。

步序固定为 [走, 转] × 4 = 4 走 + 4 转，且每个转角都是 90°：起点就在方框顶点上、
车头朝向本身就是首边方向（西），所以第一步是"走"而不是"转"——不需要多余的
摆正动作，也不需要末步回正动作。

方向自动选：首边固定朝西，两个候选是"4 个转角都 -90°（方框朝南铺开）"与
"4 个转角都 +90°（方框朝北铺开）"，挑"四条边全部落在场地内（留 MARGIN 余量）"的那个。
"""
import argparse
import json
import math
import os
import sys
import time
import urllib.error
import urllib.request

# 桥地址默认走设备名（maixcam-xxxx.local）。系统代理（如 Clash）只对纯 IP 放行，
# 对 .local 主机名不放行，会把请求转给代理得到 502 —— 所以本文件一律直连。
_OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))

FIELD = 2400.0          # 场地尺寸（mm）
MARGIN = 50.0           # 落点距场地边界的最小余量（mm）
ZONES = {1: (2250, 150), 2: (2250, 2250)}   # 启停区中心（docs/06 §2.2）
HEADING0 = 180.0        # 发车朝向：车头朝西（MAP_HEADING_DEG）
POS_TOL_MM = 40.0       # 闭合判据：位置（历史实测 12~26mm）
YAW_TOL_DEG = 0.5       # 闭合判据：航向
# 桥地址默认值：MAIXCAM_IP 环境变量优先，否则用设备名（系统 mDNS 解析，IP 漂了也不影响）
DEFAULT_HOST = os.environ.get("MAIXCAM_IP",
                              os.environ.get("MAIXCAM_CHASSIS_HOST", "maixcam-714d") + ".local")

API = ""


def norm180(a):
    return (a + 180.0) % 360.0 - 180.0


def norm360(a):
    return a % 360.0


def in_field(p):
    return MARGIN <= p[0] <= FIELD - MARGIN and MARGIN <= p[1] <= FIELD - MARGIN


def build_square(zone, side):
    """返回 (steps, waypoints, 选中说明, 被否候选)。steps 即 POST /goto 的 steps。

    口字形 = 4 条边（move）+ 4 个 90° 转角（turn），步序 [走, 转] × 4：
      首边 = 发车朝向（180°，朝西）→ 第一步直接走，先不转；
      每到一个顶点转 dstep(±90°)，第 4 个转角把航向带回 180° → 终点 = 起点。
    """
    x0, y0 = ZONES[zone]
    start = (float(x0), float(y0))
    cands = []
    for dstep, name in ((-90.0, "转角-90°(方框朝南铺开)"),
                        (90.0, "转角+90°(方框朝北铺开)")):
        heads = [norm360(HEADING0 + dstep * i) for i in range(4)]
        pts = [start]
        cur = start
        for h in heads:
            cur = (cur[0] + math.cos(math.radians(h)) * side,
                   cur[1] + math.sin(math.radians(h)) * side)
            pts.append((round(cur[0], 3), round(cur[1], 3)))
        # 自检：四条边朝向必须两两相差 ±90°（口字形的定义，防以后改坏）
        for a, b in zip(heads, heads[1:] + heads[:1]):
            d = norm180(b - a)
            if abs(abs(d) - 90.0) > 1e-9:
                raise SystemExit("内部错误：转角不是 90°（%r -> %r）" % (a, b))
        cands.append({"dstep": dstep, "name": name, "heads": heads,
                      "waypoints": pts, "in_field": all(in_field(p) for p in pts)})
    valid = [c for c in cands if c["in_field"]]
    if not valid:
        raise SystemExit("两个方向都会出界，拒绝生成路径："
                         + repr([(c["name"], c["waypoints"]) for c in cands]))
    c = valid[0]
    steps = []
    for i in range(4):
        wp = c["waypoints"][i + 1]
        steps.append({"move": [int(round(wp[0])), int(round(wp[1]))]})   # 第 i+1 条边
        steps.append({"turn": c["heads"][(i + 1) % 4]})                  # 该顶点转角
    return steps, c["waypoints"], c["name"], [x for x in cands if not x["in_field"]]


def http_post(path, body, timeout=300):
    req = urllib.request.Request(API + path, data=json.dumps(body).encode(),
                                 headers={"Content-Type": "application/json"})
    try:
        with _OPENER.open(req, timeout=timeout) as r:
            return r.status, json.loads(r.read().decode())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read().decode())


def http_get(path, timeout=8):
    return json.loads(_OPENER.open(API + path, timeout=timeout).read().decode())


def main():
    global API
    ap = argparse.ArgumentParser(description="口字形单圈（走 POST /goto 调试执行接口）")
    ap.add_argument("zone", type=int, help="小车当前所在启停区：1 或 2（必填）")
    ap.add_argument("--side", type=int, default=400,
                    help="方框边长 mm（默认 400；全场地口字形约 2100）")
    ap.add_argument("--host", default=DEFAULT_HOST,
                    help="桥地址（默认 %s；设备名走 mDNS，IP 变了不用改）" % DEFAULT_HOST)
    ap.add_argument("--dry", action="store_true", help="只自检，不发命令")
    a = ap.parse_args()
    API = "http://%s:8080" % a.host

    if a.zone not in ZONES:
        raise SystemExit("启停区只能是 1 或 2，得到 %r" % a.zone)
    if a.side <= 0 or a.side > 2200:
        raise SystemExit("边长需在 1~2200mm（默认 400；全场地口字形约 2100）")

    steps, wps, name, rejected = build_square(a.zone, a.side)
    x0, y0 = ZONES[a.zone]
    n_move = sum(1 for s in steps if "move" in s)
    n_turn = sum(1 for s in steps if "turn" in s)
    if n_move != 4 or n_turn != 4:
        raise SystemExit("步序不是 4 走 4 转（得到 %d 走 %d 转），拒绝执行"
                         % (n_move, n_turn))
    print("口字形: 启停区%d 起点=(%d,%d) 发车朝向=%.0f° 边长=%dmm" % (
        a.zone, x0, y0, HEADING0, a.side))
    print("方向: %s   （被否: %s）" % (name, [r["name"] + repr(r["waypoints"]) for r in rejected]))
    for i, p in enumerate(wps):
        print("   P%d = (%7.1f, %7.1f)%s" % (
            i, p[0], p[1], "   <- 回到起点" if i == len(wps) - 1 else ""))
    closed = abs(wps[-1][0] - wps[0][0]) < 1e-6 and abs(wps[-1][1] - wps[0][1]) < 1e-6
    print("闭环自检: 终点-起点=(%+.3f,%+.3f) %s" % (
        wps[-1][0] - wps[0][0], wps[-1][1] - wps[0][1], "闭合" if closed else "不闭合!"))
    print("边界自检: 全部余量>=%.0fmm %s" % (
        MARGIN, "通过" if all(in_field(p) for p in wps) else "失败"))
    print("步序: %d 走 + %d 转（口字形 = 4 条边 + 4 个 90° 转角）" % (n_move, n_turn))
    print("steps(%d): %s" % (len(steps), steps))
    if not closed:
        raise SystemExit("路径不自闭环，拒绝执行")
    if a.dry:
        print("")
        print("[dry] 仅自检，未发送任何命令。")
        return 0

    pre = http_get("/status")
    print("")
    print("跑圈前(未重置): x=%d y=%d yaw=%.2f calib=%s" % (
        pre["x"], pre["y"], pre["heading_deg"], pre["calibrated"]))
    t0 = time.time()
    st, body = http_post("/goto", {"zone": a.zone, "steps": steps})
    print("POST /goto -> HTTP %s  用时 %.1fs" % (st, time.time() - t0))
    r = body.get("reset") or {}
    if r:
        rb = r.get("readback", {})
        print("入口重置: 标的(%d,%d,%.1f°) 回读(%d,%d,%.2f°) err=%.3f°" % (
            r["zone_x"], r["zone_y"], r["heading_deg"],
            rb.get("x", -1), rb.get("y", -1), rb.get("heading_deg", 0), r["heading_err_deg"]))
    for s in (body.get("steps") or []):
        if s["kind"] == "turn":
            print("  步%2d TURN %7.2f° -> %7.2f° 偏差%+6.2f° %5.1fs reason=%s" % (
                s["i"], s["target"], s["heading_deg"], s["err_deg"], s["dt_s"], s["reason"]))
        else:
            print("  步%2d MOVE (%4d,%4d) -> (%4d,%4d) 差%5.1fmm %5.1fs reason=%s" % (
                s["i"], s["target"][0], s["target"][1], s["x"], s["y"],
                s["err_mm"], s["dt_s"], s["reason"]))
    if not body.get("ok"):
        print("!! 序列失败: 第 %s 步  %s" % (body.get("failed_step"), body.get("error")))

    fin = http_get("/status")
    dpos = math.hypot(fin["x"] - x0, fin["y"] - y0)
    dyaw = norm180(fin["heading_deg"] - HEADING0)
    ok = bool(body.get("ok")) and dpos <= POS_TOL_MM and abs(dyaw) <= YAW_TOL_DEG
    print("")
    print("跑圈后: x=%d y=%d yaw=%.2f" % (fin["x"], fin["y"], fin["heading_deg"]))
    print("闭合校验: 位置差 %.1fmm(<=%.0f)  航向差 %+.2f°(<=%.1f)  -> %s" % (
        dpos, POS_TOL_MM, dyaw, YAW_TOL_DEG,
        "PASS 前后状态一致" if ok else "FAIL 前后状态不一致"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())

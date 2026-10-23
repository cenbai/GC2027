# -*- coding: utf-8 -*-
"""纯顺时针 N 圈测试：全 +90°，收尾转向一致（每圈 [90,180,270,0]，末步 270→0 仍 +90°）。
用法：python script/rotate_cw.py [circles]
依赖：底盘调试桥（已标定），地址默认走设备名，IP 变了也不用改

桥地址解析：环境变量 MAIXCAM_IP > 环境变量 MAIXCAM_CHASSIS_HOST 指定的设备名
（默认 maixcam-714d.local）。要查当前 IP：
  python .agents/skills/maixcam-ssh/scripts/maixcam_ssh.py discover --role chassis
"""
import json
import os
import sys
import time
import urllib.request

API = "http://%s:8080" % os.environ.get(
    "MAIXCAM_IP",
    os.environ.get("MAIXCAM_CHASSIS_HOST", "maixcam-714d") + ".local")
# 直连 opener：系统代理只对纯 IP 放行，对 .local 会转给代理得到 502
_OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))
CW = [90, 180, 270, 0]          # +90°×4 顺时针一圈（收尾一致）
CIRCLES = int(sys.argv[1]) if len(sys.argv) > 1 else 5


def get_status():
    r = _OPENER.open(API + "/status", timeout=8)
    return json.loads(r.read().decode("utf-8", "replace"))


def post(path, d):
    req = urllib.request.Request(
        API + path,
        data=json.dumps(d).encode(),
        headers={"Content-Type": "application/json"},
    )
    return json.loads(_OPENER.open(req, timeout=8).read().decode("utf-8", "replace"))


def norm180(a):
    return (a + 180) % 360 - 180


def turn_to(target_deg, timeout_s=30):
    post("/turn", {"heading_deg": target_deg})
    t0 = time.time()
    while time.time() - t0 < timeout_s:
        time.sleep(0.4)
        s = get_status()
        if not s["moving"] and s.get("last_arrived"):
            return s["heading_deg"], s["last_arrived"], time.time() - t0
    s = get_status()
    return s["heading_deg"], s.get("last_arrived"), time.time() - t0


def main():
    start = get_status()
    if not start.get("calibrated"):
        print("FATAL: 未标定（calibrated=false），拒绝执行")
        return 1
    s0_h = start["heading_deg"]
    print("起始: heading=%.2f x=%d y=%d moving=%s" % (s0_h, start["x"], start["y"], start["moving"]))
    print("测试: 纯顺时针 %d 圈（%d×90° = %d° 轮转总角，收尾转向一致）"
          % (CIRCLES, CIRCLES * 4, CIRCLES * 360))
    print("期望: 净转 +%d° → 最终航向 = 起始航向" % (CIRCLES * 360))
    print()

    for c in range(1, CIRCLES + 1):
        a = get_status()["heading_deg"]
        print("===== CW 圈 %d =====" % c)
        for i, tgt in enumerate(CW, 1):
            h, arr, dt = turn_to(tgt)
            err = norm180(h - tgt)
            print("  步%d 目标%3d° -> 到达%7.2f° (偏差%+.2f°) 用时%.1fs reason=%s"
                  % (i, tgt, h, err, dt, (arr or {}).get("reason")))
            time.sleep(0.3)
        b = get_status()["heading_deg"]
        closure = norm180(b - a)
        s = get_status()
        print("  CW 圈%d 闭合: 起点%.2f° -> 终点%.2f°（闭合%+.2f°）位置(%d,%d)"
              % (c, a, b, closure, s["x"], s["y"]))
        print()

    final = get_status()
    dfinal = norm180(final["heading_deg"] - s0_h)
    print("===== 完成 =====")
    print("起始航向: %.2f°  最终航向: %.2f°（差 %+.2f°，期望 ±0）" % (s0_h, final["heading_deg"], dfinal))
    print("最终: x=%d y=%d" % (final["x"], final["y"]))
    print(">>> 判据：实机量车头物理朝向 = 起始朝向（odom 自洽不作数）")
    return 0


if __name__ == "__main__":
    sys.exit(main())

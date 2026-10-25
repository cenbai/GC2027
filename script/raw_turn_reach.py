# -*- coding: utf-8 -*-
"""原料区电动转盘：停靠点可达性核算（纯几何，不碰设备）。

用途：在**没有转盘实物**的情况下，先用已有的臂标定值算出
「车停在哪，转盘的 3 个工位里能有几个落在臂可达带内」，给出实机实测的搜索区间。
这不是标定工具，不产生任何要写进固件的参数——参数仍须实机实测（规范 §八）。

用法：
    python script/raw_turn_reach.py
    python script/raw_turn_reach.py --y 230 240 260

数据来源（唯一）：firmware/esp32-chassis/src/config/manip.h 的
  ARM_VIS_R0_MM / ARM_RING_D_SCALE / ARM_RING_D_OFFSET_MM / ARM_EXTEND_* 宏。
本脚本直接解析该头文件，**不复制常量**（改标定只改 manip.h，这里自动跟随）。

几何模型：
  可达半径带  R = R0 − (SCALE·d + OFFSET)，d ∈ [0, 伸缩可用行程]
  转盘        圆心 (1213, −70)、半径 150mm（命题：顶面 φ300，总高 80-100mm）
  物料        3 个、120° 均布在 r=150 的圆周上（命题：「物料中线呈 120° 夹角」）
  车体        300×300（半宽 150mm）
"""
import argparse
import math
import os
import re
import sys

# Windows 控制台默认 GBK：中文与 °/− 等字符会直接抛 UnicodeEncodeError。
# 回归脚本与正式工具统一按 UTF-8 输出（与 tests/host/run.py 同做法）。
try:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    sys.stderr.reconfigure(encoding="utf-8", errors="replace")
except Exception:
    pass

HERE = os.path.dirname(os.path.abspath(__file__))
MANIP_H = os.path.join(HERE, "..", "firmware", "esp32-chassis", "src", "config", "manip.h")

# 场地与转盘几何（来源：docs/跑图方案.md §2.2 场地几何表；命题表 2）
TURN_CX, TURN_CY, TURN_R = 1213.0, -70.0, 150.0
CAR_HALF = 150.0
TURN_SOUTH = TURN_CY + TURN_R          # 转盘南缘 y = 80
STATION_STEP_DEG = 120.0


def read_macros(path):
    """从 manip.h 解析 #define 数值宏（只取本脚本需要的几个）。"""
    want = {"ARM_VIS_R0_MM", "ARM_RING_D_SCALE", "ARM_RING_D_OFFSET_MM",
            "ARM_EXTEND_TRAVEL_COUNTS", "ARM_EXTEND_COUNTS_PER_MM",
            "ARM_EXTEND_SAFE_MARGIN_COUNTS"}
    got = {}
    pat = re.compile(r"^\s*#define\s+(\w+)\s+([-+0-9.eEfFuU()*/. ]+?)\s*(?://.*)?$")
    with open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
            m = pat.match(line)
            if not m or m.group(1) not in want:
                continue
            expr = m.group(2).replace("f", "").replace("F", "").replace("U", "").strip()
            try:
                got[m.group(1)] = eval(expr, {"__builtins__": {}}, {})   # 只含数字与四则
            except Exception:
                pass
    return got


def reach_band(mac):
    travel = mac["ARM_EXTEND_TRAVEL_COUNTS"] - mac["ARM_EXTEND_SAFE_MARGIN_COUNTS"]
    d_max = travel / mac["ARM_EXTEND_COUNTS_PER_MM"]
    r0, scale, off = mac["ARM_VIS_R0_MM"], mac["ARM_RING_D_SCALE"], mac["ARM_RING_D_OFFSET_MM"]
    return r0 - (scale * d_max + off), r0 - off


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


def angular_window(y_car, r_near, r_far):
    """车心固定在 (1200, y_car) 时，转盘圆周上"落在可达带内"的极角区间。

    工位极角 φ 以「转盘心 → 正南」为 0°、顺时针为正。物料到车心距离：
        D² = d0² + r² − 2·d0·r·cos(φ − φ0)
    其中 d0 = 车心到盘心距离，φ0 = 车心相对盘心的方向角（车在南侧 ⇒ φ0 ≈ 0）。
    D 随 |φ−φ0| 增大而增大 ⇒ 远限 R_FAR 给上限、近限 R_NEAR 给下限。
    """
    d0 = math.hypot(1200.0 - TURN_CX, y_car - TURN_CY)
    # φ0：从盘心指向车心的方向角（与工位极角同一口径：正南为 0°、顺时针为正）。
    # 车总在转盘南侧 ⇒ 该量的 dy 分量为正，算出的角即为工位口径下的相对方向。
    phi0 = math.degrees(math.atan2(1200.0 - TURN_CX, y_car - TURN_CY))

    def half_angle(r_band):
        c = (d0 * d0 + TURN_R * TURN_R - r_band * r_band) / (2.0 * d0 * TURN_R)
        if abs(c) <= 1.0:
            return math.degrees(math.acos(c))
        return 180.0 if (d0 + TURN_R <= r_band) else 0.0

    th_far = half_angle(r_far)                  # 远限：|Δφ| 超过它就太远
    th_near = 0.0
    if d0 - TURN_R < r_near:                    # 最近点比近限还近 ⇒ 有内圈盲区
        th_near = half_angle(r_near)
    return d0, phi0, th_near, th_far


def count_reachable(phi_abs, phi0, th_min, th_max):
    d = abs(wrap180(phi_abs - phi0))
    return th_min <= d <= th_max


def main():
    ap = argparse.ArgumentParser(description="原料区转盘停靠点可达性核算（纯几何）")
    ap.add_argument("--y", type=float, nargs="+",
                    default=[230, 240, 250, 260, 280, 300, 320],
                    help="候选停靠 y（车心，场地系 mm）")
    args = ap.parse_args()

    mac = read_macros(os.path.abspath(MANIP_H))
    missing = [k for k in ("ARM_VIS_R0_MM", "ARM_RING_D_SCALE", "ARM_RING_D_OFFSET_MM",
                           "ARM_EXTEND_TRAVEL_COUNTS", "ARM_EXTEND_COUNTS_PER_MM",
                           "ARM_EXTEND_SAFE_MARGIN_COUNTS") if k not in mac]
    if missing:
        print("解析 manip.h 失败，缺宏：%s" % ", ".join(missing))
        return 2

    r_near, r_far = reach_band(mac)
    print("臂可达半径带（来自 manip.h 实测标定）：R ∈ [%.1f, %.1f] mm" % (r_near, r_far))
    print("转盘：心 (%.0f, %.0f) r=%.0f；南缘 y=%.0f；车体半宽 %.0f\n"
          % (TURN_CX, TURN_CY, TURN_R, TURN_SOUTH, CAR_HALF))
    print("%-6s %-7s %-9s %-8s %-10s %-8s %s"
          % ("车心y", "北缘y", "与盘间隙", "d0", "可达角窗", "覆盖位", "说明"))

    for y in args.y:
        north = y - CAR_HALF
        gap = north - TURN_SOUTH
        d0, phi0, th_min, th_max = angular_window(y, r_near, r_far)

        # 扫遍转盘所有停位相位（转盘随机停），统计"某一相位下最多几个工位同时可达"
        best = 0
        for step in range(0, 3600):
            phase = step * 0.1
            cnt = sum(1 for k in (0.0, 120.0, 240.0)
                      if count_reachable(phase + k, phi0, th_min, th_max))
            best = max(best, cnt)

        span = max(0.0, 2.0 * th_max - (2.0 * th_min))
        note = ""
        if gap < 0:
            note = "车体插进转盘 %.0fmm！不可用" % (-gap)
        elif gap < 20:
            note = "贴死，需留安全距"
        print("%-6.0f %-7.0f %-9.0f %-8.0f %-10s %-8d %s"
              % (y, north, gap, d0, "%.1f°" % span, best, note))

    # ── 硬结论：单靠换停靠点能不能覆盖转盘全部 3 个工位 ──
    # 全覆盖要求整个圆周都落在可达带内：d0+r ≤ R_far 且 d0−r ≥ R_near。
    d0_hi = r_far - TURN_R
    d0_lo = r_near + TURN_R
    band_w = r_far - r_near
    print("\n能否靠选停靠点覆盖转盘全部 3 工位：")
    print("  全覆盖需同时满足: d0 <= R_far - r = %.1f mm  且  d0 >= R_near + r = %.1f mm"
          % (d0_hi, d0_lo))
    if d0_lo <= d0_hi:
        print("  ⇒ 可行区间存在：[%.1f, %.1f] mm，请在实机上验证该停靠距离。" % (d0_lo, d0_hi))
    else:
        print("  => 无解 (%.1f > %.1f) => **不存在任何停靠点能一次罩住整个转盘**。" % (d0_lo, d0_hi))
        print("     物理原因: 可达带宽度 %.1f mm < 转盘直径 %.0f mm => 盘比臂够得着的环带还宽。"
              % (band_w, 2 * TURN_R))
        print("    推论：必须等转盘把某一工位转到可达窗内再抓，或车体在取料过程中移位。")

    print("\n结论口径：")
    print("  · 「覆盖位」= 扫遍转盘全部停位相位后，某一相位下能同时落在臂可达带内的工位数上限。")
    print("  · 命题：3 工位 120° 均布、转盘停位随机 ⇒ 若上限 < 3，则单一停靠点不足以取全 3 件，")
    print("    必须配合「转盘停位等待」或「车体换停靠点」。")
    print("  · 本脚本只做几何核算，**不产生可写进固件的参数**；停靠 y、转盘面高度须实机实测（规范 §八）。")
    return 0


if __name__ == "__main__":
    sys.exit(main())

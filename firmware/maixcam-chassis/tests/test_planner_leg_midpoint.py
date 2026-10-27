# -*- coding: utf-8 -*-
"""回归：1 点直腿补"名义中点"（Lead 2026-10-25 裁决 P2）。

问题：/goto 的 legs 里有 1 点腿（leg3/leg6）。桥按 0x0C 逐腿下发时单点腿只有 1 个点，
固件从**当前 Map 位姿**出发 ⇒ 末段方向 = Map 起点 → 目标，Map 漂移直接变成几何航向项
（实测 L3 −0.55°、L6 +1.52°，合计使验收 5.1.5 超 1°）。

修法（planner.build_exec）：腿内只有 1 个 move 的直腿沿名义直线插入**名义插入点**
（腿的名义起点 → 目标 的 85% 处；leg3/6 名义起点 (1200,350) → 目标 (1200,2050) ⇒
插入点 **(1200,1795)**），末段方向由"插入点 → 目标"两个名义点决定，与 Map 漂移解耦。
不改速度、不新增腿、不改 steps。
退化保护：插入点→目标 <200mm 的短腿回退 50%；再退化（腿 <4mm / 点与端点重合）则不插点。

断言：
1) 两区任务链：无 1 点腿；leg3/6 点位 = [(1200,1795),(1200,2050)]；腿数 8、steps 数 32/29 不变；
2) 起点 Map 漂移 ±50/±120mm（dh 0/0.3/1.0°）：逐腿末段方向 = 名义方向（≤0.05°），
   且 legs 与标称 car 完全一致（计划内容对 car 漂移解耦）；
3) 反证：同样漂移下若按 1 点腿执行，末段方向会偏 >0.05°（原缺陷真实存在）；
4) 代价：leg3/6 插入点与名义直线共线（偏离 ≤0.5mm），几何耗时增量 <0.05s；
   以及 _nominal_insert_point 的退化保护（短腿回退 50%/过短跳过）；
5) 其它计划（中段 origin 重规划 / 有障碍布局）也不出现 1 点腿。

代价与裁决记录（2026-10-25，Lead 改判：50% → 85%）：
本测试只做**规划器侧几何**断言（共线 ⇒ 名义路径长度不变）。
孪生同 legs 回放（P1 w95 基础上，speed=1000）实测固件 C2 圆角/多点开销：
- **50%（原案）**：L3 +0.166s、L6 +0.252s，合计 +0.418s/整跑（超 ≤+0.05s/腿）；终点 Map ~127.9mm；
- **85%（现行）**：**L3 0.000s、L6 +0.020s，合计 +0.016s/整跑**（满足 ≤+0.05s/腿）；
  终点 Map 期望 **125.8mm**（优于 50%）；方向残差与 50% 同级（全跑 pre-turn max 0.52~0.55°）。
敏感性全表：temp/twin_sim/out_replay_real/p2_insert_sensitivity.md。

运行：cd firmware/maixcam-chassis && python tests/test_planner_leg_midpoint.py
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from app import planner  # noqa: E402

DOCK = {1: (2250.0, 150.0), 2: (2250.0, 2250.0)}
FAR = (1200, 2050)      # leg3/6 目标（粗加工区 approach 点）
INSERT = (1200, 1795)   # 插入点 = 名义起点 (1200,350) → 目标 (1200,2050) 的 85% 处
SPEED = float(planner.ROUTE_SPEED)


def _car(zone, drift=(0.0, 0.0), dh=0.0):
    x, y = DOCK[zone]
    return {"x": x + drift[0], "y": y + drift[1], "heading_deg": 180.0 + dh}


def _plan(zone, obs=None, origin=None, car=None):
    return planner.plan(car or _car(zone), list(obs or ()), None, zone,
                        {"completed_legs": 0}, origin=origin)


def _moves(leg):
    return [tuple(int(v) for v in s["move"]) for s in leg.get("steps", ())
            if isinstance(s, dict) and "move" in s]


def _dir(a, b):
    """场地系视觉角（0=东/90=南/180=西/270=北；y 向下）= atan2(dy, dx)。"""
    return math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))


def _wrap180(d):
    return (d + 180.0) % 360.0 - 180.0


def _seg_len(a, b):
    return math.hypot(b[0] - a[0], b[1] - a[1])


def _nominal_starts(plan, zone):
    """每条腿的名义起点：首腿 = 发车区中心（或 origin）；其后 = 上一腿末点。"""
    cur = DOCK[zone] if plan["inputs"].get("origin") is None else tuple(plan["inputs"]["origin"])
    out = []
    for leg in plan["legs"]:
        mv = _moves(leg)
        out.append(cur)
        if mv:
            cur = mv[-1]
    return out


def _final_tangent(start, moves):
    """腿的末段方向（固件 C2 路径末段切线）：≥2 点 = 末两点连线；1 点 = 起点 → 目标。"""
    if len(moves) >= 2:
        return _dir(moves[-2], moves[-1])
    return _dir(start, moves[-1])


def main():
    fails = []

    def check(cond, msg):
        if not cond:
            fails.append(msg)

    # ── 1) 两区任务链：无 1 点腿、leg3/6 中点已插入、腿数/steps 不变 ──
    for zone, n_steps in ((1, 32), (2, 29)):
        p = _plan(zone)
        check(p["feasible"], "zone%d 计划不可行：%r" % (zone, p.get("reason")))
        legs = p.get("legs") or []
        check(len(legs) == 8, "zone%d 腿数 %d != 8" % (zone, len(legs)))
        check(len(p["steps"]) == n_steps, "zone%d steps 数 %d != %d（逐 step 通路口径被改）"
              % (zone, len(p["steps"]), n_steps))
        for i, leg in enumerate(legs, 1):
            mv = _moves(leg)
            check(len(mv) >= 2, "zone%d leg%d 仍是 1 点腿：%r" % (zone, i, mv))
        for i in (3, 6):
            mv = _moves(legs[i - 1])
            check(len(mv) == 2 and mv[0] == INSERT and mv[1] == FAR,
                  "zone%d leg%d 点位 %r != [(1200,1795),(1200,2050)]" % (zone, i, mv))
            d = _dir(mv[-2], mv[-1])
            check(abs(_wrap180(d - 90.0)) <= 0.05,
                  "zone%d leg%d 末段名义方向 %.3f° != 90°（正南）" % (zone, i, d))

    # ── 2) 起点 Map 漂移：逐腿末段方向 = 名义方向（≤0.05°）──
    drifts = [(0, 0), (50, 50), (120, 120), (-50, 50), (-120, -120), (120, 0), (0, 120)]
    dh_list = [0.0, 0.3, 1.0]
    worst = 0.0
    for zone in (1, 2):
        base = _plan(zone)
        for drift in drifts:
            for dh in dh_list:
                p = _plan(zone, car=_car(zone, drift, dh))
                check(p.get("legs") == base.get("legs"),
                      "zone%d drift=%r dh=%.1f°：计划内容随 car 输入漂移变化（应解耦）"
                      % (zone, drift, dh))
                starts = _nominal_starts(p, zone)
                for i, leg in enumerate(p["legs"]):
                    mv = _moves(leg)
                    check(len(mv) >= 2, "zone%d leg%d 出现 1 点腿" % (zone, i + 1))
                    nom = _final_tangent(starts[i], mv)
                    # 执行时实际起点 = 名义起点 + Map 漂移；腿内 ≥2 点 ⇒ 末段方向与起点无关
                    actual_start = (starts[i][0] + drift[0], starts[i][1] + drift[1])
                    act = _final_tangent(actual_start, mv)
                    d = abs(_wrap180(act - nom))
                    worst = max(worst, d)
                    check(d <= 0.05, "zone%d leg%d drift=%r：末段方向偏差 %.3f° > 0.05°"
                          % (zone, i + 1, drift, d))

    # ── 3) 反证：按"1 点腿"执行时的方向偏差（原缺陷）──
    bad_seen = 0
    for zone in (1, 2):
        starts = _nominal_starts(_plan(zone), zone)
        for drift in drifts:
            for dh in dh_list:
                for idx in (2, 5):      # leg3 / leg6
                    actual = (starts[idx][0] + drift[0], starts[idx][1] + drift[1])
                    d1pt = _dir(actual, FAR)          # 1 点腿：末段 = Map 起点 → 目标
                    dnom = _dir(starts[idx], FAR)     # 名义方向 = 90°
                    if abs(_wrap180(d1pt - dnom)) > 0.05:
                        bad_seen += 1
    check(bad_seen > 0, "反证失败：1 点腿在漂移下竟未产生方向偏差（探针构造有误）")

    # ── 4) 代价：leg3/6 插入中点与名义直线共线 ⇒ 长度/耗时增量可忽略 ──
    max_dev = 0.0
    max_extra_s = 0.0
    for zone in (1, 2):
        base = _plan(zone)
        starts = _nominal_starts(base, zone)
        for idx in (2, 5):
            mv = _moves(base["legs"][idx])
            a, m, b = starts[idx], mv[0], mv[1]
            ab = (b[0] - a[0], b[1] - a[1])
            L = math.hypot(*ab)
            check(L > 1.0, "zone%d leg%d 长度异常 %.1fmm" % (zone, idx + 1, L))
            if L > 1.0:
                dev = abs((m[0] - a[0]) * ab[1] - (m[1] - a[1]) * ab[0]) / L
                max_dev = max(max_dev, dev)
            extra = _seg_len(a, m) + _seg_len(m, b) - _seg_len(a, b)
            max_extra_s = max(max_extra_s, extra / SPEED)
    check(max_dev <= 0.5, "插入点偏离名义直线 %.2fmm > 0.5mm（会改变路径几何）" % max_dev)
    check(max_extra_s <= 0.05, "单腿几何耗时增量 %.3fs > 0.05s" % max_extra_s)

    # ── 4b) 退化保护：短腿回退 50%、过短/退化跳过 ──
    ip = planner._nominal_insert_point
    check(ip((1200, 350), (1200, 2050)) == INSERT,
          "85%% 插点 %r != %r（leg3/6 名义线）" % (ip((1200, 350), (1200, 2050)), INSERT))
    # L=1000：85% 末段 150mm < 200 ⇒ 回退 50% ⇒ (500,0)
    check(ip((0, 0), (1000, 0)) == (500, 0),
          "短腿未回退 50%%：%r" % (ip((0, 0), (1000, 0)),))
    # L=1400：85% 末段 210mm ≥ 200 ⇒ (1190,0)
    check(ip((0, 0), (1400, 0)) == (1190, 0),
          "85%% 正常插点失败：%r" % (ip((0, 0), (1400, 0)),))
    # 85% 末段 <200 ⇒ 回退 50%（L=863 ⇒ 85% 末段 129.45mm，与孪生实测 built=0 的边界一致）
    check(ip((0, 0), (863, 0)) == (432, 0), "L=863 未回退 50%%：%r" % (ip((0, 0), (863, 0)),))
    # 回退 50% 后末段仍 <200（L=300 ⇒ 50% 末段 150）⇒ 跳过插点
    check(ip((0, 0), (300, 0)) is None, "L=300 未跳过：%r" % (ip((0, 0), (300, 0)),))
    # 腿 <4mm / 零长 ⇒ 跳过（None），不造重复点
    check(ip((0, 0), (2, 0)) is None, "过短腿未跳过：%r" % (ip((0, 0), (2, 0)),))
    check(ip((100, 100), (100, 100)) is None, "零长腿未跳过")

    # ── 5) 其它计划：中段重规划 / 有障碍布局也不出现 1 点腿 ──
    variants = [
        ("zone1 origin=(1200,1200)", dict(zone=1, origin=(1200.0, 1200.0))),
        ("zone2 origin=(2050,1200)", dict(zone=2, origin=(2050.0, 1200.0))),
        ("zone1 obs=(775,775)", dict(zone=1, obs=[{"x": 775.0, "y": 775.0}])),
        ("zone2 obs=(1200,1625)", dict(zone=2, obs=[{"x": 1200.0, "y": 1625.0}])),
        ("zone1 obs=(2050,775)", dict(zone=1, obs=[{"x": 2050.0, "y": 775.0}])),
    ]
    for tag, kw in variants:
        p = _plan(**kw)
        if not p["feasible"]:
            continue          # 该布局本就不可行：只对可行计划断言
        for i, leg in enumerate(p.get("legs") or [], 1):
            check(len(_moves(leg)) >= 2, "%s leg%d 是 1 点腿" % (tag, i))

    # ── 6) 结果 ──
    print("leg 插点回归（85%%）：两区各 8 腿、leg3/6 插入点 (1200,1795) 已就位；"
          "方向最差偏差 %.3f°，共线偏离 %.3fmm，单腿几何耗时增量 %.4fs，"
          "1 点腿反证命中 %d 例；退化保护（<200mm 回退 50%%/过短跳过）通过"
          % (worst, max_dev, max_extra_s, bad_seen))
    if fails:
        print("FAIL test_planner_leg_midpoint（%d 项）" % len(fails))
        for f in fails[:20]:
            if f:
                print(" -", f)
        return 1
    print("PASS test_planner_leg_midpoint")
    return 0


if __name__ == "__main__":
    sys.exit(main())

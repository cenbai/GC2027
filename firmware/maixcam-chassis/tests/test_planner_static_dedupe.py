# -*- coding: utf-8 -*-
"""回归：静态块面反射点去重（Lead 2026-10-25 裁决，边界 = 矩形外扩 R_SIGMA=25mm）。

断言：
1) 往每个 STATIC_BLOCKS 矩形内各放一个"鬼影点"，plan 的 feasible/reason/legs/blocked/cut/plan_id
   必须与无该点完全一致，且 inputs.obstacles_deduped_count = 点数；
2) 块面反射带：矩形外 4mm（实测 (1854,757)）与 25mm（边界含）的点被去重、计划不变；
3) 带外 27mm 的点不许被误吞（仍按原判据封点）；
4) 对照：远离静态块的块外点仍按原判据生效（(1200,350) 封原料区节点 2,0）。

运行：cd firmware/maixcam-chassis && python tests/test_planner_static_dedupe.py
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from app import planner  # noqa: E402


def _car(zone):
    return ({"x": 2250.0, "y": 150.0, "heading_deg": 180.0} if zone == 1
            else {"x": 2250.0, "y": 2250.0, "heading_deg": 180.0})


def _plan(zone, obs):
    # static_plan：不带雷达 stat（degraded=true，但几何/可行性路径照常走），纯函数、零动作
    return planner.static_plan(_car(zone), obs, zone)


def _sig(p):
    return (p["feasible"], p["reason"], p["plan_id"],
            tuple(p["inputs"]["blocked_nodes"]), tuple(p["inputs"]["cut_edges"]),
            tuple(len(L["steps"]) for L in (p.get("legs") or [])))


def main():
    fails = []
    # ── 1) 每个静态块中心的鬼影点：计划逐字节不变（plan_id 也不变）──
    for zone in (1, 2):
        base = _plan(zone, [])
        ghosts = [{"x": float(b["x"]) + b["w"] / 2.0, "y": float(b["y"]) + b["h"] / 2.0}
                  for b in planner.STATIC_BLOCKS]
        got = _plan(zone, ghosts)
        if got["inputs"].get("obstacles_deduped_count") != len(ghosts):
            fails.append("zone%d 去重计数 %r != %d"
                         % (zone, got["inputs"].get("obstacles_deduped_count"), len(ghosts)))
        if _sig(got) != _sig(base):
            fails.append("zone%d 块内鬼影改变了计划：%r vs %r" % (zone, _sig(got), _sig(base)))

    # ── 2) 块面反射带：块 1（1400,550,450,450，右边 x=1850）外 4mm / 25mm 均去重 ──
    base = _plan(1, [])
    for x in (1854.0, 1875.0):
        p = _plan(1, [{"x": x, "y": 757.0}])
        if p["inputs"].get("obstacles_deduped_count") != 1:
            fails.append("块面反射带点 (%.0f,757) 未去重" % x)
        if _sig(p) != _sig(base):
            fails.append("块面反射带点 (%.0f,757) 改变了计划" % x)

    # ── 3) 带外 27mm：必须仍生效（封 4,1）──
    p = _plan(1, [{"x": 1877.0, "y": 757.0}])
    if p["inputs"].get("obstacles_deduped_count") != 0:
        fails.append("带外点 (1877,757) 被误判为反射点")
    if not p["inputs"]["blocked_nodes"]:
        fails.append("带外点 (1877,757) 被误吞：4,1 未被封")

    # ── 4) 远离静态块的块外点仍生效：(1200,350) 正是原料区节点 2,0 ──
    p = _plan(1, [{"x": 1200.0, "y": 350.0}])
    if not p["inputs"]["blocked_nodes"]:
        fails.append("块外点被误吞：原料区节点未被封")
    if p["inputs"].get("obstacles_deduped_count") != 0:
        fails.append("块外点被误判为反射点")

    if fails:
        print("FAIL test_planner_static_dedupe")
        for f in fails:
            print(" -", f)
        return 1
    print("PASS test_planner_static_dedupe")
    return 0


if __name__ == "__main__":
    sys.exit(main())

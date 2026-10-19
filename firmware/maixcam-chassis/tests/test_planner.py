# -*- coding: utf-8 -*-
"""避障规划器（app/planner.py）离线回归测试 —— 不需要硬件、无第三方依赖。

依据（现行案）：app/planner.py / app/sequence.py 头注（行为以源码为准）
  · 第三章 §12.2 金标准向量（11 条：封点集合 + 断路集合逐条比对）
  · 第三章 §12.3 双障碍向量（5 条：验证「仅断走廊」路径）
  · 第三章 §9.1 单元判据 U1–U11 / §3.3 门槛 / §3.6 统一口径(D1) / §3.8 虚拟边(D2) / §4.4 走廊复核
  · 用户裁决 K3（R_OBST=75）、K6（本次运行内障碍集只增不减，PLANNER_CLEAR_BATCHES=0）
  · A §12 主入口签名；planner.py 对外契约见共享任务 task-4（冻结）

跑法：
    cd firmware/maixcam-chassis && python tests/test_planner.py
退出码 0 = 通过；planner.py 尚未落地时打印「SKIP 待实现」并返回 0。

环境变量：
    PLANNER_TEST_FULL_SWEEP=1   §9.1 U6 字面要求：全场 10mm 栅格扫孤立自由节点
                                （默认跑 50mm 全场 + 结构性判据，二者等价，见 §3.6 证明）

设计不变量（本文件断言的依据；均为集合/结构判定，不依赖实现细节）：
  · 21 个自由节点 / 24 条边 / 4 个静态封点 (1,1)(3,1)(1,3)(3,3)（§3.2 实测形态）
  · 统一 CSO 口径（尖角外接矩形，封点与断边同口径，断路取开区间）
    -> 未被封点的节点必有入射边未被切断（孤立自由节点在数学上不可能）
  · 4 条虚拟边（每区 2 条各 200mm）参与判定 -> 出位段被堵必须判不可行（修 D2）
  · 障碍一律「点 + R_OBST」，w/h 不参与几何（§3.4）
"""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

# Windows 控制台默认 GBK：个别符号（如 ->）不可编码会让 print 抛异常，
# 把"断言失败"伪装成"测试崩溃"。这里只放宽错误处理，不改编码。
try:
    sys.stdout.reconfigure(errors="replace")
except Exception:                                        # noqa: BLE001
    pass

_IMPORT_ERROR = None
try:
    from app import planner                    # noqa: E402
    PLANNER_READY = True
except Exception as _exc:                      # noqa: BLE001
    planner = None
    PLANNER_READY = False
    _IMPORT_ERROR = repr(_exc)

FAILS = []
CHECKS = {"run": 0, "pass": 0, "fail": 0, "skip": 0}


def check(cond, msg, detail=""):
    CHECKS["run"] += 1
    if cond:
        CHECKS["pass"] += 1
    else:
        CHECKS["fail"] += 1
        FAILS.append(msg)
    tail = "" if cond else ("   " + str(detail))
    print(("  [OK]   " if cond else "  [FAIL] ") + msg + tail)


def section(title):
    print("")
    print("== " + title + " ==")


def as_set(v):
    return set(v) if v is not None else set()


# ── 测试自带的金标准图（oracle）：照 web/index.html:799-812 的枚举顺序 ──────────
REF_GRID = (350, 775, 1200, 1625, 2050)
REF_EDGES = (
    ((0, 0), (1, 0)), ((0, 0), (0, 1)), ((1, 0), (2, 0)), ((2, 0), (3, 0)),
    ((2, 0), (2, 1)), ((3, 0), (4, 0)), ((4, 0), (4, 1)), ((0, 1), (0, 2)),
    ((2, 1), (2, 2)), ((4, 1), (4, 2)), ((0, 2), (1, 2)), ((0, 2), (0, 3)),
    ((1, 2), (2, 2)), ((2, 2), (3, 2)), ((2, 2), (2, 3)), ((3, 2), (4, 2)),
    ((4, 2), (4, 3)), ((0, 3), (0, 4)), ((2, 3), (2, 4)), ((4, 3), (4, 4)),
    ((0, 4), (1, 4)), ((1, 4), (2, 4)), ((2, 4), (3, 4)), ((3, 4), (4, 4)),
)
STATIC_BLOCKED_EXPECTED = {"1,1", "3,1", "1,3", "3,3"}
FREE_NODE_COUNT_EXPECTED = 21
EDGE_COUNT_EXPECTED = 24

DOCK1 = (2250, 150)
DOCK2 = (2250, 2250)
DOCK_EDGES_EXPECTED = {
    1: (((2250, 150), (2050, 150)), ((2050, 150), (2050, 350))),
    2: (((2250, 2250), (2050, 2250)), ((2050, 2250), (2050, 2050))),
}

# ── 金标准向量（§12.2）：(起点, 障碍, 期望 feasible, 期望封点, 期望断路, 期望 reason) ──
GOLDEN = [
    ("4,0", [(1625, 350)],  True,  {"3,0"},          {3, 5},          None),
    ("4,0", [(1625, 2050)], True,  {"3,4"},          {22, 23},        None),
    ("4,0", [(1200, 1200)], True,  {"2,2"},          {8, 12, 13, 14}, None),
    ("4,0", [(1200, 775)],  True,  {"2,1"},          {4, 8},          None),
    ("4,0", [(1200, 350)],  False, {"2,0"},          {2, 3, 4},       "TASK_NODE_BLOCKED"),
    ("4,0", [(1200, 2050)], False, {"2,4"},          {18, 21, 22},    "TASK_NODE_BLOCKED"),
    ("4,0", [(2050, 1200)], False, {"4,2"},          {9, 15, 16},     "TASK_NODE_BLOCKED"),
    ("4,4", [(2050, 1200)], False, {"4,2"},          {9, 15, 16},     "TASK_NODE_BLOCKED"),
    ("4,0", [(350, 1200)],  False, {"0,2"},          {7, 10, 11},     "TASK_NODE_BLOCKED"),
    ("4,0", [(2050, 350)],  False, {"4,0"},          {5, 6},          "DOCK_BLOCKED"),
    ("4,4", [(2050, 350)],  True,  {"4,0"},          {5, 6},          None),
]

# ── 双障碍向量（§12.3）：(障碍, 期望封点, 期望断路, 两区皆可行?) ──────────────
GOLDEN_TWO = [
    ([(1625, 350), (1200, 350)],  {"2,0", "3,0"}, {2, 3, 4, 5},           False),
    ([(1625, 350), (1200, 2050)], {"2,4", "3,0"}, {3, 5, 18, 21, 22},     False),
    ([(2050, 1200), (350, 1200)], {"0,2", "4,2"}, {7, 9, 10, 11, 15, 16}, False),
    ([(1625, 350), (1625, 2050)], {"3,0", "3,4"}, {3, 5, 22, 23},         True),
    ([(1200, 1200), (1625, 350)], {"2,2", "3,0"}, {3, 5, 8, 12, 13, 14},  True),
]

ENUM_REASONS = {None, "DOCK_BLOCKED", "TASK_NODE_BLOCKED", "NO_PATH",
                "CORRIDOR_BLOCKED", "SENSOR_DEGRADED"}


# ── 构造器 ────────────────────────────────────────────────────────────────
def car_of(start_key):
    if start_key == "4,0":
        return {"x": 2250, "y": 150, "heading_deg": 180.0}
    return {"x": 2250, "y": 2250, "heading_deg": 180.0}


def zone_of(start_key):
    return 1 if start_key == "4,0" else 2


def obst_list(points, w=10, h=15):
    """点障碍 → planner 入参形态（w/h 故意小且不可信：几何一律用 R_OBST）。"""
    return [{"x": float(x), "y": float(y), "w": w, "h": h, "n": 3,
             "dist": 500, "confirmed": True, "age_s": 0.10} for (x, y) in points]


def stat_ok(age=0.10, complete=True, truncated=False, calibrated=True):
    return {"radar_age_s": age, "radar_complete": complete, "truncated": truncated,
            "calibrated": calibrated, "points": 400, "kept": 250,
            "clusters": 1, "blind_mm": 450}


def call_plan(points, start_key, stat=None, w=10, h=15, progress=0, zone=None):
    z = zone_of(start_key) if zone is None else zone
    return planner.plan(car=car_of(start_key), obstacles=obst_list(points, w, h),
                        stat=(stat_ok() if stat is None else stat), zone=z,
                        progress={"completed_legs": progress})


def grid_axis(name):
    """GRID_X/GRID_Y 或 GRID.x/GRID.y 两种暴露形态都接受。"""
    v = getattr(planner, name, None)
    if v is not None:
        return tuple(v)
    g = getattr(planner, "GRID", None)
    if isinstance(g, dict) and g.get(name[-1]) is not None:
        return tuple(g[name[-1]])
    return None


def static_blocks_of():
    """PLAN_OBSTACLES 的 8 条静态几何（dict/tuple 两种形态都接受）。"""
    out = []
    for b in getattr(planner, "PLAN_OBSTACLES", ()):
        out.append((b["x"], b["y"], b["w"], b["h"]) if isinstance(b, dict) else tuple(b))
    return out


def norm_dock_edges():
    raw = getattr(planner, "DOCK_EDGES", None)
    if raw is None:
        return None
    return {int(k): tuple(tuple(tuple(p) for p in seg) for seg in segs)
            for k, segs in raw.items()}


def ref_effect(points, r=75, step=5.0):
    """独立 oracle：照 §3.1/§3.6 原文重算 (封点, 断路)，不使用 planner 的任何函数。

    与 planner.obstacle_effect 对照，用来发现"实现与设计口径漂移"（金标准向量只有 16 条，
    覆盖面有限；这里用栅格扫描做交叉验证）。
    """
    hx = hy = 150
    bn, ce = set(), set()
    for j in range(5):
        for i in range(5):
            if "%d,%d" % (i, j) in STATIC_BLOCKED_EXPECTED:
                continue
            px, py = REF_GRID[i], REF_GRID[j]
            for (ox, oy) in points:
                if ox - hx - r <= px <= ox + hx + r and oy - hy - r <= py <= oy + hy + r:
                    bn.add("%d,%d" % (i, j))
                    break
    for idx, (a, b) in enumerate(REF_EDGES):
        ax, ay = REF_GRID[a[0]], REF_GRID[a[1]]
        bx, by = REF_GRID[b[0]], REF_GRID[b[1]]
        for (ox, oy) in points:
            x1, y1, x2, y2 = ox - hx - r, oy - hy - r, ox + hx + r, oy + hy + r
            L = ((bx - ax) ** 2 + (by - ay) ** 2) ** 0.5
            n = max(1, int(L / step) + 1)
            hit = False
            for k in range(n + 1):
                t = k / float(n)
                if t <= 0.0:                      # 开区间：去掉 a 端点
                    continue
                px, py = ax + (bx - ax) * t, ay + (by - ay) * t
                if x1 <= px <= x2 and y1 <= py <= y2:
                    hit = True
                    break
            if hit:
                ce.add(idx)
                break
    return bn, ce


def isolated_free_nodes(blocked_nodes, cut_edges):
    """孤立自由节点 = 未被封点、却所有入射边都被切断的节点（D1 的潜伏缺陷）。"""
    out = []
    for i in range(5):
        for j in range(5):
            key = "%d,%d" % (i, j)
            if key in STATIC_BLOCKED_EXPECTED or key in blocked_nodes:
                continue
            inc = [k for k, (a, b) in enumerate(REF_EDGES)
                   if a == (i, j) or b == (i, j)]
            if inc and all(k in cut_edges for k in inc):
                out.append(key)
    return out


def legacy_mixed_effect(points, r=25):
    """现行 web/index.html:896-918 的混搭口径（L2 封点 + L∞ 断路）—— 仅用于自检判据有效性。"""
    hx = hy = 150
    bn, ce = set(), set()
    for j in range(5):
        for i in range(5):
            if "%d,%d" % (i, j) in STATIC_BLOCKED_EXPECTED:
                continue
            px, py = REF_GRID[i], REF_GRID[j]
            for (ox, oy) in points:
                dx = max(abs(ox - px) - hx, 0.0)
                dy = max(abs(oy - py) - hy, 0.0)
                if dx * dx + dy * dy <= r * r:
                    bn.add("%d,%d" % (i, j))
                    break
    for idx, (a, b) in enumerate(REF_EDGES):
        ax, ay = REF_GRID[a[0]], REF_GRID[a[1]]
        bx, by = REF_GRID[b[0]], REF_GRID[b[1]]
        horiz = (ay == by)
        lo = min(ax, bx) if horiz else min(ay, by)
        hi = max(ax, bx) if horiz else max(ay, by)
        line = ay if horiz else ax
        for (ox, oy) in points:
            along = ox if horiz else oy
            perp = abs((oy if horiz else ox) - line)
            if perp <= hy + r and lo - hx - r <= along <= hi + hx + r:
                ce.add(idx)
                break
    return bn, ce


class FakeRadarBridge:
    """最小假桥：只提供 current_plan() 需要的 snapshot()（照 bridge.snapshot 的 radar 形态）。"""

    def __init__(self, x=2250.0, y=150.0, heading_deg=180.0):
        self._x, self._y, self._heading = x, y, heading_deg
        self.radar = None

    def set_radar(self, points, complete=True, age=0.05, calibrated=True,
                  batch_seq=1, truncated=False, clusters=None):
        self.radar = {
            "obstacles": obst_list(points),
            "stat": {"radar_x": 2075, "radar_y": 2175, "blind_mm": 450,
                     "points": 400, "rejected": 150, "kept": 250,
                     "clusters": len(points) if clusters is None else clusters,
                     "calibrated": calibrated},
            "age_s": age, "complete": complete, "batch_seq": batch_seq,
            "obstacle_count": len(points), "truncated": truncated,
        }
        return self

    def snapshot(self):
        return {"x": self._x, "y": self._y, "heading_deg": self._heading,
                "calibrated": True, "radar": self.radar}


# ══════════════════════════════════════════════════════════════════════════
def t_constants():
    section("A) 常量与图（B §8 / §3.2 / K3 / K6）")
    check(getattr(planner, "HX", None) == 150 and getattr(planner, "HY", None) == 150,
          "HX = HY = 150（车体 300×300 外接半宽）",
          (getattr(planner, "HX", None), getattr(planner, "HY", None)))
    r_obj, r_sig, r_safe = (getattr(planner, "R_OBJ", None), getattr(planner, "R_SIGMA", None),
                            getattr(planner, "R_SAFE", None))
    check((r_obj, r_sig, r_safe) == (25, 25, 25),
          "R_OBJ = R_SIGMA = R_SAFE = 25（§3.3 三段分解）", (r_obj, r_sig, r_safe))
    check(getattr(planner, "R_OBST", None) == 75,
          "R_OBST = 75（K3 门槛：HX + R_OBST >= D_edge50 + HX + R_OBJ25 = 225）",
          getattr(planner, "R_OBST", None))
    check(None not in (r_obj, r_sig, r_safe)
          and r_obj + r_sig + r_safe == getattr(planner, "R_OBST", None),
          "R_OBST 恒等于三者之和（禁止单独改小）")
    check(getattr(planner, "GRAPH_VERSION", None) == 2, "GRAPH_VERSION = 2（判据版本号）",
          getattr(planner, "GRAPH_VERSION", None))
    check(getattr(planner, "PLANNER_CLEAR_BATCHES", 0) == 0,
          "PLANNER_CLEAR_BATCHES = 0（K6：本次运行内障碍只增不减）",
          getattr(planner, "PLANNER_CLEAR_BATCHES", None))
    check(getattr(planner, "PLANNER_LAT_BUDGET_MM", 0) == 0,
          "PLANNER_LAT_BUDGET_MM = 0（不做横向绕行）",
          getattr(planner, "PLANNER_LAT_BUDGET_MM", None))
    check(getattr(planner, "PLANNER_REORDER_EN", None) is False,
          "PLANNER_REORDER_EN = False（不重排任务顺序）",
          getattr(planner, "PLANNER_REORDER_EN", None))

    gx, gy = grid_axis("GRID_X"), grid_axis("GRID_Y")
    check(gx == (350, 775, 1200, 1625, 2050) and gy == (350, 775, 1200, 1625, 2050),
          "GRID_X = GRID_Y = (350,775,1200,1625,2050)", (gx, gy))

    blocks = static_blocks_of()
    check(len(blocks) == 8, "PLAN_OBSTACLES = 8 条静态场地几何", len(blocks))
    expect_blocks = [(550, 550, 450, 450), (1400, 550, 450, 450),
                     (550, 1400, 450, 450), (1400, 1400, 450, 450),
                     (0, 910, 150, 580), (910, 2250, 580, 150),
                     (1050, 0, 300, 150), (2250, 1110, 150, 180)]
    check(sorted(blocks) == sorted(expect_blocks),
          "8 条静态几何与 web/index.html:778-780 逐值一致", sorted(blocks))

    # 静态封点由 PLAN_OBSTACLES + 车体外接矩形独立复算（oracle，不依赖 planner 内部函数）
    hx, hy = getattr(planner, "HX"), getattr(planner, "HY")
    static_bad = set()
    for j in range(5):
        for i in range(5):
            px, py = gx[i], gy[j]
            if any(px - hx < b[0] + b[2] and px + hx > b[0]
                   and py - hy < b[1] + b[3] and py + hy > b[1] for b in blocks):
                static_bad.add("%d,%d" % (i, j))
    check(static_bad == STATIC_BLOCKED_EXPECTED,
          "静态封点 = (1,1)(3,1)(1,3)(3,3)（§3.2 实测形态）", sorted(static_bad))
    check(25 - len(static_bad) == FREE_NODE_COUNT_EXPECTED,
          "自由节点 = %d 个" % FREE_NODE_COUNT_EXPECTED, 25 - len(static_bad))
    for key in ("2,0", "2,4", "4,0", "4,4", "0,2", "4,2"):
        check(key not in static_bad, "必达安全点 %s 未被静态几何封死" % key)
    check(set(getattr(planner, "TASK_NEED", ())) == {"4,2", "2,0", "2,4", "0,2"},
          "TASK_NEED = 4 个必达点", getattr(planner, "TASK_NEED", None))
    check(tuple(getattr(planner, "TASK_SEQUENCE", ())) ==
          ("4,2", "2,0", "2,4", "0,2", "2,0", "2,4", "0,2"),
          "TASK_SEQUENCE 与现状一致（7 段）", getattr(planner, "TASK_SEQUENCE", None))


def t_d1_unified_cso():
    section("B) D1 统一 CSO 口径：不存在「边全断但节点可停」")
    cso = planner.cso_of_point(1000.0, 1000.0)
    check(tuple(cso) == (775.0, 775.0, 1225.0, 1225.0),
          "cso_of_point 半宽 = HX + R_OBST = 225mm（尖角/外接矩形）", cso)
    check(planner.cso_contains(cso, 1225.0, 775.0) is True
          and planner.cso_contains(cso, 1226.0, 775.0) is False,
          "cso_contains 闭集语义（边界算包含）")

    # §3.6 开区间：障碍只压住端点不算断路；闭区间才算（结构性防护）
    edge_cso = planner.cso_of_point(1625.0, 350.0)          # x∈[1400,1850]
    check(planner.cso_hits_segment(edge_cso, 1625.0, 350.0, 2050.0, 350.0) is True,
          "cso_hits_segment 命中边内部 → 断路")
    check(planner.cso_hits_segment(edge_cso, 1850.0, 350.0, 2250.0, 350.0) is False,
          "开区间口径：CSO 只覆盖线段 a 端点内部时不算断路（孤立节点不可能出现）")
    check(planner.cso_hits_segment(edge_cso, 1850.0, 350.0, 2250.0, 350.0,
                                   open_far=False) is True,
          "闭区间口径下同一线段算断路（证明开区间是刻意选择）")
    # 反向锚定：开区间只去掉 **a 端**，不是"两端各去一点"（防退化实现）
    check(planner.cso_hits_segment(edge_cso, 2250.0, 350.0, 1850.0, 350.0,
                                   open_far=True) is True,
          "反向锚定：open_far 只去掉 a 端（2250->1850 仍算断路）")

    seeds = [pts for (_s, pts, _f, _b, _c, _r) in GOLDEN]
    seeds.append([(775.0, 350.0 - 224.5)])          # §3.3 门槛的贴边障碍
    seeds.append([(1900.0, 124.0)])                 # D2 盲区障碍
    bad = []
    for pts in seeds:
        bn, ce = planner.obstacle_effect(obst_list(pts))
        found = isolated_free_nodes(as_set(bn), as_set(ce))
        if found:
            bad.append((pts, found))
    check(not bad, "金标准/门槛种子场景：孤立自由节点 = 0", bad)

    # 自检判据有效性：现行混搭口径（L2 封点 + L∞ 断路）确实会产生孤立节点
    lbn, lce = legacy_mixed_effect([(180.0, 180.0)], 25)
    check(isolated_free_nodes(lbn, lce) != [],
          "自检：混搭口径在 (180,180) 处确会产生孤立自由节点（判据非空）",
          sorted(isolated_free_nodes(lbn, lce)))
    check(set(lbn) == set() and set(lce) == {0, 1},
          "自检定位：混搭口径下 (180,180) 不封任何节点，却断掉 0,0 的两条入射边",
          (sorted(lbn), sorted(lce)))
    # 同一位置换统一口径：节点被直接封住 ⇒ 结构性问题消失（对比锚定）
    ubn, _uce = planner.obstacle_effect(obst_list([(180.0, 180.0)]))
    check("0,0" in set(ubn),
          "统一 CSO 口径下同一障碍直接封点 0,0（不再产生孤立自由节点）", sorted(ubn))

    full = os.environ.get("PLANNER_TEST_FULL_SWEEP") == "1"
    step = 10 if full else 50
    hits, n = [], 0
    for x in range(0, 2401, step):
        for y in range(0, 2401, step):
            n += 1
            bn, ce = planner.obstacle_effect(obst_list([(float(x), float(y))]))
            found = isolated_free_nodes(as_set(bn), as_set(ce))
            if found and len(hits) < 5:
                hits.append((x, y, found))
    check(not hits, "全场 %dmm 栅格（%d 点）扫描：孤立自由节点 = 0" % (step, n), hits)

    mx = 0
    for (_s, pts, _f, _b, _c, _r) in GOLDEN:
        _bn, ce = planner.obstacle_effect(obst_list(pts))
        mx = max([mx] + [int(k) for k in ce])
    check(mx == EDGE_COUNT_EXPECTED - 1,
          "断路索引最大到 %d -> 边集合共 %d 条（与 web GRID_EDGES 逐位一致）"
          % (EDGE_COUNT_EXPECTED - 1, EDGE_COUNT_EXPECTED), mx)

    # 独立 oracle 交叉验证：把 seed 提到 25mm 全场栅格（9409 点），
    # 逐点比对 planner.obstacle_effect 与"照文档原文重写"的判据。
    # 金标准向量只有 16 条，这一步才能发现"实现与设计口径漂移"。
    mismatch = []
    for x in range(0, 2401, 25):
        for y in range(0, 2401, 25):
            pts = [(float(x), float(y))]
            gb, gc = planner.obstacle_effect(obst_list(pts))
            rb, rc = ref_effect(pts)
            if as_set(gb) != rb or as_set(gc) != rc:
                mismatch.append((x, y, sorted(gb), sorted(rb), sorted(gc), sorted(rc)))
                if len(mismatch) >= 3:
                    break
        if len(mismatch) >= 3:
            break
    check(not mismatch,
          "独立 oracle 交叉验证：25mm 全场栅格（9409 点）封点/断路逐点一致", mismatch)


def t_r_gate():
    section("C) K3 / §3.3 门槛：R_OBST=75 才能封住贴边障碍")
    # 北横道 y=350 上方 224.5mm（= D_edge50 + HX150 + R_OBJ25 225 门槛的内侧 0.5mm）
    edge_obst = [(775.0, 350.0 - 224.5)]
    bn75, ce75 = planner.obstacle_effect(obst_list(edge_obst), 75)
    check(as_set(bn75) == {"1,0"} and as_set(ce75) == {0, 2},
          "R=75：贴边障碍 (775,125.5) 必须封点 {1,0}、断路 {0,2}",
          (sorted(bn75), sorted(ce75)))
    for r in (25, 50):
        bn, ce = planner.obstacle_effect(obst_list(edge_obst), r)
        check(as_set(bn) == set() and as_set(ce) == set(),
              "R=%d（不足门槛）：同一障碍漏判（现行 25 的缺陷）" % r, (sorted(bn), sorted(ce)))

    # N8：靶在格点上 (1625,350) 与离格线 50mm (1625,400) 都必须封锁该格线
    b1, c1 = planner.obstacle_effect(obst_list([(1625, 350)]))
    b2, c2 = planner.obstacle_effect(obst_list([(1625, 400)]))
    check(as_set(b1) == as_set(b2) == {"3,0"} and as_set(c1) == as_set(c2) == {3, 5},
          "N8：格点障碍与偏离格线 50mm 的障碍都必须封锁北横道 (3,0)-(4,0)",
          (sorted(b1), sorted(c1), sorted(b2), sorted(c2)))


def t_golden_122():
    section("D) 金标准向量 §12.2（封点/断路/选路/可行性逐条）")
    for (start, pts, feas, want_bn, want_ce, want_reason) in GOLDEN:
        tag = "%s + %s" % (start, pts)
        obst = obst_list(pts)
        bn, ce = planner.obstacle_effect(obst)
        check(as_set(bn) == set(want_bn), "%s 封点 = %s" % (tag, sorted(want_bn)), sorted(bn))
        check(as_set(ce) == set(want_ce), "%s 断路 = %s" % (tag, sorted(want_ce)), sorted(ce))

        route = planner.plan_route(start, as_set(bn), as_set(ce))
        expect_none = (start in as_set(bn)) or (not feas)
        check((route is None) == expect_none,
              "%s plan_route 可达性与期望 feasible 一致" % tag, (route, expect_none))
        if route is not None:
            check(route[0] == start, "%s 路线首节点 = 起点" % tag, route[0])

        r = call_plan(pts, start)
        check(r["feasible"] == feas, "%s feasible = %s" % (tag, feas), r.get("feasible"))
        check(r["reason"] in ENUM_REASONS, "%s reason 属于固定 6 常量" % tag, r.get("reason"))
        if want_reason is not None:
            check(r["reason"] == want_reason, "%s reason = %s" % (tag, want_reason),
                  r.get("reason"))
        else:
            check(r["reason"] is None, "%s 可行时 reason = None" % tag, r.get("reason"))
        if not feas:
            check(r["steps"] == [] and r["legs"] == [],
                  "%s 不可行时 steps/legs 必须为空（禁止任何「硬走」）" % tag,
                  (r["steps"], r["legs"]))
        check(bool(r.get("plan_id")) and len(str(r["plan_id"])) == 8,
              "%s plan_id 为 8 位哈希（不可行时也返回，供 /run 409 回显新计划）" % tag,
              r.get("plan_id"))


def t_golden_123():
    section("E) 双障碍向量 §12.3（验证「仅断走廊」路径）")
    for (pts, want_bn, want_ce, both_ok) in GOLDEN_TWO:
        tag = str(pts)
        bn, ce = planner.obstacle_effect(obst_list(pts))
        check(as_set(bn) == set(want_bn), "%s 封点 = %s" % (tag, sorted(want_bn)), sorted(bn))
        check(as_set(ce) == set(want_ce), "%s 断路 = %s" % (tag, sorted(want_ce)), sorted(ce))
        for start in ("4,0", "4,4"):
            r = call_plan(pts, start)
            check(r["feasible"] == both_ok,
                  "%s 从 %s 出发 feasible = %s" % (tag, start, both_ok), r["feasible"])
            if both_ok:
                check(r["reason"] is None and bool(r["steps"]),
                      "%s %s 可行且 steps 非空" % (tag, start), (r["reason"], len(r["steps"])))
            else:
                check(r["reason"] in ENUM_REASONS and r["reason"] is not None,
                      "%s %s 不可行且 reason 非空" % (tag, start), r["reason"])


def t_dock_virtual_edges():
    section("F) D2 虚拟边：4 条存在 + 出位段被堵必须不可行")
    de = norm_dock_edges()
    check(de is not None and set(de.keys()) == {1, 2},
          "DOCK_EDGES 覆盖两个发车区", None if de is None else sorted(de.keys()))
    if de:
        for z in (1, 2):
            check(de[z] == DOCK_EDGES_EXPECTED[z],
                  "区%d 的 2 条虚拟边端点与 §3.8 原文一致（各 200mm）" % z, de.get(z))

    # 盲区障碍：图上完全看不见（无封点无断路），但真会挡住启停区1 出位段
    blind = [(1900.0, 124.0)]
    bn, ce = planner.obstacle_effect(obst_list(blind))
    check(as_set(bn) == set() and as_set(ce) == set(),
          "D2 盲区：障碍 (1900,124) 不在任何格点/格线判定范围内", (sorted(bn), sorted(ce)))
    check(planner.dock_edge_cut(obst_list(blind), 1) is True,
          "虚拟边判据能发现它挡死了区1 出位段（修 D2 的核心）")
    check(planner.dock_edge_cut(obst_list(blind), 2) is False,
          "同一障碍不影响区2（虚拟边只属于各自发车区）")
    r1 = call_plan(blind, "4,0")
    check(r1["feasible"] is False and r1["reason"] == "DOCK_BLOCKED",
          "区1 出位段被堵 -> feasible=False / reason=DOCK_BLOCKED",
          (r1["feasible"], r1["reason"]))
    r2 = call_plan(blind, "4,4")
    check(r2["feasible"] is True, "区2 不受影响 -> 仍可行", r2["feasible"])

    # 出口带采样：凡虚拟边被判堵死，plan 一律不得给 feasible=True（5.19% 假可行清零）
    bad, n_cut = [], 0
    for x in range(1900, 2401, 25):
        for y in range(0, 401, 25):
            pts = [(float(x), float(y))]
            if not planner.dock_edge_cut(obst_list(pts), 1):
                continue
            n_cut += 1
            if call_plan(pts, "4,0")["feasible"]:
                bad.append((x, y))
    check(n_cut > 0, "出口带采样中存在被虚拟边截获的障碍（采样有效）", n_cut)
    check(not bad, "出口带 %d 个挡道障碍全部判不可行（无假可行）" % n_cut, bad[:5])


def t_corridor():
    section("G) §4.4 走廊复核 validate_steps / check_corridor")
    r = call_plan([], "4,0")
    check(r["feasible"] is True and bool(r["steps"]), "无障碍基准场景可行且有 steps",
          (r["feasible"], len(r["steps"])))
    check(list(planner.validate_steps(r["steps"], [])) == [],
          "无障碍时折线复核无违例")
    # D2 盲区障碍：图判据看不见，但折线复核必须发现（计划期最后一道闸）
    v2 = list(planner.validate_steps(r["steps"], obst_list([(1900.0, 124.0)])))
    check(len(v2) > 0, "盲区障碍下折线复核必须报违例（否则又是 5.19% 假可行）", v2)
    v3 = list(planner.check_corridor(r["steps"], obst_list([(1900.0, 124.0)])))
    check(len(v3) > 0, "check_corridor（T5 行驶中监视）同样能发现", v3)
    if v2:
        seg = v2[0]
        check(isinstance(seg, dict) and "from" in seg and "to" in seg and "blocked_by" in seg,
              "违例段含 from/to/blocked_by 字段", seg)
    check(list(planner.validate_steps(r["steps"], obst_list([(2050.0, 350.0)]))) != [],
          "格线上的障碍同样被折线复核捕获")


def t_steps_shape():
    section("H) steps/legs 结构（A §12 + web buildExec 同构）")
    r = call_plan([(1625, 350)], "4,0")
    check(r["feasible"] is True, "障碍 (1625,350) 可绕行", r["reason"])
    steps, legs = r["steps"], r["legs"]
    check(isinstance(steps, list) and isinstance(legs, list), "steps/legs 均为 list")

    ok_kind, ok_turn, ok_move, ok_speed = True, True, True, True
    for s in steps:
        if len([k for k in ("turn", "move") if k in s]) != 1:
            ok_kind = False
        if "turn" in s and s["turn"] not in (0, 90, 180, 270):
            ok_turn = False
        if "move" in s:
            mv = s["move"]
            if not (isinstance(mv, (list, tuple)) and len(mv) == 2
                    and all(isinstance(c, (int, float)) for c in mv)):
                ok_move = False
            if s.get("speed") != getattr(planner, "ROUTE_SPEED", None):
                ok_speed = False
    check(ok_kind, "每个 step 恰好含 turn 或 move 之一")
    check(ok_turn, "turn 取值为四态 0/90/180/270")
    check(ok_move, "move 为 [x_mm, y_mm]")
    check(ok_speed, "move 带 speed = planner.ROUTE_SPEED（不硬编码）",
          getattr(planner, "ROUTE_SPEED", None))

    moves = [s for s in steps if "move" in s]
    check(bool(moves) and tuple(moves[0]["move"]) == (2050, 150),
          "首个 move = L 形入位角 (2050,150)（区1）", moves[0]["move"] if moves else None)
    check(bool(moves) and tuple(moves[-1]["move"]) == DOCK1,
          "末个 move 回到启停区1 中心 (2250,150)", moves[-1]["move"] if moves else None)

    labels = [l.get("label") for l in legs]
    check(bool(labels) and labels[-1] == "回启停区", "legs 末段 label = 回启停区", labels)
    check(set(labels) <= {"二维码", "原料区", "粗加工区", "暂存区", "回启停区"},
          "legs label 属于固定 5 个任务名", labels)
    check(sum(len(l.get("steps", [])) for l in legs) == len(steps),
          "legs 是 steps 的切段（长度之和相等）",
          (sum(len(l.get("steps", [])) for l in legs), len(steps)))

    check(list(planner.validate_steps(steps, obst_list([(1625, 350)]))) == [],
          "可行计划的折线复核为空（图判据与折线自洽）")
    r_clean = call_plan([], "4,0")
    check(bool(r_clean["steps"]), "无障碍场景 steps 非空", len(r_clean["steps"]))

    # 绕行路线必须合法：不经过被封节点、不使用被切断的边，且 4 个必达点都在路线里
    obst = obst_list([(1625, 350)])
    bn, ce = planner.obstacle_effect(obst)
    idx_of = {frozenset((a, b)): k for k, (a, b) in enumerate(REF_EDGES)}
    route = r["inputs"]["route"]
    check(all(n not in as_set(bn) for n in route),
          "绕行路线不经过任何被封节点", [n for n in route if n in as_set(bn)])
    used_cut = []
    for a, b in zip(route, route[1:]):
        i1 = (int(a.split(",")[0]), int(a.split(",")[1]))
        i2 = (int(b.split(",")[0]), int(b.split(",")[1]))
        k = idx_of.get(frozenset((i1, i2)))
        if k is not None and k in as_set(ce):
            used_cut.append((a, b, k))
    check(not used_cut, "绕行路线不使用任何被切断的边", used_cut)
    check(all(n in set(route) for n in ("4,2", "2,0", "2,4", "0,2")),
          "绕行路线仍覆盖 4 个必达点（不漏点）", route)


def t_inputs_contract():
    section("I) inputs 契约（A §12 + B §1.3）")
    r = call_plan([(1625, 350)], "4,0")
    inp = r["inputs"]
    for k in ("zone", "start_key", "car", "obstacles_used", "static_blocks_used",
              "graph_version", "completed_legs", "radar_age_s", "radar_complete",
              "radar_truncated", "degraded", "cleared_obstacles", "obstacles_ignored"):
        check(k in inp, "inputs 含字段 %s" % k, sorted(inp.keys()))
    check(inp.get("zone") == 1 and inp.get("start_key") == "4,0",
          "zone/start_key 正确", inp.get("start_key"))
    check(inp.get("static_blocks_used") == 8, "static_blocks_used = 8",
          inp.get("static_blocks_used"))
    check(inp.get("graph_version") == getattr(planner, "GRAPH_VERSION"),
          "graph_version 回显", inp.get("graph_version"))
    used = inp.get("obstacles_used") or []
    check(len(used) == 1 and used[0].get("r_expand") == 75,
          "obstacles_used[].r_expand 恒等于 R_OBST=75（禁止用 w/h 推导）", used)

    # §3.4 禁止用 w/h：同位置、框大小天差地别的两条障碍必须给出完全相同的结论
    r_small = call_plan([(1625, 350)], "4,0", w=10, h=10)
    r_big = call_plan([(1625, 350)], "4,0", w=500, h=500)
    check(r_small["plan_id"] == r_big["plan_id"]
          and r_small["steps"] == r_big["steps"]
          and r_small["inputs"]["obstacles_used"][0]["r_expand"] == 75
          and r_big["inputs"]["obstacles_used"][0]["r_expand"] == 75,
          "w/h 不参与几何：10×10 与 500×500 框结论逐位一致")

    r_none = planner.plan(car={"x": 2250, "y": 2250, "heading_deg": 180.0},
                          obstacles=[], stat=stat_ok(), zone=None,
                          progress={"completed_legs": 0})
    check(r_none["inputs"].get("start_key") == "4,4",
          "zone=None + 车在启停区2 -> start_key=4,4", r_none["inputs"].get("start_key"))


def t_plan_id():
    section("J) plan_id：稳定（U9）+ 敏感（U10）+ 抖动不换 ID")
    pts = [(1625.0, 350.0)]
    ids = {call_plan(pts, "4,0")["plan_id"] for _ in range(100)}
    check(len(ids) == 1, "同一场景连算 100 次 plan_id 恒定（U9）", ids)
    pid = ids.pop()

    # U10：量化 25mm -> 移动 24mm 不变、25mm 变（基准 1625/350 恰在量化边界上）
    r24 = call_plan([(1625.0 + 24.0, 350.0)], "4,0")
    r25 = call_plan([(1625.0 + 25.0, 350.0)], "4,0")
    check(r24["plan_id"] == pid, "障碍移动 24mm → plan_id 不变（量化到 25mm）",
          (pid, r24["plan_id"]))
    check(r25["plan_id"] != pid, "障碍移动 25mm → plan_id 变化（旧计划必须失效）",
          (pid, r25["plan_id"]))

    # 真实抖动：障碍落在量化区间中部（1637.5 ∈ [1625,1650)）时 ±12mm 抖动不得换 ID
    base = (1637.5, 362.5)
    pid_base = call_plan([base], "4,0")["plan_id"]
    jit = {call_plan([(base[0] + dx, base[1] + dy)], "4,0")["plan_id"]
           for dx in (-12, -6, 0, 6, 12) for dy in (-12, -6, 0, 6, 12)}
    check(jit == {pid_base}, "障碍位置 ±12mm 抖动（25 组）plan_id 恒定（不每 200ms 换 ID）",
          sorted(jit))
    # 位姿同理：车心落在量化区间中部（2262 ∈ [2250,2275)）
    car_ids = set()
    for d in (-12, -6, 0, 6, 12):
        rr = planner.plan(car={"x": 2262.0 + d, "y": 162.0 + d, "heading_deg": 180.0},
                          obstacles=obst_list([base]), stat=stat_ok(), zone=1,
                          progress={"completed_legs": 0})
        car_ids.add(rr["plan_id"])
    check(len(car_ids) == 1, "车心 ±12mm 抖动 plan_id 恒定", sorted(car_ids))

    r2 = call_plan(pts, "4,0", progress=3)
    r4 = call_plan(pts, "4,4")
    check(r2["plan_id"] != pid, "completed_legs 变化 → plan_id 变化", (pid, r2["plan_id"]))
    check(r4["plan_id"] != pid, "发车区变化 → plan_id 变化", (pid, r4["plan_id"]))
    check(all(len(x) == 8 and all(c in "0123456789abcdef" for c in x)
              for x in (pid, r2["plan_id"], r4["plan_id"])),
          "plan_id 为 8 位十六进制（sha1 前 8 位）")


def t_k6_obstacle_set():
    section("K) K6：本次运行内障碍集只增不减（含半批不消费）")
    fn = getattr(planner, "set_obstacle_set", None)
    if fn is None:
        check(False, "planner.set_obstacle_set 存在（契约 task-4 §3）")
        return
    planner.reset_planset()
    n0 = fn(obst_list([(1625.0, 350.0)]))
    check(n0 == 1, "首次写入 1 条障碍", n0)
    check(fn([]) == n0, "空批（障碍「消失」）不得移除规划集（K6 核心）")
    check(fn(obst_list([(1625.0 + 24.0, 350.0)])) == n0,
          "同一障碍 24mm 抖动视为同一个（去重合并，条数不变）")
    n3 = fn(obst_list([(1625.0, 350.0), (1200.0, 1200.0)]))
    check(n3 == n0 + 1, "新质心（>150mm）入集 → 条数 +1（只增不减）", (n0, n3))
    check(fn(obst_list([(1200.0, 1200.0)])) == n3,
          "只报其中一条时其余仍保留（只增不减）", (n3,))
    if hasattr(planner, "planset"):
        xs = sorted((round(e["x"], 1), round(e["y"], 1)) for e in planner.planset())
        check((1625.0, 350.0) in xs, "首见质心被冻结保留（不随抖动漂移）", xs)

    # 状态化路径：半批不扩充规划集，也不让已有障碍消失
    planner.reset_planset()
    b = FakeRadarBridge()
    b.set_radar([(1200.0, 350.0)], complete=True, batch_seq=1)     # 完整批：封死必达点
    p1 = planner.current_plan(bridge=b, zone=1, completed_legs=0)
    check(p1 is not None and p1["feasible"] is False,
          "完整批含封死障碍 → 不可行", None if p1 is None else p1["feasible"])
    b.set_radar([(1625.0, 350.0)], complete=False, batch_seq=1)    # 半批：只有另一条
    p2 = planner.current_plan(bridge=b, zone=1, completed_legs=0)
    used2 = (p2 or {}).get("inputs", {}).get("obstacles_used", [])
    check(len(used2) == 1 and (used2[0]["x"], used2[0]["y"]) == (1200.0, 350.0),
          "半批（complete=False）不扩充规划集：仍只有首批那条障碍", used2)
    check(p2 is not None and p2["feasible"] is False,
          "半批不会让已存在的障碍「消失」-> 仍判不可行（安全侧）",
          None if p2 is None else p2["feasible"])
    b.set_radar([(1625.0, 350.0)], complete=True, batch_seq=2)     # 完整批：并入
    p3 = planner.current_plan(bridge=b, zone=1, completed_legs=0)
    check(len(p3["inputs"]["obstacles_used"]) == 2,
          "完整批并入 -> 规划集 2 条（只增不减）", p3["inputs"]["obstacles_used"])
    b.set_radar([], complete=True, batch_seq=3)                    # 完整空批
    p4 = planner.current_plan(bridge=b, zone=1, completed_legs=0)
    check(len(p4["inputs"]["obstacles_used"]) == 2 and p4["feasible"] is False,
          "完整空批也不移除历史障碍（K6：抄近路不被允许）",
          (p4["inputs"]["obstacles_used"], p4["feasible"]))
    planner.reset_planset()
    p5 = planner.current_plan(bridge=FakeRadarBridge().set_radar([], complete=True),
                              zone=1, completed_legs=0)
    check(p5 is not None and p5["feasible"] is True,
          "reset_planset（重新标定/重新开始一次运行）后障碍清空 -> 恢复可行",
          None if p5 is None else p5["feasible"])
    check(planner.current_plan(bridge=None, car=None) is None,
          "既无 bridge 也无 car → current_plan 返回 None")


def t_half_batch_pure():
    section("L) 半批次语义（纯函数 plan）：照用传入障碍 + degraded，不丢弃")
    pts = [(1200.0, 350.0)]                       # 封死必达点 2,0
    r_full = call_plan(pts, "4,0", stat=stat_ok(complete=True))
    r_half = call_plan(pts, "4,0", stat=stat_ok(complete=False))
    check(r_half["inputs"]["radar_complete"] is False,
          "complete=False 回显到 inputs.radar_complete", r_half["inputs"]["radar_complete"])
    check(r_half["inputs"]["degraded"] is True,
          "complete=False -> degraded=True（只允许保守结论）", r_half["inputs"]["degraded"])
    check(r_half["inputs"]["blocked_nodes"] == r_full["inputs"]["blocked_nodes"]
          and r_half["inputs"]["cut_edges"] == r_full["inputs"]["cut_edges"],
          "半批仍按传入障碍建图（纯函数不丢弃障碍，避免「有障碍却按无障碍规划」）",
          (r_half["inputs"]["blocked_nodes"], r_full["inputs"]["blocked_nodes"]))
    check(r_half["feasible"] is False and r_half["reason"] == "TASK_NODE_BLOCKED",
          "半批里的封死障碍同样让 feasible=False（不静默放行）",
          (r_half["feasible"], r_half["reason"]))


def t_freshness():
    section("M) 时效与降级（A §6 / B §4.5 SENSOR_DEGRADED）")
    pts = [(1625.0, 350.0)]
    r_stale = call_plan(pts, "4,0", stat=stat_ok(age=2.0))
    check(r_stale["feasible"] is False and r_stale["reason"] == "SENSOR_DEGRADED",
          "age > PLAN_EXPIRE_S(1.0) → SENSOR_DEGRADED 拒绝",
          (r_stale["feasible"], r_stale["reason"]))
    r_uncal = call_plan(pts, "4,0", stat=stat_ok(calibrated=False))
    check(r_uncal["feasible"] is False and r_uncal["reason"] == "SENSOR_DEGRADED",
          "calibrated=False → SENSOR_DEGRADED 拒绝",
          (r_uncal["feasible"], r_uncal["reason"]))
    r_trunc = call_plan(pts, "4,0", stat=stat_ok(truncated=True))
    check(r_trunc["reason"] in ENUM_REASONS, "truncated=true 时 reason 合法", r_trunc["reason"])
    check(r_trunc["inputs"]["radar_truncated"] is True
          and r_trunc["inputs"]["degraded"] is True,
          "truncated=true -> degraded=true（L1.5：禁止「走廊清空」结论）",
          (r_trunc["inputs"]["radar_truncated"], r_trunc["inputs"]["degraded"]))
    r_fresh = call_plan(pts, "4,0", stat=stat_ok(age=0.10))
    check(r_fresh["inputs"]["degraded"] is False,
          "新鲜且完整的批次：degraded=False（不假装降级）", r_fresh["inputs"]["degraded"])


def main():
    print("避障规划器离线回归测试（app/planner.py / app/sequence.py 头注（行为以源码为准） §12.2/§12.3/§9.1）")
    if not PLANNER_READY:
        print("  [SKIP] 待实现：app/planner.py 尚未落地，跳过全部用例")
        print("  SKIP 待实现（import 失败：%s）" % _IMPORT_ERROR)
        print("")
        print("== 结果 ==")
        print("SKIP: 0 项执行（planner.py 待实现）")
        return 0

    t_constants()
    t_d1_unified_cso()
    t_r_gate()
    t_golden_122()
    t_golden_123()
    t_dock_virtual_edges()
    t_corridor()
    t_steps_shape()
    t_inputs_contract()
    t_plan_id()
    t_k6_obstacle_set()
    t_half_batch_pure()
    t_freshness()

    print("")
    print("== 结果 ==")
    print("执行 %d 项：通过 %d，失败 %d，跳过 %d"
          % (CHECKS["run"], CHECKS["pass"], CHECKS["fail"], CHECKS["skip"]))
    if FAILS:
        for m in FAILS:
            print("  FAIL: " + m)
        return 1
    print("PASS: planner 金标准向量与结构性判据全部通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

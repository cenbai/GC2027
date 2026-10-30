# -*- coding: utf-8 -*-
"""避障路径规划器（桥内决策核）——行为以本文件与 tests/test_planner.py 为准。

定位（第一章 §1 K4 裁决）：决策落在桥内本模块，直读 bridge.snapshot()、直调
sequence.run_sequence()，不走 HTTP；前端只显示 + 播预演 + 触发。

════════════════════════ 本文件实现的设计条款 ════════════════════════
§3.1 统一 CSO（车心禁止区）：静态几何块 = 矩形外扩 150mm；点障碍 = "矩形与圆 Minkowski
     和的**外接矩形**"（尖角口径）。封点与断路**同一口径**（修 D1：现行 L2 封点 + L∞ 断路
     的混搭会产生"孤立自由节点"，本模块用同一套尖角 CSO 消除该结构性问题）。
§3.3 膨胀半径 R_OBST = 75 = R_OBJ 25 + R_SIGMA 25 + R_SAFE 25（严格门槛 D_edge50+HX150 ≥ 225）。
§3.4 障碍尺寸 w/h **不参与几何判定**（实测雷达框 10~20mm 与真实 φ50 不相关），
     一律"点 + R_OBST"；w/h 只进 inputs/日志/显示。
§3.6 断路判据用开区间（去掉 a 端点，t>0 起采样），与 §12 金标准向量同一模型。
§3.7 只使用 0 ≤ x,y ≤ 2400 的障碍（固件已按 0..2450 裁剪，这里再裁一次）。
§3.8 4 条虚拟边 DOCK_EDGES（dock→入位角→首格点，各 200mm）：只属对应发车区，
     不并入 GRID_EDGES；任一不可通行 ⇒ 该区不可用（reason=DOCK_BLOCKED）。修 D2
     （现行 5.19% 的"可行"计划实际会撞，100% 由出位/回位段造成）。
§4.2 选路：逐段串行 BFS（边权全等 425mm，BFS 与 Dijkstra 等价；顺序确定、可复现）。
§4.3 可行性判据多层：起点未封 + 任务链可通 + 4 个 TASK_NEED 全访问 + validate_steps 空
     + 虚拟边不堵。任一为假 → feasible=false + 对应 reason。
§4.4 validate_steps：把 build_exec 的折线（**含 dock 起点**）逐段做 CSO 相交复核，
     返回违例段；空 = 通过。它不产生新路线，只把"图说可行但折线会撞"拉回 false。
§4.5 无解三级降级：L1 单格绕行 = 正常 BFS（无额外代码）；L2 任务顺序重排
     （PLANNER_REORDER_EN，默认关）；L3 拒绝 + 人处理（**不允许人工强制下发**，用户裁决 K5）。
§5.4 plan_id：sha1 前 8 位；位姿与障碍**量化到 25mm** 再入哈希（否则每 200ms 抖动换 ID，
     前端"真实运行"永远 409）。
§6 / 用户裁决 K6：本次运行内障碍集**只增不减**（PLANNER_CLEAR_BATCHES=0），
     "消失"不移除；只在"重新标定 / 重新开始一次运行"时重置（reset_planset）。

════════════════════════ 与文档不一致处（照现值实现，已核对源码）════════════════════════
1) steps 里 move 的 speed = ROUTE_SPEED = **1000 mm/s**（web/index.html:833 现值），
   文档正文个别处写 500（web 面板文案 :325 与注释 :1402 未同步）。以**代码现值 1000** 为准。
   依据：Lead 复核表"ROUTE_SPEED 代码与文档不一致：属实，web:833 = 1000"。
2) PLAN_EXPIRE_S 本模块取 B §8 / A §5.2 的 **1.0s**；app/params.py 现值 3.0（另一份桥侧
   常量）。二者需由 Lead 统一，否则"雷达过期"门限在桥内不一致。以设计文档为准。
3) 本模块只额外 import 同包 app/params.py 的 **CORNER_R_MM**（桥内 0x0C 调试通路的
   圆弧复核半径，纯数值、无硬件依赖；按"与固件 κ 连续圆角 90° 最大内切深度 38.9mm 等效"
   定标为 94mm，不是固件常量，见 §4.4b），其余常量仍在本文件，保证 planner
   纯标准库、可离线导入；不 import bridge/protocol，也不发起任何串口/网络动作（零动作）。

坐标/单位：场地系 x 右为正、y 下为正，原点=场地左上角；长度为 mm；航向为度
（0 右/东、90 下/南、180 左/西、270 上/北），目标航向一律四态。
"""

import hashlib
import math
import time
from collections import deque

from . import params       # 只取 CORNER_R_MM（桥内 0x0C 圆弧复核半径，与固件 κ 连续圆角等效，见 §4.4b）

# ══════════════════ §8 参数总表（初值；集中此处，勿散落逻辑里）══════════════════
# ── 几何 ──
HX = 150                        # 车体外接矩形半宽（车体 300×300，命题文档上限）
HY = 150
CAR_CLEAR = {"halfX": HX, "halfY": HY}
FIELD = 2400                    # 场地边长（场地系 0..2400）
EDGE_MM = 425                   # 相邻格点间距（现状 web/index.html:781-794）

# ── 膨胀（§3.3 门槛推导；R_OBST 改小会漏判贴边障碍）──
R_OBJ = 25                      # φ50 障碍标称半径（命题文档）
R_SIGMA = 25                    # 尺寸不可靠（框 10~20mm 与真实不相关）+ 位置残差（实测 8mm）
R_SAFE = 25                     # 剩余安全余量（标定误差/里程计漂移/转向残差）
R_OBST = R_OBJ + R_SIGMA + R_SAFE   # = 75mm ← 门槛 = D_edge(50) + HX(150) ≥ 225

# ── 时效与迟滞（承接 A §5.2）──
PLAN_TICK_MS = 200              # 规划器采样周期（与雷达批次同频）
PLAN_FRESH_S = 0.5              # 新鲜窗：> 此值只允许"保守用途"
PLAN_EXPIRE_S = 1.0             # 过期窗：> 此值视为没有有效障碍信息（见文件头差异 2）
PLANNER_CLEAR_BATCHES = 0       # 【用户裁决 K6】0 = 障碍不因"消失"被移除（赛时障碍不变）
PLANNER_MATCH_MM = 150          # 障碍身份门限（与固件 RADAR_OBST_MATCH_MM 同口径）

# ── 触发（⚠ 全部为死代码，见下）──────────────────────────────
# 【用户裁决 K8·2026-10-07：T4/T5/T7/T8 运行期安全网**挂起**，
#   待机械臂抓取全链路完成后再解锁】
# 下面几个常量**只是设计文档的占位**，当前**没有任何调用点**（全仓只有定义）。
# 它们代表"运行期自动触发"（T4 偏离重规划 / T5 走廊被侵入立刻 0x02 STOP /
# T7 感知异常 STOP / T8 BOOT STOP），本轮明确**不实现**：
#   · 不要把它们接线成"自动发命令"——跑图期间自动改目标/刹车牵涉序列语义、
#     NAV 排队（不是抢占）与急停后果，属独立工程，须与机械臂抓取链路一起设计；
#   · 当前口径：运行期**没有任何自动刹停**，0x02 STOP 唯一产生点是 POST /stop；
#     安全靠"发车闸门 + 人工急停 + 速度上限"（面板已如实标注）。
# 解锁时需一并处理 §7.3 已标注的问题（0x02 清队列且不发 ARRIVED ⇒ sequence 等满 30s）。
REPLAN_ON_DEVIATION_MM = 50     # T4 位置偏差门限（挂起·未接线）
REPLAN_ON_DEVIATION_DEG = 5     # T4 航向偏差门限（挂起·未接线）
STOP_ON_CORRIDOR_HIT = True     # T5 走廊被侵入 → 0x02 STOP（挂起·未接线）

# ── 开关 ──
PLANNER_REORDER_EN = False      # L2 任务顺序重排（默认关，比赛强制物料顺序）
PLANNER_DYNAMIC_EN = False      # 动态障碍假设（挂起·未实现，见上 K8）
GRAPH_VERSION = 6               # 节点图 + 判据版本号（判据变化必须 +1 ⇒ plan_id 全变）
                                # 3 = 加入 0x0C 圆弧切角走廊复核（§4.4b），与 v2 相比判据更严
                                # 4 = 圆弧半径改与固件 κ 连续圆角等效（R=94，90° inset 38.9mm）；
                                #     修 R=200 把合法路径误判成 ARC_CORRIDOR_BLOCKED（§4.4b）
                                # 5 = 静态块内雷达点去重（STATIC_BLOCKS 内的平面反射点不再二次计账，
                                #     见 _dedupe_static_block_obstacles；Lead 2026-10-25 裁决）
                                # 6 = 去重边界扩为块面反射带（矩形外扩 R_SIGMA=25mm，雷达位置噪声同口径；
                                #     实测 (1854,757) 块外 4mm 反射点曾把 4,1 封掉）

# ── 0x0C 调试通路的圆弧复核半径（与固件 κ 连续圆角等效；唯一事实源 = app/params.py）──
# 固件走 κ 连续圆角（90° inset 38.9mm、T 185.1mm）；桥这边用恒半径圆弧近似做走廊复核，
# 半径按"最大内切深度相等"定标 = 94mm（inset 38.9mm）。旧值 200（inset 82.8mm）会把
# 合法路径误判成 ARC_CORRIDOR_BLOCKED（任务链车道中心距四角块 CSO 仅 50mm）。
CORNER_R_MM = float(params.CORNER_R_MM)

# ── plan_id ──
PLAN_ID_QUANT_MM = 25           # 位姿/障碍量化粒度（防每 200ms 抖动换 ID）

# ── 速度（web/index.html 的 ROUTE_SPEED 必须同值；见文件头差异 1）──
ROUTE_SPEED = 1000              # 连续路径腿速 mm/s（桥下发，前端只显示）
DOCK_HEADING = 180              # 上电车头朝西（朝暂存区）的场地系角

# ── reason 枚举（固定 6 个常量字符串 + None，便于测试断言）──
REASON_OK = None
REASON_DOCK_BLOCKED = "DOCK_BLOCKED"
REASON_TASK_NODE_BLOCKED = "TASK_NODE_BLOCKED"
REASON_NO_PATH = "NO_PATH"
REASON_CORRIDOR_BLOCKED = "CORRIDOR_BLOCKED"
REASON_ARC_CORRIDOR_BLOCKED = "ARC_CORRIDOR_BLOCKED"   # 圆弧切角撞静态块/障碍（0x0C）
REASON_SENSOR_DEGRADED = "SENSOR_DEGRADED"

# ══════════════════ 场地静态几何（§3.2；与 web/index.html:778-780 逐值一致）═════════
_RAW_ZONE = {"x": 1200 - 150, "y": 0, "w": 300, "h": 150}                 # 原料区转盘外接
_QR_ZONE = {"x": 2400 - 150, "y": int(1200 - 180 / 2), "w": 150, "h": 180}  # 二维码板
RAW_ZONE = _RAW_ZONE
QR_ZONE = _QR_ZONE

STATIC_BLOCKS = (
    {"x": 550, "y": 550, "w": 450, "h": 450},        # 四角块（把 (1,1)(3,1)(1,3)(3,3) 封死）
    {"x": 1400, "y": 550, "w": 450, "h": 450},
    {"x": 550, "y": 1400, "w": 450, "h": 450},
    {"x": 1400, "y": 1400, "w": 450, "h": 450},
    {"x": 0, "y": 910, "w": 150, "h": 580},          # 暂存区外框
    {"x": 910, "y": 2250, "w": 580, "h": 150},       # 粗加工区外框
    RAW_ZONE,                                        # 原料区转盘外接
    QR_ZONE,                                         # 二维码板
)
PLAN_OBSTACLES = list(STATIC_BLOCKS)                 # 静态场地几何（8 条），进图方式不变

# ══════════════════ 节点图（§3.2；与 web/index.html:781-794 逐位一致）═════════════
GRID_N = 5
GRID_X = (350, 775, 1200, 1625, 2050)
GRID_Y = (350, 775, 1200, 1625, 2050)
GRID = {"n": GRID_N, "x": list(GRID_X), "y": list(GRID_Y)}


def node_xy(key):
    """节点键 "i,j" → 场地坐标 {"x","y"}。"""
    i, j = key.split(",")
    return {"x": GRID_X[int(i)], "y": GRID_Y[int(j)]}


# 任务链（web/index.html:822-823）。**这是任务序列的唯一来源**：
# 站点级任务链由 mission_station_sequence() 从本表派生；测试/仿真/出图一律调它，禁止在别处硬编码。
#   TASK_SEQUENCE = 两趟任务点（节点键）：二维码 → 原料 → 粗加工 → 暂存 →（第二趟）原料 → 粗加工 → 暂存
#   起点 = 发车区 START_KEY，终点 = 回发车区（plan_route 的 return_to 默认回起点）
TASK_SEQUENCE = ("4,2", "2,0", "2,4", "0,2", "2,0", "2,4", "0,2")
TASK_NEED = ("4,2", "2,0", "2,4", "0,2")
NODE_NAME = {"4,0": "启停区1", "4,4": "启停区2", "4,2": "二维码",
             "2,0": "原料区", "2,4": "粗加工区", "0,2": "暂存区"}

# 任务点节点键 → 固件 route_station_id_t / protocol.GOTO_STATIONS 的站点编号
# （两侧同值：固件枚举 ROUTE_ST_*、桥 protocol.GOTO_STATIONS；改一处必须同批改另两处）
STATION_ID_OF_NODE = {"4,0": 0, "4,4": 1, "4,2": 2, "2,0": 3, "2,4": 4, "0,2": 5}

# 赛时任务点的语义别名（编号唯一来源仍是 STATION_ID_OF_NODE）
STATION_QR = STATION_ID_OF_NODE["4,2"]
STATION_RAW = STATION_ID_OF_NODE["2,0"]
STATION_ROUGH = STATION_ID_OF_NODE["2,4"]
STATION_TEMP = STATION_ID_OF_NODE["0,2"]


def mission_station_sequence(zone):
    """站点级任务链（唯一派生入口）：返回各段移动目标（不含起点；最后一项=回发车区）。

    语义 = docs/跑图方案.md 6.2 两趟展开表（站点级）：
      发车区 → 二维码 → 原料区 → 粗加工 → 暂存区 → 原料区 → 粗加工 → 暂存区 → 回发车区
    zone: 1=启停区1 出发，2=启停区2 出发。
    """
    start = START_KEY[int(zone)]
    return [STATION_ID_OF_NODE[k] for k in TASK_SEQUENCE] + [STATION_ID_OF_NODE[start]]


def mission_node_sequence(zone):
    """节点键版本（排障/回显用，与 mission_station_sequence 同源）。"""
    start = START_KEY[int(zone)]
    return list(TASK_SEQUENCE) + [start]


def mission_prefix_steps(zone):
    """任务码未知时的安全前缀：到二维码站并触发扫描。

    任务链以 TASK_SEQUENCE 首站为二维码；扫码成功后再派生完整 mission_steps。
    """
    z = int(zone)
    if z not in START_KEY:
        raise ValueError("zone 必须是 1 或 2")
    stations = mission_station_sequence(z)
    if not stations or stations[0] != STATION_QR:
        raise ValueError("任务链首站必须是二维码站")
    return [("GOTO", STATION_QR), ("TASK_CODE",)]


def mission_steps(zone, task):
    """完整任务步骤（站号 + 物料操作），仍从 TASK_SEQUENCE 派生。

    二维码扫描成功后由 routine 用本函数动态追加；物料操作只给批次号，具体
    颜色/环号/层数由 task_code.TaskCode 决定。
    """
    stations = mission_station_sequence(zone)
    seen = {}
    steps = []
    for sid in stations:
        steps.append(("GOTO", sid))
        occ = seen.get(sid, 0)
        seen[sid] = occ + 1
        if sid == STATION_QR:
            steps.append(("TASK_CODE",))
        elif sid == STATION_RAW and occ < 2:
            steps.append(("RAW_BATCH", occ))
        elif sid == STATION_ROUGH and occ < 2:
            steps.append(("ROUGH_PLACE", occ))
            steps.append(("ROUGH_PICKBACK", occ))
        elif sid == STATION_TEMP and occ < 2:
            steps.append(("TEMP_PLACE", occ))
    return steps
# 发车区（web/index.html:829-832）：1 = 启停区1（起点节点 4,0），2 = 启停区2（4,4）
DOCK = {1: {"x": 2250, "y": 150, "heading": DOCK_HEADING},
        2: {"x": 2250, "y": 2250, "heading": DOCK_HEADING}}
START_KEY = {1: "4,0", 2: "4,4"}
# 4 条虚拟边（§3.8，修 D2）：dock → 入位角 → 首格点，两段各 200mm。
# 不并入 GRID_EDGES（否则污染节点图对称性、影响两区之间的选路），只在"从该区出发/回该区"时判定。
DOCK_EDGES = {
    1: [((2250, 150), (2050, 150)), ((2050, 150), (2050, 350))],
    2: [((2250, 2250), (2050, 2250)), ((2050, 2250), (2050, 2050))],
}


def zone_of_start(start_key):
    """起点节点键 → 发车区号（4,4 → 2，其余 → 1，与 web zoneOf 同口径）。"""
    return 2 if start_key == "4,4" else 1


# ══════════════════ §3.9 几何原语 ══════════════════
def cso_of_point(ox, oy, r=None):
    """点障碍的车心禁止区（Minkowski 和的外接矩形，尖角口径）。

    CSO(o, R) = [ox-(HX+R), ox+(HX+R)] × [oy-(HY+R), oy+(HY+R)]
    ⚠ §3.4：R 恒为 R_OBST，**禁止**用障碍的 w/h 推导。
    """
    r = R_OBST if r is None else r
    return (ox - HX - r, oy - HY - r, ox + HX + r, oy + HY + r)


def cso_of_rect(b, r=0):
    """轴对齐矩形障碍 → CSO（矩形直接外扩车体半宽）。静态场地几何用。"""
    return (b["x"] - HX - r, b["y"] - HY - r,
            b["x"] + b["w"] + HX + r, b["y"] + b["h"] + HY + r)


def cso_contains(cso, px, py):
    """点是否落在 CSO 内（闭集，含边界）。"""
    x1, y1, x2, y2 = cso
    return x1 <= px <= x2 and y1 <= py <= y2


def cso_hits_segment(cso, ax, ay, bx, by, open_far=True):
    """CSO 是否与线段相交（按 ≤5mm 步长离散采样；格线最长 425mm → 85 点/边）。

    open_far=True：从参数 t>0 起采样（去掉 a 端点）—— §3.6 的结构性防护，
    使"障碍只压住端点"不会切断该端点所有入射边（孤立自由节点在数学上不可能出现）。
    """
    x1, y1, x2, y2 = cso
    dx, dy = bx - ax, by - ay
    length = math.hypot(dx, dy)
    n = max(1, int(math.ceil(length / 5.0)))
    start = 1 if open_far else 0
    for s in range(start, n + 1):
        t = s / float(n)
        px, py = ax + dx * t, ay + dy * t
        if x1 <= px <= x2 and y1 <= py <= y2:
            return True
    return False


def _ox(o):
    """取障碍 x（障碍一律 dict：{"x","y",...}，见 plan() 的入参口径）。"""
    return float(o["x"])


def _oy(o):
    """取障碍 y（障碍一律 dict：{"x","y",...}，见 plan() 的入参口径）。"""
    return float(o["y"])


# ══════════════════ §3.9 图构建（与现行 GRID/GRID_EDGES 逐位一致）══════════════
def static_blocked(i, j):
    """静态封点：格点被任一 PLAN_OBSTACLES 与车体外接矩形相交 → 封（web:786-791）。"""
    px, py = GRID_X[i], GRID_Y[j]
    for b in PLAN_OBSTACLES:
        if (px - HX < b["x"] + b["w"] and px + HX > b["x"] and
                py - HY < b["y"] + b["h"] and py + HY > b["y"]):
            return True
    return False


def _build_graph():
    """建 5×5 节点图：nodes/edges/adj。边只含相邻格点（4 邻域）且两端都非静态封点。"""
    nodes = []
    for j in range(GRID_N):
        for i in range(GRID_N):
            if not static_blocked(i, j):
                nodes.append("%d,%d" % (i, j))
    edges = []
    for j in range(GRID_N):
        for i in range(GRID_N):
            if static_blocked(i, j):
                continue
            for di, dj in ((1, 0), (0, 1)):
                i2, j2 = i + di, j + dj
                if i2 >= GRID_N or j2 >= GRID_N or static_blocked(i2, j2):
                    continue
                edges.append({"i1": i, "j1": j, "i2": i2, "j2": j2,
                              "a": (GRID_X[i], GRID_Y[j]), "b": (GRID_X[i2], GRID_Y[j2])})
    adj = {}
    for j in range(GRID_N):
        for i in range(GRID_N):
            adj["%d,%d" % (i, j)] = []
    for idx, e in enumerate(edges):
        k1 = "%d,%d" % (e["i1"], e["j1"])
        k2 = "%d,%d" % (e["i2"], e["j2"])
        adj[k1].append((k2, idx))
        adj[k2].append((k1, idx))
    return nodes, edges, adj


NODES, EDGES, ADJ = _build_graph()          # 21 个自由节点 / 24 条静态边（§3.2）


def build_graph():
    """§3.9 签名：返回 (nodes, edges, adj)（与模块级缓存同一对象）。"""
    return NODES, EDGES, ADJ


def obstacle_effect(obstacles, r=None):
    """实障碍对图的影响 → (封点集合, 断路索引集合)。

    统一 CSO 尖角口径（修 D1）：
      封点(i,j) ⟺ ∃o: cso_contains(cso(o,R), 格点)
      断路(e)   ⟺ ∃o: cso_hits_segment(cso(o,R), e.a, e.b, open_far=True)
    """
    r = R_OBST if r is None else r
    blocked, cut = set(), set()
    if not obstacles:
        return blocked, cut
    csos = [cso_of_point(_ox(o), _oy(o), r) for o in obstacles]
    for j in range(GRID_N):
        for i in range(GRID_N):
            if static_blocked(i, j):
                continue
            px, py = GRID_X[i], GRID_Y[j]
            for c in csos:
                if cso_contains(c, px, py):
                    blocked.add("%d,%d" % (i, j))
                    break
    for idx, e in enumerate(EDGES):
        for c in csos:
            if cso_hits_segment(c, e["a"][0], e["a"][1], e["b"][0], e["b"][1], open_far=True):
                cut.add(idx)
                break
    return blocked, cut


def dock_edge_cut(obstacles, zone, r=None):
    """§3.8：该发车区的虚拟边里任一不可通行 → 该区不可用（True）。

    zone 可为 1/2（发车区号）或 "4,0"/"4,4"（起点节点键）。
    """
    r = R_OBST if r is None else r
    if isinstance(zone, str):
        z = zone_of_start(zone)
    else:
        z = int(zone) if zone in (1, 2) else 1
    for (ax, ay), (bx, by) in DOCK_EDGES.get(z, ()):
        for o in obstacles or ():
            if cso_hits_segment(cso_of_point(_ox(o), _oy(o), r), ax, ay, bx, by, open_far=True):
                return True
    return False


# ══════════════════ §4.2 选路 ══════════════════
def _bfs(frm, to, blocked_nodes, cut_edges):
    """BFS 最短路（边权全等 425mm ⇒ 与 Dijkstra 等价；队列顺序确定、可复现）。

    与 web shortestPath 同构：blocked 节点不入队，cut 边不通行。
    """
    if frm in blocked_nodes or to in blocked_nodes:
        return None
    prev = {frm: None}
    q = deque([frm])
    while q:
        u = q.popleft()
        if u == to:
            break
        for v, idx in ADJ.get(u, ()):
            if v in prev or v in blocked_nodes or idx in cut_edges:
                continue
            prev[v] = u
            q.append(v)
    if to not in prev:
        return None
    path = []
    cur = to
    while cur is not None:
        path.append(cur)
        cur = prev[cur]
    path.reverse()
    return path


def plan_route(start_key, blocked_nodes, cut_edges, targets=None, return_to=None):
    """§4.2：逐段串行选路（默认：起点→任务链→起点，回程同样绕障）。返回节点键列表或 None。

    targets 可替换任务链（中段重规划用：从当前站继续走剩余任务点）；
    return_to 可替换终点（中段重规划传回启停区节点键；默认回起点）。
    保持现状语义：上一段的终点作为下一段起点（每段可独立重规划），不是一次性最短路。

    ⚠ 选路算法用 BFS（deque）而不是 heapq 的 Dijkstra：
      §4.2 的标题写 Dijkstra，但 §4.1 明确"边权全等（425mm），所以 BFS 与 Dijkstra 结果
      一致；实现沿用 BFS（少一个堆，且顺序确定、可复现）"。等权图上改用 heapq 会改变
      **并列时的打破顺序**，从而破坏 M9"与现行 web 规划器逐位一致"的回归判据。
      ⇒ 等权 BFS 与 Dijkstra 的**最短路长度与总代价完全相同**；只有将来引入横向绕行
      额度或非等权代价（转角代价/拥堵代价）时才需要换成带 heap 的 Dijkstra。
    """
    if start_key in blocked_nodes:
        return None
    targets = TASK_SEQUENCE if targets is None else tuple(targets)
    end = start_key if return_to is None else return_to
    seq = [start_key] + list(targets) + [end]
    full = [start_key]
    for k in range(1, len(seq)):
        leg = _bfs(full[-1], seq[k], blocked_nodes, cut_edges)
        if leg is None:
            return None
        full.extend(leg[1:])
    return full


def feasibility(start_key, blocked_nodes, cut_edges):
    """§3.9：plan_route 不为 None 且 4 个 TASK_NEED 都被访问到。"""
    route = plan_route(start_key, blocked_nodes, cut_edges)
    if route is None:
        return False
    seen = set(route)
    return all(n in seen for n in TASK_NEED)


def _route_marks(route, start_key, targets=None, return_to=None):
    """任务点标记：route 下标 → 任务点名称（与 web/index.html:934-946 同构）。

    plan_route 逐段追加，任务点 targets[k] 在 route 上的**到达下标** = 从上一到达点起
    首次出现的下标（BFS 的 leg 是简单路径，目标点只出现在末尾）。
    """
    marks = {}
    targets = TASK_SEQUENCE if targets is None else tuple(targets)
    end = start_key if return_to is None else return_to
    seq = [start_key] + list(targets) + [end]
    cur = 0
    for k in range(1, len(seq)):
        t = seq[k]
        idx = None
        for p in range(cur, len(route)):
            if route[p] == t:
                idx = p
                break
        if idx is None:
            break
        if k < len(seq) - 1:                # 回启停区那一段不打任务标记（web 同口径）
            marks[idx] = NODE_NAME.get(t, t)
        cur = idx
    return marks


def _heading_of(a, b):
    """行进朝向（场地系视觉角）：0 右/东、90 下/南、180 左/西、270 上/北（走短边到达）。"""
    dx, dy = b[0] - a[0], b[1] - a[1]
    if abs(dx) >= abs(dy):
        return 0 if dx >= 0 else 180
    return 90 if dy >= 0 else 270


def _public_step(s):
    """去掉内部字段（_mark）后的对外 step。"""
    if "move" in s:
        return {"move": list(s["move"]), "speed": s.get("speed", ROUTE_SPEED)}
    return {"turn": s["turn"]}


# ── 1 点直腿"名义插入点"（Lead 2026-10-25 裁决：50%→85%）──────────────────────
# 1 点直腿下发 0x0C 只有 1 个点，固件从当前 Map 位姿出发 ⇒ 末段方向 = Map 起点→目标，
# Map 漂移直接变成几何航向项。沿名义直线插入一个**名义点**后，末段方向由"插入点→目标"
# 两个名义点决定，与 Map 漂移解耦；方向残差与插入位置 f 无关，f 只影响时长代价：
#   孪生敏感性（temp/twin_sim/out_replay_real/p2_insert_sensitivity.md）：
#     f=50% → +0.418s/整跑（ΔL3 +0.166 / ΔL6 +0.252，超 ≤+0.05s/腿）
#     f=85% → **+0.016s/整跑**（ΔL3 0.000 / ΔL6 +0.020，满足）；f=90% ≈0
#   方向残差各 f 同级（全跑 pre-turn max 0.52~0.55°）；终点 f=85% 期望 125.8mm
#   （优于 50% 的 127.9mm）。Lead 改判取 f=85%。
NOMINAL_INSERT_FRAC = 0.85
# 插入点→目标的最小末段长：不够则回退 50%（再退化则跳过插点），避免末段过短迫使 C2
# 圆角/尾段装不下（尖角/降速）或插入点与端点重合。
# 孪生真实 Chassis_Path 实测（path-geom，tail=129.4、end_h=0/90）：末段 ≤~129mm 时 BuildToW
# built=0（85% 对应 L≤~863mm）⇒ 阈值 200mm 留了 70mm 余量。
NOMINAL_INSERT_MIN_TAIL_MM = 200.0
# 插入点距名义起点的最小距离：保证插入点落在**实际起点之后**（Map 漂移 ≤120mm 时也不会
# 出现"插入点在车后面"⇒ 首段反向/零长，固件 built=0）。
NOMINAL_INSERT_MIN_HEAD_MM = 150.0


def _nominal_insert_point(p0, p1):
    """1 点直腿的名义插入点：沿 p0→p1 直线取 85%，末段 <200mm 时回退 50%。

    p0 = 腿的名义起点（合并后折线的前一点），p1 = 目标。返回 (x, y) 或 None
    （None = 腿太短/退化：不插点，保持原 1 点腿，由固件端兜底）。
    """
    dx, dy = float(p1[0] - p0[0]), float(p1[1] - p0[1])
    length = math.hypot(dx, dy)
    if length < 4.0:
        return None
    # 按名义长度判断：末段（1−f)·L 必须 ≥ MIN_TAIL（否则 C2 尾段装不下，built=0），
    # 插入点距起点 f·L 必须 ≥ MIN_HEAD（否则漂移可能把插入点推到车后）。
    for f in (NOMINAL_INSERT_FRAC, 0.5):
        if (1.0 - f) * length < NOMINAL_INSERT_MIN_TAIL_MM:
            continue
        if f * length < NOMINAL_INSERT_MIN_HEAD_MM:
            continue
        q = (int(round(p0[0] + f * dx)), int(round(p0[1] + f * dy)))
        if q == (int(p0[0]), int(p0[1])) or q == (int(p1[0]), int(p1[1])):
            continue                # 退化（插入点与端点重合）→ 不插
        return q
    return None                     # 回退 50% 后仍不满足（L<400mm）⇒ 跳过插点


def build_exec(route, start_key, targets=None, origin=None):
    """§3.9 / web buildExec（:955-999）：折线 + 共线合并 + 转向对准行进方向。

    返回 (steps, legs)。折线：dock → L 形入位角 → 各位点 → L 形出位角 → dock。
    """
    # start_key 是节点键（"4,0"/"4,4"），DOCK 以发车区号（1/2）为键 —— 两者都要接受。
    # ⚠ 这里若写成 "start_key not in DOCK" 会**静默返回空 steps**，导致走廊复核被跳过
    # （fail-open，正好丢掉 §4.4 的兜底闸），实现期已踩过，勿改回。
    z = start_key if start_key in (1, 2) else zone_of_start(start_key)
    if not route or z not in DOCK:
        return [], []
    dock = DOCK[z]
    marks = _route_marks(route, start_key, targets)
    inner = [node_xy(k) for k in route]
    # 原始点：起点/入位角 → 各位点（带任务标记）→ L 形出位角 → 目的地启停区
    # origin=None：默认从发车区中心 + L 形入位角出发（整趟计划）；
    # origin=(x,y)：中段重规划，从车当前真实位置出发（不再假设在启停区）。
    if origin is None:
        raw = [(dock["x"], dock["y"], None), (inner[0]["x"], dock["y"], None)]
    else:
        raw = [(float(origin[0]), float(origin[1]), None)]
    for idx, p in enumerate(inner):
        raw.append((p["x"], p["y"], marks.get(idx)))
    # 终点是某个启停区节点时，末段 L 形入位 + 启停区中心
    dz = 1 if route[-1] == START_KEY[1] else (2 if route[-1] == START_KEY[2] else None)
    if dz is not None:
        d = DOCK[dz]
        raw.append((inner[-1]["x"], d["y"], None))
        raw.append((d["x"], d["y"], "回启停区"))
    # 去重相邻重复点（重复点上若带标记，标记顶到前一个点上；web:966-971 同口径）
    clean = []
    for x, y, m in raw:
        if clean and clean[-1][0] == x and clean[-1][1] == y:
            if m:
                clean[-1][2] = m
            continue
        clean.append([x, y, m])
    if len(clean) <= 1:
        return [], []
    # 合并共线段：只保留【拐角 + 任务点】，直线中途的位点丢掉 → 一步位移到拐角
    merged = [clean[0]]
    for i in range(1, len(clean) - 1):
        prev, b, c = merged[-1], clean[i], clean[i + 1]
        if not b[2] and _heading_of(prev, b) == _heading_of(b, c):
            continue
        merged.append(b)
    merged.append(clean[-1])
    # 展开成动作：每改一次朝向插一个 turn，再 move 到拐角；最后转回停车朝向
    steps = []
    heading = dock["heading"]
    for i in range(1, len(merged)):
        a, b = merged[i - 1], merged[i]
        h = _heading_of(a, b)
        if h != heading:
            steps.append({"turn": h})
            heading = h
        steps.append({"move": [int(round(b[0])), int(round(b[1]))],
                      "speed": ROUTE_SPEED, "_mark": b[2],
                      "_from": (a[0], a[1])})   # 名义起点（补"1 点直腿中点"用；_public_step 会剥掉）
    if heading != dock["heading"]:
        steps.append({"turn": dock["heading"]})
    # 按"到达任务点的 move"切段；末尾的收尾转向并入最后一段
    legs = []
    cur = []
    for s in steps:
        cur.append(s)
        if "move" in s and s.get("_mark"):
            legs.append({"label": s["_mark"], "steps": cur})
            cur = []
    if cur:
        if legs:
            legs[-1]["steps"].extend(cur)
        else:
            legs.append({"label": "?", "steps": cur})
    # ── 1 点直腿补"名义插入点"（Lead 2026-10-25 裁决，f=85%）────────────────
    # 单段（leg 里只有 1 个 move、无 turn）的腿下发 0x0C 时只有 1 个点：固件从**当前 Map 位姿**
    # 出发，末段方向 = Map 起点 → 目标 ⇒ Map 漂移直接变成几何航向项（实测 L3 −0.55°、L6 +1.52°，
    # 合计使验收 5.1.5 超 1°）。沿名义直线插入一个名义点后，末段方向由"插入点 → 目标"两个
    # 名义点决定，与 Map 漂移解耦：
    #   · 不新增腿（腿数/停走次数不变）、不改速度、不改 steps（逐 step 通路与走廊复核口径不变）；
    #   · 插入点在腿的**名义起点**（合并后折线的前一点）与目标的连线上，故共线、路径长度不变；
    #   · 只影响 legs（0x0C 连续路径下发），不影响 steps / plan_id / 可行性判据。
    # 位置 f=85%（Lead 改判；原 50% 方案 +0.42s/整跑，85% 仅 +0.016s/整跑且方向残差同级）：
    #   L3 Δ0.000s / L6 +0.020s（满足 ≤+0.05s/腿），终点 Map 期望 125.8mm（优于 50% 的 127.9）。
    # 退化保护：插入点→目标 <200mm 的短腿回退 50%；再退化（<4mm 或与端点重合）则不插点。
    for L in legs:
        st = L["steps"]
        midx = [i for i, s in enumerate(st) if isinstance(s, dict) and "move" in s]
        if len(midx) != 1:
            continue
        i = midx[0]
        s = st[i]
        src = s.get("_from")
        if not src:
            continue
        p0 = (int(round(src[0])), int(round(src[1])))
        p1 = (int(round(s["move"][0])), int(round(s["move"][1])))
        q = _nominal_insert_point(p0, p1)
        if q is None:
            continue
        st.insert(i, {"move": [q[0], q[1]], "speed": s.get("speed", ROUTE_SPEED),
                      "_mark": None, "_from": (src[0], src[1])})
    out_steps = [_public_step(s) for s in steps]
    out_legs = [{"label": L["label"], "steps": [_public_step(s) for s in L["steps"]]}
                for L in legs]
    return out_steps, out_legs


# ══════════════════ §4.4 走廊复核 ══════════════════
def validate_steps(steps, obstacles, r=None, start=None):
    """把 build_exec 的折线展开，逐步做 CSO 相交测试 → 违例段列表（空 = 通过）。

    start = 折线起点（**必须传 dock**，否则出位段又漏检 —— D2/§4.4 的关键）。
    start=None 时退化为 web validateSteps 的口径（首段起点未知、不校验）。
    plan() 内部恒传 dock，因此 5.19% 的"假可行"在该路径上被关闭。
    """
    r = R_OBST if r is None else r
    csos = [(cso_of_point(_ox(o), _oy(o), r), i) for i, o in enumerate(obstacles or ())]
    bad = []
    if start is None:
        cx = cy = None
    else:
        cx, cy = float(start[0]), float(start[1])
    for s in steps or ():
        if not isinstance(s, dict) or "move" not in s:
            continue
        mv = s["move"]
        x, y = float(mv[0]), float(mv[1])
        if cx is None:
            cx, cy = x, y
            continue
        if (cx, cy) != (x, y):
            hits = [i for c, i in csos
                    if cso_hits_segment(c, cx, cy, x, y, open_far=False)]
            if hits:
                bad.append({"from": [int(round(cx)), int(round(cy))],
                            "to": [int(round(x)), int(round(y))],
                            "blocked_by": hits})
        cx, cy = x, y
    return bad


def check_corridor(steps, obstacles, r=None, start=None):
    """T5 走廊入侵监视（车在动时用）：与 validate_steps 同一份判据，语义别名。

    ⚠【用户裁决 K8·2026-10-07：T5 **挂起**，待机械臂抓取全链路完成后解锁】
    本函数当前**没有生产调用点**（只有定义 + 单测）。它算出的"走廊违例"在
    current_plan() 里只用于**发车前**的可行性判定（corridor_violations 字段），
    **不会**在运行中触发 0x02 STOP——那正是被挂起的 T5。
    换言之：本函数可用作"发车前静态复核"，但**不得**接成"运行中自动刹车"。
    """
    return validate_steps(steps, obstacles, r=r, start=start)


# ══════════════════ §4.4b 圆弧走廊复核（0x0C 调试通路）══════════════
# 固件把腿内折线编译成 κ 连续圆角（C2，无曲率阶跃），车真正走出的几何不是 sharp 折线。
# 本段是桥内对该几何的**等效近似复核**：把腿折线按 R=CORNER_R_MM 的圆弧内切再采样，
# 做与 validate_steps 同源的 CSO 相交复核；违例 ⇒ 该计划判不可行。
# 半径口径（唯一事实源 = app/params.py 的 CORNER_R_MM = 94mm）：固件 90° 圆角的最大
# 内切深度 inset=38.9mm，恒半径圆弧按 inset=R(sec45°−1) 反解 R≈94mm —— **最大内切深度
# 对齐**，故不再像旧 R=200（inset 82.8mm）那样切进静态块 CSO 造成假拒绝；两模型切点长
# 不同（固件 T=185.1mm、圆弧 T=94mm），按 5mm 采样的几何偏差量级 1~2mm（远小于
# R_OBST=75 的余量）。短段（段长 < 2·R·tan(θ/2)）由 arc_polyline 退化为 sharp 折线复核。
# 固件赛时主通路 0x1A 不经过本段（固件内部用自己的真实编译路径逐拍扫掠复核）。
# 本段只算"会不会撞"，不改变 steps/legs 的格式与内容（下发几何仍由固件生成）。
ARC_CORNER_SAMPLES = 6      # 每段圆弧的采样点数（不含两端切点；规格 5~8 点/弧）
ARC_COLLINEAR_EPS = 1e-3    # 共线判定（rad）：偏转角小于它按直线处理


def _seg_unit(a, b):
    """线段 a→b 的单位方向向量与长度（调用方保证 a≠b）。"""
    dx, dy = b[0] - a[0], b[1] - a[1]
    length = math.hypot(dx, dy)
    return (dx / length, dy / length), length


def arc_polyline(points, r=None, samples=ARC_CORNER_SAMPLES):
    """折线 → "直线 + 拐角相切圆弧"采样折线（纯几何，不改调用方输入）。

    对每个内部顶点：偏转角 θ、半径 r 的相切圆弧，切点距顶点 t = r·tan(θ/2)；
    圆弧从入射切点扫到出射切点，采样 samples 个内点。采样点集即固件腿内实际
    走过的几何近似——复核 CSO 时用线段连接这些点。
    - 共线顶点不产生圆弧（前后切点/端点由直线隐式相连）；
    - 相邻直段短于切点距 t（段长 < 2t，放不下该圆弧）或 180° 折返（无相切解）时退化为尖角：
      固件对过紧几何会**加大 λ 缩短切点长**（内切深度随之 ≤38.9mm），几何不可执行时整腿
      回 ARRIVED(2)；桥侧这里按 sharp 折线复核（不放宽，由 validate_steps 覆盖）。
    """
    r = CORNER_R_MM if r is None else float(r)
    samples = max(1, int(samples))
    pts = [(float(p[0]), float(p[1])) for p in (points or ())]
    clean = []
    for p in pts:                                   # 去掉连续重复点（零长段无方向）
        if not clean or math.hypot(p[0] - clean[-1][0], p[1] - clean[-1][1]) > 1e-6:
            clean.append(p)
    if len(clean) < 3:
        return clean
    out = [clean[0]]
    for k in range(1, len(clean) - 1):
        a, b, c = clean[k - 1], clean[k], clean[k + 1]
        u1, l1 = _seg_unit(a, b)
        u2, l2 = _seg_unit(b, c)
        cross = u1[0] * u2[1] - u1[1] * u2[0]
        dot = u1[0] * u2[0] + u1[1] * u2[1]
        theta = math.atan2(abs(cross), dot)         # 偏转角 0..π
        if theta < ARC_COLLINEAR_EPS:
            continue                                # 共线：不产生顶点
        t = r * math.tan(theta / 2.0)
        if theta > math.pi - ARC_COLLINEAR_EPS or t > 0.5 * min(l1, l2):
            # 短段保护（段长 < 2t）：放不下半径为 R 的相切圆弧，或 180° 折返无解 ⇒ 按尖角处理。
            # 依据：固件对过紧几何会**加大 λ 缩短切点长 T**（内切深度随之 <38.9mm），装不下时
            # 整腿编译失败并回 ARRIVED(2)；桥侧不在这里退化成"更小半径的圆弧"（无法证明保守），
            # 而是按 sharp 折线做 CSO 复核（不放宽，与 validate_steps 同一口径覆盖）。
            out.append(b)
            continue
        t1 = (b[0] - u1[0] * t, b[1] - u1[1] * t)   # 入射切点
        t2 = (b[0] + u2[0] * t, b[1] + u2[1] * t)   # 出射切点
        sgn = 1.0 if cross > 0 else -1.0
        nx, ny = -u1[1] * sgn, u1[0] * sgn          # 指向转弯内侧的法向
        cx, cy = t1[0] + nx * r, t1[1] + ny * r     # 圆心
        a1 = math.atan2(t1[1] - cy, t1[0] - cx)
        a2 = math.atan2(t2[1] - cy, t2[0] - cx)
        sweep = math.atan2(math.sin(a2 - a1), math.cos(a2 - a1))   # 带符号扫角
        out.append(t1)
        for s in range(1, samples + 1):
            ang = a1 + sweep * s / float(samples + 1)
            out.append((cx + r * math.cos(ang), cy + r * math.sin(ang)))
        out.append(t2)
    out.append(clean[-1])
    return out


def _arc_csos(obstacles, r=None):
    """圆弧复核的 CSO 列表：[(cso, kind, index), ...]。

    静态场地块按矩形精确外扩车体外接矩形（cso_of_rect, r=0）——与 static_blocked
    同口径；雷达障碍点按点 + 车体外接矩形 + R_OBST 余量（cso_of_point, r）——
    与 validate_steps 同口径。两类都检查，reason 才说得清"撞静态块/障碍"。
    """
    r = R_OBST if r is None else r
    csos = [(cso_of_rect(b, 0), "static", i) for i, b in enumerate(STATIC_BLOCKS)]
    csos += [(cso_of_point(_ox(o), _oy(o), r), "obstacle", i)
             for i, o in enumerate(obstacles or ())]
    return csos


def validate_arcs(legs, obstacles, r=None, start=None):
    """圆弧走廊复核：每条腿折线按 CORNER_R_MM 内切后做 CSO 相交测试。

    半径 = 与固件 κ 连续圆角**等效**的 94mm（90° 最大内切深度 38.9mm 对齐；见 §4.4b）。
    判据与 validate_steps 同源（cso_hits_segment，5mm 离散采样，open_far=False），
    区别只在被检查的几何是"直线+等效圆弧"而非 sharp 折线。
    腿边界是站点（停车 + 下条腿原地转向起步），所以逐腿独立：第一条腿起点 = start
    （启停区中心 / 车当前位姿），后续腿起点 = 上一条腿的末点位，腿间不连圆弧。

    返回违例列表（空 = 通过）：
      [{"leg": 1, "label": "二维码", "from": [x,y], "to": [x,y],
        "static_blocks": [idx...], "obstacles": [idx...]}]
    """
    r = R_OBST if r is None else r      # r = 障碍 CSO 余量（与 validate_steps 同义）
    csos = _arc_csos(obstacles, r)
    bad = []
    prev = (float(start[0]), float(start[1])) if start is not None else None
    for idx, leg in enumerate(legs or (), 1):
        pts = [tuple(float(v) for v in s["move"])
               for s in leg.get("steps", ())
               if isinstance(s, dict) and "move" in s]
        if prev is not None:
            pts = [prev] + pts
        if len(pts) < 2:
            if pts:
                prev = pts[-1]
            continue
        ap = arc_polyline(pts, CORNER_R_MM)     # 与固件 κ 连续圆角等效的圆弧近似（90° inset 38.9mm）
        for k in range(len(ap) - 1):
            ax, ay = ap[k]
            bx, by = ap[k + 1]
            static_hit, obst_hit = [], []
            for cso, kind, i in csos:
                if cso_hits_segment(cso, ax, ay, bx, by, open_far=False):
                    (static_hit if kind == "static" else obst_hit).append(i)
            if static_hit or obst_hit:
                bad.append({"leg": idx, "label": leg.get("label"),
                            "from": [int(round(ax)), int(round(ay))],
                            "to": [int(round(bx)), int(round(by))],
                            "static_blocks": static_hit, "obstacles": obst_hit})
        prev = pts[-1]
    return bad


# ══════════════════ 计划集（K6：本次运行内只增不减）══════════════
# K6 原话是"本次运行内"只增不减 —— 2026-10-06 实机 R7 暴露：**"本次运行"的边界原先没有被
# 定义**，于是 set_obstacle_set() 随着时间无限累积，跨标定/跨半小时噪声攒出 11 条假障碍，
# 直接把整个场地判成 TASK_NODE_BLOCKED（车无法发车）。
# 现在把"一次运行"定义清楚（三者任一即结束本次运行、清空规划集）：
#   1) **场地系基准变化**（/calibrate 带航向、或 ESP32 BOOT）——旧坐标全部失效，必须清；
#   2) **执行一次调试通路**（POST /goto 成功下发后开新一轮）——下一趟重新观测，不背旧账；
#   3) **规划集自身老化**：条目连续 PLANSET_TTL_BATCHES 个完整批次未被再观测到就淘汰。
#      K6 禁止的是"**同一趟运行中**因障碍消失而抄近路"，不是"让历史噪声永久生效"；
#      老化窗口(默认 150 批次 ≈30s)远大于正常观测间隔(200ms)，真障碍每批都会被刷新，
#      只有噪声/误差才会被淘汰 ⇒ 安全方向上仍是保守（真障碍不会被误清）。
PLANSET_TTL_BATCHES = 150   # 连续多少完整批次未被观测到则淘汰（≈30s @5 批/s）

_PLANSET = []          # [{"x","y","source","seen","batch_seq",...}] 冻结首见质心
_BATCH_SEQ = None      # 最近消费的完整批次序号
_CLEARED_SEQ = 0       # 「已确认清除的批次序号」：K6 下恒为 0，只进 plan_id


def reset_planset():
    """结束"本次运行"：清空规划集。调用时机见上方注释（标定/BOOT/新一趟运行）。"""
    global _BATCH_SEQ, _CLEARED_SEQ
    del _PLANSET[:]
    _BATCH_SEQ = None
    _CLEARED_SEQ = 0


def _in_field(x, y):
    """§3.7：只用 0 ≤ x,y ≤ 2400 的障碍（固件已按 0..2450 裁剪，这里再裁一次）。"""
    return 0.0 <= x <= float(FIELD) and 0.0 <= y <= float(FIELD)


def set_obstacle_set(obstacles, batch_seq=None):
    """把一批障碍并入"本次运行规划集"；返回规划集条数。

    - 身份：与已入集障碍质心距离 < PLANNER_MATCH_MM(150mm) 视为同一个（与固件同口径）。
    - **只增不减**（用户裁决 K6，PLANNER_CLEAR_BATCHES=0）：本函数**没有删除分支**。
    - 命中已有障碍时**保留首见质心**（不随抖动漂移）→ plan_id 稳定，前端不会每 200ms 409；
      位置残差实测 8mm（R_SIGMA=25 已覆盖），冻结是安全的（【待实测】N1/N2 复核）。
    """
    global _BATCH_SEQ
    if batch_seq is not None:
        _BATCH_SEQ = batch_seq
    # 老化：先淘汰长期未被观测到的条目（见文件头 K6 注释；真障碍每批都刷新、不会被清）
    if batch_seq is not None:
        _PLANSET[:] = [e for e in _PLANSET
                       if (batch_seq - e.get("batch_seq", batch_seq)) <= PLANSET_TTL_BATCHES]
    for o in obstacles or ():
        x, y = _ox(o), _oy(o)
        if not _in_field(x, y):
            continue
        hit = None
        for e in _PLANSET:
            if math.hypot(e["x"] - x, e["y"] - y) < PLANNER_MATCH_MM:
                hit = e
                break
        if hit is not None:
            hit["seen"] = hit.get("seen", 1) + 1
            hit["batch_seq"] = _BATCH_SEQ          # 刷新"最后被观测"的批次，免于老化
            continue
        item = {"x": x, "y": y, "source": "radar", "seen": 1, "batch_seq": _BATCH_SEQ}
        if isinstance(o, dict):
            for k in ("w", "h", "n", "dist", "confirmed", "age_s"):
                if k in o:
                    item[k] = o[k]
        _PLANSET.append(item)
    return len(_PLANSET)


def planset():
    """当前规划集（副本）。"""
    return [dict(e) for e in _PLANSET]


# ══════════════════ 时效/感知门（A §6、B §7.6）══════════════
def _stat_get(stat, *names):
    """在 stat 及其嵌套 {"stat":…}/{"radar":…} 里依次取第一个存在的键。"""
    if not isinstance(stat, dict):
        return None
    for n in names:
        if stat.get(n) is not None:
            return stat[n]
    for nest in ("stat", "radar"):
        sub = stat.get(nest)
        if isinstance(sub, dict):
            for n in names:
                if sub.get(n) is not None:
                    return sub[n]
    return None


def _bool_or(v, default):
    """None → default（离线单测不带该字段时不应被误判为"坏"）。"""
    if v is None:
        return default
    return bool(v)


def _sensor_state(stat):
    """把 stat 归一成时效判定，返回 dict(age, complete, truncated, calibrated, fatal, degraded)。

    fatal（任一成立 → feasible=false + SENSOR_DEGRADED）：
      · stat 显式标 radar 缺失（radar=null / {"radar_missing":true}）
      · calibrated == False（雷达未标定，避障不可用）
      · age > PLAN_EXPIRE_S（视为没有有效障碍信息）
      · points == 0 或 kept == 0（空点云/雷达离线 ⇒ 不是"无障碍"）
    非 fatal 的降级（degraded=true，仍允许跑）：
      · age > PLAN_FRESH_S（STALE：障碍只加不减）
      · complete == False（半批：不消费该批）
      · truncated == True（可能有未上报障碍，禁止"走廊清空"结论）
      · stat 缺失（只有静态几何，无雷达信息）
    """
    out = {"age": None, "complete": None, "truncated": False, "calibrated": True,
           "missing": True, "fatal": None, "degraded": True}
    if stat is None:
        return out                               # 离线：无雷达信息，按"仅静态几何"出计划
    if isinstance(stat, dict) and stat.get("radar_missing"):
        out["fatal"] = "radar=null（无雷达数据）"
        return out
    out["missing"] = False
    age = _stat_get(stat, "radar_age_s", "age_s")
    complete = _stat_get(stat, "radar_complete", "complete")
    truncated = _stat_get(stat, "truncated", "radar_truncated")
    calibrated = _stat_get(stat, "calibrated")
    points = _stat_get(stat, "points")
    kept = _stat_get(stat, "kept")
    pose_ok = _stat_get(stat, "radar_pose_ok")
    out["age"] = float(age) if isinstance(age, (int, float)) else None
    out["complete"] = None if complete is None else bool(complete)
    out["truncated"] = bool(truncated)
    out["calibrated"] = _bool_or(calibrated, True)
    # ── 舵机确定位（2026-10-06 用户定案）─────────────────────────────
    # 雷达装在收放舵机上，该舵机**无型号手册、无位置反馈**；若上电悬空(duty=0)或正在
    # 斜坡中，雷达安装角就是任意值 ⇒ 外参（+175,−75 / β0=180.05°）不成立 ⇒ 所有障碍
    # 场地坐标全错，还可能扫到自身/支架造出**稳定假障碍**（实机 R7：极差为 0 的假簇
    # 卡住启停区2 出口带，直接无法发车）。所以这是 **fatal**（拒绝出计划），不是降级。
    # 口径：字段缺失时按 True（离线单测/旧固件不带该字段，不应被误判为坏）。
    out["radar_pose_ok"] = _bool_or(pose_ok, True)
    if not out["radar_pose_ok"]:
        out["fatal"] = "舵机未到确定位（radar_pose_ok=false）：雷达安装角不确定，外参不可信"
        return out
    if not out["calibrated"]:
        out["fatal"] = "雷达未标定（stat.calibrated=false）"
        return out
    if out["age"] is not None and out["age"] > PLAN_EXPIRE_S:
        out["fatal"] = "雷达数据过期（age_s=%.2f > %.2f）" % (out["age"], PLAN_EXPIRE_S)
        return out
    if points == 0 or kept == 0:
        out["fatal"] = "点云为空（points/kept=0），不能当作'无障碍'"
        return out
    out["degraded"] = (out["age"] is None or out["age"] > PLAN_FRESH_S
                       or out["complete"] is False or out["truncated"])
    return out


# ══════════════════ plan_id（B §5.4 / A §4.4.3）══════════════
def _heading_quadrant(heading_deg):
    """航向 → 四态（0/90/180/270），入哈希用。"""
    if heading_deg is None:
        return 0
    try:
        q = int(round(float(heading_deg) / 90.0)) % 4
    except (TypeError, ValueError):
        q = 0
    return q * 90


def _quant(v, q=PLAN_ID_QUANT_MM):
    """量化到 q mm（向负无穷取整，负数也稳定）。"""
    return int(math.floor(float(v) / float(q)))


def make_plan_id(zone, completed_legs, car, obstacles_used, cleared_seq=0,
                 graph_version=GRAPH_VERSION):
    """plan_id = sha1("g{graph_version}|z{zone}|p{completed_legs}|car{...}|obs{...}|clr{...}")[:8]。

    位姿与障碍**量化到 25mm** 再入哈希 —— 否则每 200ms 抖动一次位置就换一个新 ID，
    前端"真实运行"永远 409（B §5.4）。只含**影响决策的量**：age_s/n/dist 不入哈希。
    """
    obs = sorted((_quant(_ox(o)), _quant(_oy(o)),
                  int(round(float(o.get("r_expand", R_OBST)) if isinstance(o, dict) else R_OBST)))
                 for o in (obstacles_used or ()))
    car_part = "%d,%d,%d" % (_quant(car["x"]), _quant(car["y"]),
                             _heading_quadrant(car.get("heading_deg")))
    raw = "g%d|z%s|p%d|car%s|obs%s|clr%s" % (
        graph_version, zone, int(completed_legs), car_part, obs, cleared_seq)
    return hashlib.sha1(raw.encode("utf-8")).hexdigest()[:8]


# ══════════════════ 主入口（A §12 签名，逐字照抄）══════════════
def _norm_car(car):
    """车姿归一；缺字段/非法 → None（⇒ SENSOR_DEGRADED，安全侧）。"""
    if not isinstance(car, dict):
        return None
    try:
        x = float(car["x"])
        y = float(car["y"])
    except (KeyError, TypeError, ValueError):
        return None
    h = car.get("heading_deg", car.get("heading"))
    try:
        h = float(h) if h is not None else None
    except (TypeError, ValueError):
        h = None
    return {"x": x, "y": y, "heading_deg": h}


def _resolve_zone(zone, car):
    """zone → (发车区号, 起点节点键)。zone=None 时按车心就近取发车区。"""
    try:
        z = int(zone)
        if z in (1, 2):
            return z, START_KEY[z]
    except (TypeError, ValueError):
        pass
    if car is None:
        return 1, START_KEY[1]
    d1 = math.hypot(car["x"] - DOCK[1]["x"], car["y"] - DOCK[1]["y"])
    d2 = math.hypot(car["x"] - DOCK[2]["x"], car["y"] - DOCK[2]["y"])
    z = 1 if d1 <= d2 else 2
    return z, START_KEY[z]


def _clip_to_field(x, y):
    """把落在场地外的障碍点**投影回场地边界内侧**（§3.7 的桥侧二次裁剪）。

    为什么需要（2026-10-06 实机 R7 暴露）：雷达在 (2075,2175) 距南/东边界仅 225/325mm，
    它会把**场地边界/场外结构**也报成障碍（实测 (1916,2397) 140×120mm，bbox 跨过 y=2400；
    另有 (2413,545) 100×1240mm，bbox 跨过 x=2400 且质心在场外）。这些不是可绕开的场内障碍，
    若不处理会让"离发车口 222mm 的边界结构"把启停区2 判成 DOCK_BLOCKED ⇒ **直接无法发车**。
    投影而不是丢弃：贴边结构确实占着那一片空间，投影后仍会挡在真正贴着它的位置上，
    方向是安全侧（保守），只是不再谎报"场外还有障碍"。
    """
    cx = min(max(float(x), 0.0), float(FIELD))
    cy = min(max(float(y), 0.0), float(FIELD))
    return cx, cy


def _filter_obstacles(obstacles):
    """§3.7 裁剪：场地外的障碍点投影回边界内侧；返回 (used, ignored_count)。

    原口径"质心在场内即保留"不足：实测有簇质心在场内但 bbox 大幅越界（贴边结构），
    也有簇质心在场外但 bbox 压进场地（同样需要按投影处理）。现在统一：
    **质心投影到场内**后一律保留（不丢信息，也不谎报场外目标）。
    """
    used, ignored = [], 0
    for o in obstacles or ():
        try:
            x, y = _ox(o), _oy(o)
        except (KeyError, IndexError, TypeError, ValueError):
            ignored += 1
            continue
        cx, cy = _clip_to_field(x, y)
        if (cx, cy) != (float(x), float(y)):
            # 投影过：说明这是贴边/场外结构，复制一份改坐标，不改调用方的对象
            if isinstance(o, dict):
                o2 = dict(o)
                o2["x"], o2["y"] = cx, cy
                o2["clipped_from"] = [float(x), float(y)]
                used.append(o2)
            else:
                used.append(o)
        else:
            used.append(o)
    return used, ignored


# ── 静态块内雷达点去重（Lead 2026-10-25 裁决）──────────────────────────
# 为什么：STATIC_BLOCKS 里的四角块等是**实体、不可绕行**的结构，静态几何已按车体半宽外扩 150mm
# 参与封点/断路；雷达扫到这些块时会把"块体表面/内部"的反射点当障碍上报（实测 (748,709) 在块 0 内、
# (1832,810) 在块 1 内、(1854,757) 在块 1 矩形外 4mm）。这些点若再按 R_OBST=75 二次外扩，会把
# **块旁本可通行的网格节点**（4,1 / 3,2 / 2,1 等）封掉 —— 同一实体重复计账，导致 legs/plan_id 随雷达批次跳动
# （2026-10-25 现场 60s 内 4 个 plan_id、3 种 legs，预期时长在 32~42s 间跳；去重边界含 25mm 反射带后稳定为 V0）。
# 这不是放宽安全：块本身仍在 STATIC_BLOCKS 里（外扩 150mm 照旧），块外点、R_OBST、CO 判据全不动。
# 判据：点 (x,y) 落在任一 STATIC_BLOCKS 矩形**外扩 R_SIGMA=25mm 的块面反射带**内
# （与雷达位置噪声同口径，§3.3；实测块面反射点可落在矩形外若干 mm，如 (1854,757) 在块 1 矩形外 4mm）
# ⇒ 只可能是该块体的块面反射/鬼影。为什么外扩不放宽安全：车心离块面至少 150mm（静态块 CSO），
# 距块面 ≤25mm 的点不可能是可绕行障碍（车体缝隙也进不去）。
# Lead 2026-10-25 裁决：去重边界 = 矩形外扩 R_SIGMA（25mm）；R_OBST/CSO/封点/路线选择判据一律不动。
DEDUPE_STATIC_MARGIN_MM = float(R_SIGMA)     # = 25.0，与雷达位置噪声同口径（唯一来源 = R_SIGMA）


def _dedupe_static_block_obstacles(obstacles):
    """丢弃落在 STATIC_BLOCKS 矩形外扩 R_SIGMA=25mm 的块面反射带内的雷达点；返回 (kept, deduped)。

    deduped 每项 {"x","y","static_block": idx}，只用于 /plan 的 inputs.obstacles_deduped 回显证据，
    不参与任何几何计算。**只去重**：带外点原样保留、R_OBST 与 blocked/cut 判据语义不变。
    """
    kept, deduped = [], []
    for o in obstacles or ():
        try:
            x, y = _ox(o), _oy(o)
        except (KeyError, IndexError, TypeError, ValueError):
            kept.append(o)          # 解析失败的上游已计数；这里不静默吞掉
            continue
        hit = None
        for idx, b in enumerate(STATIC_BLOCKS):
            if (b["x"] - DEDUPE_STATIC_MARGIN_MM <= x <= b["x"] + b["w"] + DEDUPE_STATIC_MARGIN_MM and
                    b["y"] - DEDUPE_STATIC_MARGIN_MM <= y <= b["y"] + b["h"] + DEDUPE_STATIC_MARGIN_MM):
                hit = idx
                break
        if hit is None:
            kept.append(o)
        else:
            deduped.append({"x": x, "y": y, "static_block": hit})
    return kept, deduped


def plan(car, obstacles, stat, zone, progress, *, start_key=None, targets=None, return_to=None, origin=None):
    """§1.3 / A §12 规划器入口（签名逐字照抄 A §12）。

    plan(car:{x,y,heading_deg}, obstacles:[{x,y,w,h,n,dist,confirmed,age_s}],
         stat:{...}, zone:int|None, progress:{completed_legs:int})
      -> {feasible, reason, steps, legs, inputs, plan_id}

    纯函数、零动作（不发任何串口/网络命令；tests 断言 bridge.cmds.sent 不变）。
    obstacles 的 w/h **不参与几何**（§3.4）：一律点 + R_OBST=75。

    ⚠ complete=False 时的口径（有意如此，勿改）：**照用传入的 obstacles**，只把 degraded 置真。
    理由：本函数是纯函数，无法区分"调用方传的是半批原始集"还是"调用方传的是累计并集"；
    一旦在这里丢弃，就等于"有障碍却按无障碍规划"——方向是**激进**（危险），正好违反
    A §6 的"只加不减"。真正意义上的"半批不消费"落在**有状态**路径：
    current_plan(bridge) 只在 radar.complete is True 时才 set_obstacle_set()，
    而并集本身只增不减（K6），所以半批**永远不会**让已存在的障碍从规划集里消失。
    """
    obs_in = list(obstacles or ())
    prog = progress if isinstance(progress, dict) else {}
    try:
        completed_legs = int(prog.get("completed_legs") or 0)
    except (TypeError, ValueError):
        completed_legs = 0
    car_n = _norm_car(car)
    zone_i, start_auto = _resolve_zone(zone, car_n)
    # start_key 显式给出 = 中段重规划（从当前站继续，不回发车区重新出发）
    if start_key is None:
        start_key = start_auto
    targets_t = tuple(TASK_SEQUENCE if targets is None else targets)
    need = tuple(dict.fromkeys(targets_t))
    used, ignored = _filter_obstacles(obs_in)
    # 静态块内雷达点去重（见 _dedupe_static_block_obstacles；块本身仍按 STATIC_BLOCKS 计账）
    used, deduped = _dedupe_static_block_obstacles(used)
    sens = _sensor_state(stat)

    blocked, cut = obstacle_effect(used, R_OBST)
    dock_cut = dock_edge_cut(used, zone_i, R_OBST)
    dock = DOCK[zone_i]

    steps, legs = [], []
    feasible, reason = False, None
    route = None
    corridor_bad = []
    arc_bad = []
    degraded = bool(sens["degraded"]) or (stat is None) or bool(ignored)

    # ── §4.3 可行性判据（多层，缺一不可）+ §4.5 无解三级降级 ──
    if car_n is None:
        reason = REASON_SENSOR_DEGRADED                     # 无车姿 ⇒ 不知道从哪出发
    elif sens["fatal"]:
        reason = REASON_SENSOR_DEGRADED                     # §7.6-1/2/3：感知不可信
    elif start_key in blocked:
        reason = REASON_DOCK_BLOCKED                        # (1) 起点被封，车出不去
    elif any(n in blocked for n in need):
        reason = REASON_TASK_NODE_BLOCKED                   # 必达任务节点被封
    elif origin is None and dock_cut:
        reason = REASON_DOCK_BLOCKED                        # (5) §3.8 虚拟边不通（仅整趟计划）
    else:
        route = plan_route(start_key, blocked, cut, targets_t, return_to)  # (2) 任务链全程可通
        if route is not None and not all(n in set(route) for n in need):
            reason = REASON_NO_PATH                         # (3) 防"能跑完但漏点"
        elif route is None:
            if PLANNER_REORDER_EN:                          # L2（默认关，待用户裁决 B-D2）
                route = _plan_route_reordered(start_key, blocked, cut)
            if route is None:
                reason = REASON_NO_PATH
        if route is not None:
            steps, legs = build_exec(route, start_key, targets_t, origin=origin)
            # (4) 走廊复核：**含起点**（§4.4；中段重规划用车的真实起点）
            corridor_start = (origin if origin is not None else (dock["x"], dock["y"]))
            corridor_bad = validate_steps(steps, used, R_OBST,
                                          start=corridor_start)
            if corridor_bad:
                reason = REASON_CORRIDOR_BLOCKED
                steps, legs = [], []                        # 不允许下发"会撞"的折线
            else:
                # (5) 圆弧切角复核（§4.4b，0x0C 连续路径）：固件腿内拐角走 κ 连续圆角，
                #     sharp 折线通过 ≠ 圆角切角通过；按等效 R=CORNER_R_MM 复核。
                arc_bad = validate_arcs(legs, used, R_OBST, start=corridor_start)
                if arc_bad:
                    reason = REASON_ARC_CORRIDOR_BLOCKED
                    steps, legs = [], []
                else:
                    feasible, reason = True, None

    # L1.5：truncated=true 时障碍可能不完整 ⇒ 只允许保守结论（不允许"某条走廊安全"）
    if sens["truncated"]:
        degraded = True

    inputs = {
        "zone": zone_i,
        "start_key": start_key,
        "targets": list(targets_t),
        "return_to": return_to,
        "origin": list(origin) if origin is not None else None,
        "car": ({"x": car_n["x"], "y": car_n["y"], "heading_deg": car_n["heading_deg"]}
                if car_n else None),
        "obstacles_used": [{"x": _ox(o), "y": _oy(o), "r_expand": R_OBST, "source": "radar"}
                           for o in used],
        # 落在 STATIC_BLOCKS 矩形内、按"同一实体重复计账"丢弃的雷达点（证据；不参与几何）
        "obstacles_deduped": deduped,
        "obstacles_deduped_count": len(deduped),
        "static_blocks_used": len(STATIC_BLOCKS),
        "graph_version": GRAPH_VERSION,
        "completed_legs": completed_legs,
        "radar_age_s": sens["age"],
        "radar_complete": sens["complete"],
        "radar_truncated": sens["truncated"],
        "degraded": bool(degraded),
        "cleared_obstacles": _CLEARED_SEQ,
        "obstacles_ignored": ignored,
        # ── 以下为便于 /plan 回显与排障的附加字段（非 A §4.4.1 必需）──
        "r_obst": R_OBST,
        "corner_r_mm": CORNER_R_MM,     # 桥内 0x0C 圆弧复核半径（与固件 κ 连续圆角等效；非固件常量）
        "blocked_nodes": sorted(blocked),
        "cut_edges": sorted(cut),
        "dock_edge_cut": bool(dock_cut),
        "route": route or [],
        "sensor_fatal": sens["fatal"],
        "generated_at": time.time(),
    }
    if corridor_bad:
        inputs["corridor_violations"] = corridor_bad
    if arc_bad:
        inputs["arc_corridor_violations"] = arc_bad

    plan_id = make_plan_id(zone_i, completed_legs,
                           car_n or {"x": 0, "y": 0, "heading_deg": 0},
                           inputs["obstacles_used"], _CLEARED_SEQ)
    return {"feasible": bool(feasible), "reason": reason, "steps": steps,
            "legs": legs, "inputs": inputs, "plan_id": plan_id}


def _plan_route_reordered(start_key, blocked_nodes, cut_edges):
    """L2 任务顺序重排（§4.5，PLANNER_REORDER_EN 默认 False）。

    把"当前不可达"的任务点挪到后面，先做能做的。⚠ 比赛强制物料顺序，乱序不计分，
    故默认关闭；开启前必须由用户裁决（B-D2）。
    """
    reach = set([start_key])
    q = deque([start_key])
    while q:
        u = q.popleft()
        for v, idx in ADJ.get(u, ()):
            if v in reach or v in blocked_nodes or idx in cut_edges:
                continue
            reach.add(v)
            q.append(v)
    order = [t for t in TASK_SEQUENCE if t in reach] + \
            [t for t in TASK_SEQUENCE if t not in reach]
    targets = [start_key] + order + [start_key]
    full = [start_key]
    for k in range(1, len(targets)):
        leg = _bfs(full[-1], targets[k], blocked_nodes, cut_edges)
        if leg is None:
            return None
        full.extend(leg[1:])
    return full


# ══════════════════ 状态化入口（给 bridge/sequence/httpd 用）══════════════
def _stat_from_radar(radar):
    """bridge.snapshot()["radar"] → plan() 的 stat 形态；radar=None → 显式缺失标记。"""
    if not isinstance(radar, dict):
        return {"radar_missing": True}
    st = radar.get("stat") if isinstance(radar.get("stat"), dict) else {}
    return {
        "radar_age_s": radar.get("age_s"),
        "radar_complete": radar.get("complete"),
        "truncated": radar.get("truncated"),
        "calibrated": st.get("calibrated"),
        "points": st.get("points"),
        "kept": st.get("kept"),
        "clusters": st.get("clusters"),
        "blind_mm": st.get("blind_mm"),
        # 舵机确定位（0x05 flags bit2）：由 bridge.snapshot() 顶层带入（不在 radar.stat 内）
        "radar_pose_ok": radar.get("radar_pose_ok"),
    }


def _radar_complete(radar):
    """该批次是否可消费（完整批次才扩充规划集；半批不消费，B §7.6-5）。"""
    return isinstance(radar, dict) and bool(radar.get("complete"))


def current_plan(bridge=None, *, car=None, stat=None, zone=None, completed_legs=0,
                 obstacles=None, start_key=None, targets=None, return_to=None,
                 origin=None):
    """状态化规划入口（/plan、/plan/eval、/goto 的 plan_id 守卫都用它）。

    - bridge 非空：读 bridge.snapshot()（唯一真相源，A §4.2），并维护"只增不减"规划集。
    - 显式 car/obstacles/stat：离线单测与 /plan/eval 覆盖用（不碰 bridge）。
    - 返回 None 仅当既没有 bridge 也没有显式 car。
    """
    radar = None
    if bridge is not None:
        try:
            snap = bridge.snapshot()
        except Exception:
            return None
        if car is None:
            car = {"x": snap.get("x"), "y": snap.get("y"),
                   "heading_deg": snap.get("heading_deg")}
        radar = snap.get("radar")
        if isinstance(radar, dict):
            # 舵机确定位在快照顶层（0x05 状态帧），带进 radar 供 _stat_from_radar 消费；
            # 避免为此改动 bridge.snapshot() 的输出结构。
            radar = dict(radar)
            radar["radar_pose_ok"] = snap.get("radar_pose_ok")
        if obstacles is None:
            if _radar_complete(radar):
                set_obstacle_set(radar.get("obstacles"), radar.get("batch_seq"))
            obstacles = planset()
        if stat is None:
            stat = _stat_from_radar(radar)
    if car is None:
        return None
    if obstacles is None:
        obstacles = []
    if stat is None:
        stat = {}
    return plan(car, obstacles, stat, zone,
                {"completed_legs": int(completed_legs or 0)},
                start_key=start_key, targets=targets, return_to=return_to,
                origin=origin)


def static_plan(car, obstacles=None, zone=None, completed_legs=0):
    """A §6.1 的"只回静态几何计划"路径：不带雷达 stat（degraded=true，供显示）。"""
    return plan(car, obstacles or [], None, zone,
                {"completed_legs": int(completed_legs or 0)})
# -*- coding: utf-8 -*-
"""赛时任务链（**唯一来源**）—— 站点序列与站内物料动作的派生入口。

本模块只定义"先去哪、每站做什么"，**不含任何路线规划/预览**：
  站间怎么走 = ESP32 固件的事（0x1B FALLBACK_GOTO_STATION：固定走廊路网，
  轴对齐 MOVE_TO + 到站 TURN_TO）；桥只发站点 ID，不持有、不下发运动坐标（公理 A2）。
  桥侧原有的格点选路 / CSO 走廊复核 / plan 生成 / 圆弧半径 / plan_id 已随 0x1A
  （Avoid→Route→Path 三层规划）一并撤除，**不要在本文件复活**。

消费方：
  · app/routine.py 的 fallback 序列（POST /run）：mission_steps / mission_prefix_steps
    是站点链与站内动作的唯一来源（禁止在 routine 里硬编码任务链）；
  · firmware/esp32-chassis/tests/host/gen_mission_chain.py：主机回归用它生成任务链头文件，
    并交叉校验 web/index.html 与 web/path-planning.html 里的 TASK_SEQUENCE 镜像。

节点键 = 任务点格点坐标（"i,j"，场地系 5×5 格点）；它只是任务点的标识，不参与任何选路。
站点编号 = 固件 route_station_id_t / protocol.GOTO_STATIONS 的站点 ID（两侧同值）。
坐标/单位：场地系 x 右为正、y 下为正，原点=场地左上角；航向为度
（0 右/东、90 下/南、180 左/西、270 上/北），目标航向一律四态。
"""

# ══════════════════ 任务链 ══════════════════
# 站点级任务链由 mission_station_sequence() 从本表派生；测试/仿真/出图一律调它，
# 禁止在别处硬编码。
#   TASK_SEQUENCE = 两趟任务点（节点键）：二维码 → 原料 → 粗加工 → 暂存 →
#                   （第二趟）原料 → 粗加工 → 暂存
#   起点 = 发车区 START_KEY，终点 = 回发车区
# ⚠ 与 web/index.html、web/path-planning.html 的 TASK_SEQUENCE 镜像逐位一致
#   （tests/host/gen_mission_chain.py 会做自动交叉校验，改这里必须同批改那两份）。
TASK_SEQUENCE = ("4,2", "2,0", "2,4", "0,2", "2,0", "2,4", "0,2")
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

# 发车区：1 = 启停区1（起点节点 4,0），2 = 启停区2（4,4）。
# 停靠点的场地坐标见 app/params.py 的 ZONES（唯一来源），本文件不复制坐标。
START_KEY = {1: "4,0", 2: "4,4"}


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
        occ = seen.get(sid, 0)
        seen[sid] = occ + 1
        # 暂存区第 2 次到站 = 码垛批次：环上已被上一批物料压住 ⇒ 本站环位姿只认物料框
        # （0x1B flags bit0，唯一来源在这里；固件把它透传到 scan/align 的选框处）。
        goto_flags = 1 if (sid == STATION_TEMP and occ == 1) else 0
        steps.append(("GOTO", sid) if not goto_flags else ("GOTO", sid, goto_flags))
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

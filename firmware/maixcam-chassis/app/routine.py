# -*- coding: utf-8 -*-
"""场景序列模块：在底盘 MaixCAM 本机执行预定义序列（赛时站点序列 / 站点精定位闭环验证）。

为什么在本机执行：序列要"同一条反复跑、每趟取一次站点观测"，由上位机一步步手动
下发则时序不可复现、观测口径会漂、人必须一直在场。本模块把序列定义与执行收进桥
（机器人自己的决策层）：一次 POST 触发，桥本地逐步推进、本地取 ESP32 侧观测；
上位机只读状态，不参与每一步。

赛时序列 fallback(zone)（唯一赛时执行链，POST /run mode=fallback）：
  步骤表由 planner.mission_station_sequence(zone) 派生（站点序列唯一来源，禁止硬编码），
  只含站点级移动 ("GOTO", sid)：桥只发站点 ID（0x1B FALLBACK_GOTO_STATION），
  站间固定走廊路网（轴对齐 MOVE_TO + 到站 TURN_TO）全在 ESP32；桥不保存、不下发运动坐标。
  站内按任务码执行 0x20 原料/三环动作 + 0x3A 环序映射 + 0x3F 三色 palette。

序列 = 步骤表（纯数据，加新序列只加一个 tuple 列表）：
  ("GOTO", sid)                  0x1B FALLBACK_GOTO_STATION：只发站点 ID，等 ARRIVED（reason=2=真实失败）
  ("STOW",)                      出发前收臂：先升到顶再缩回（最稳的收拢顺序）
  ("MOVE", x, y, speed)          0x07 MOVE_TO：锁当前航向 ⇒ 平移不改航向（调试序列用）
  ("TURN", heading_deg)          0x08 TURN_TO：原地转向（调试序列用）
  ("ARM", psi, retract, lower)   0x26 伸缩/升降（mm）+ 0x21 转臂（度）到绝对位姿
  ("LOCATE",)                    0x20 action=8 三环批量定位（车不动、臂动；等 0x29 结果）
  ("HEADING", target_deg)        0x17 三环线航向订正（一次）+ 物理转到目标航向（等 ARRIVED）
  ("ALIGN",)                     0x16 站点精定位闭环（固件测环心→修底盘，等 0x3B 结果）
  ("ANCHOR", x, y, heading_deg)  保底到站重锚：0x16→0x20→0x17→0x06→0x08（0x16 失败不中止）
  ("CALIB", x, y, heading_deg)   0x06 带航向重播种：把车此刻位姿定义为站点标称位姿
  ("WAIT", s)

观测口径（唯一来源 = 协议帧，不解析文本日志）：
  ALIGN → /status.station_align（固件 0x3B）：结果码、迭代数、收尾残余 du/dv、
          **首次修正量 df0/dr0**（= 该程走偏量）。
不读 /status 的位置/航向做对错判断：odom 只用于给底盘发相对动作，不是量测。
"""
import threading
import time

from . import params, protocol
from . import task_code as task_code_mod

TaskCodeError = task_code_mod.TaskCodeError

class RoutineError(Exception):
    pass

# ── 标准观测位姿（唯一来源）──────────────────────────────────────────
# 0x16 精定位的 J(∂u/∂f,∂u/∂r,∂v/∂f,∂v/∂r) 与参考像素 ALIGN_REF_U/V_PX 只在
# 「ψ=180°、伸缩读数 80mm、升降 100mm、环号 2」这一位姿标定
# （docs/实测/2026-10-20-站点精定位闭环.md）。臂端相机装在伸缩随动板上 ⇒ 外参随臂位姿变化，
# 同一个 J 换位姿用就是把残差解到错方向：实测 2026-10-22 从三环扫描结束的环1 位姿直接
# 发 0x16，固件按错的 J 反解、68 轮才勉强进带（du/dv 越修越大，桥先超时抛错，车还在
# 固件的阻塞动作里自己走）。⇒ 任何 0x16 之前都必须先摆到这个位姿。
OBS_PSI_DEG = 180.0
OBS_RETRACT_MM = 80.0
OBS_LOWER_MM = 100.0


# ── 序列定义 ─────────────────────────────────────────────────────────
# round：粗加工区 ⇄ 暂存区；站间移动只发站点 ID（0x1B FALLBACK_GOTO_STATION，固定走廊路网/
# 轴对齐动作全在 ESP32），每站「精定位 → 重播种标定」。桥不保存/下发运动坐标：去哪个站由站点编号决定。
#
# 航向约定：场地系 x 右正 = 东、y 下正 = 南；航向 = 车头方向角（0=东 90=南 180=西 270=北）。
# 臂端相机在 ψ=180° 观测位姿下看向**车体右侧**（实测：粗加工区站位车头朝东即可把环
# 收进画面正中）——这就是两站到站航向的由来（站点表给定，GOTO 自动转到位）：
#   粗加工区（站 4）：环心在车正南 ⇒ 到站航向**东 0°**，右侧指向南；
#   暂存区  （站 5）：环心在车正西 ⇒ 到站航向**南 90°**，右侧指向西。
# 两站都是「环在车右 275mm」，同一观测臂位姿、同一 J，精定位参数完全一致。
#
# 每站为什么必须「精定位 → 标定」：精定位把车拉到站点精确位姿（环心回参考像素），
# 标定把地图坐标重新锚到该站标称位姿，清掉这一程累积的 odom 偏移 —— 误差不跨站。
# 前置：启动序列前地图航向必须与物理航向大致一致（精定位要用当前航向把车体系修正量
#   旋到场地系）；复位后默认播种启停区1/朝西，与粗加工区/朝东不符，所以起步前要先
#   /calibrate 到 (1200,2050,0)。序列内部只在精定位成功后标定。
# ⚠ 站点事务顺序：按用户定案"先航向后位置"——LOCATE → STOW → HEADING → ARM → ALIGN → CALIB。
# 唯一例外：三环扫描的入口姿态是按"车已在站点"示教的；若回程 odom 残差过大（实测可达
# ~80mm），入口帧里没有环，扫描会一直等有效框（open-loop 发现、无重试）。此时
# _locate_or_align() 回退一次：先 0x16 把车拉回站点（车体系像素闭环，不依赖航向），
# 再重做一次三环定位。回退只发生在"扫描确实没看到环"时，不是航向订正的迭代。
ROUND_TRIP = [
    # ── 粗加工区（站 4，到站航向东 0°）：三环定位 → 航向订正 → 位置闭环 → 重播种 ──
    ("LOCATE",),                   # 0x20 action=8：三环批量定位（失败时回退对齐+重试一次）
    ("STOW",),                     # 定位结束臂在环位（工作深度）：先收臂再转车
    ("HEADING", 0.0),              # 0x17：三环线航向订正（一次）+ 物理转到 0°
    ("ARM", 180.0, 80.0, 100.0),   # 标准观测位姿
    ("ALIGN",),                    # 0x16 位置闭环（航向已订正；标称位姿留给 CALIB）
    ("CALIB", 1200, 2050, 0.0),    # 重播种：位置=标称、航向=订正后的目标
    # ── 去程：粗加工区 → 暂存区（0x1B 站点级移动，固定走廊路网由 ESP 执行）──
    ("GOTO", 5),                   # 站 5=暂存区，到站航向南 90°（臂指向暂存区环）
    # ── 暂存区（站 5，到站航向南 90°）：三环定位 → 航向订正 → 位置闭环 → 重播种 ──
    ("LOCATE",),
    ("STOW",),
    ("HEADING", 90.0),
    ("ARM", 180.0, 80.0, 100.0),
    ("ALIGN",),
    ("CALIB", 350, 1200, 90.0),    # 重播种：暂存区精确位姿（车头朝南）
    # ── 回程：暂存区 → 粗加工区（同一站点级通路）──
    ("GOTO", 4),                   # 站 4=粗加工区，到站航向东 0°
    ("LOCATE",),                   # 回程终点三环定位（必要时先回退对齐）
    ("STOW",),
    ("HEADING", 0.0),
    ("ARM", 180.0, 80.0, 100.0),
    ("ALIGN",),                    # 回程终点位置闭环
    ("CALIB", 1200, 2050, 0.0),    # 重播种：回粗加工区精确位姿
]

# 只回程（调参/恢复用）：从当前站点按站点级通路收回粗加工区（终点站 4），不做站点事务。
# 前置：地图大致可信（当前站点事务已完成过或在途）；臂会被收拢。
RETURN = [
    ("STOW",),
    ("GOTO", 4),                   # 终点站 4=粗加工区（固定走廊路网由 ESP 0x1B 执行）
]

# 回归序列（observe）：复现卡死原路径——LOCATE 结束时臂停在环1 工作深度
# （实测 ψ=218.64° d=38.56mm z=144.69mm），**故意不 STOW** 就直接摆观测位姿。
# 旧 _arm_goto 在这条路径上先伸缩 ⇒ 910ms 只走 6 counts ⇒ 故障锁存；修好后应先抬到
# 45mm 安全深度再伸缩/转臂，最后降到 100mm。
# 用途：实机多轮验收"从环位直接摆观测位姿"这条路径（POST /routine {"name":"observe"}）。
OBSERVE = [
    ("LOCATE",),                   # 0x20 action=8：定位结束臂留在环工作深度
    ("ARM", OBS_PSI_DEG, OBS_RETRACT_MM, OBS_LOWER_MM),   # 不 STOW：直接摆观测位姿（原卡死路径）
    ("HEADING", 0.0),              # 0x17 三环线航向订正（一次）+ 转到 0°
    ("ALIGN",),                    # 0x16 站点精定位闭环
]

# 转向误差标定（主攻：一次只收敛"航向转角"这一个变量）。
# 自包含：常态起跑也能从任意位姿重建"位置真值(0x16 像素)+航向真值(0x17 三环线)"。
# 站点事务顺序按定案"先航向后位置"：0x16 的场地系换算要用真实航向。
# 起步前唯一一次 0x06（只锚位置，航向基准用 0x17 的真值），此后全程不发 0x06。
TURN_ERR = [
    ("LOCATE",),                   # 三环定位（0x17 需要三环点集）
    ("STOW",),                     # 定位结束臂在环位（工作深度）：转车前收臂
    ("HEADING", 0.0),              # 0x17：三环线 → 航向真值 → 物理转到 0°
    ("ALIGN",),                    # 0x16：像素 → 位置真值（自带观测位姿摆位）
    ("CALIB_POS", 1200, 2050),     # 起步前唯一一次重播种：只锚位置（航向基准不动）
    ("LOCATE",),                   # 0x16 动过车 ⇒ 环表作废，重新定位
    ("TURNREF",),                  # 0x18 op=0 建参考点集（必须在最后一次 0x17/0x06 之后）
    ("TURNERR", 10, 5, 0.0),       # 10 个独立样本 + 5 个累积样本，基准航向 0°
]

# 站点重锚（重播种）：把车重新钉到站点标称位姿。
# 顺序：三环定位 → 收臂 → 0x17 用三环线定航向真值并转到 0° → 0x16 用像素定位置真值
#（_align_station 自带标准观测位姿）→ 0x06 三参数把"此刻位姿"锚到站点标称位姿。
# 为什么 0x06 用三参数：这是唯一的"整机 odom 重置"事件，同时消费 0x16 的站点位姿量测
#（KF 先更新、再重锚）。0x17 已把航向真值写进基准，所以这里的 heading=0 是订正后的值，不是猜。
ANCHOR = [
    ("STOW",),
    ("LOCATE",),
    ("STOW",),
    ("HEADING", 0.0),
    ("ALIGN",),
    ("CALIB", 1200, 2050, 0.0),
]

# 腿长扫描（收敛位置通道的 P0 / q_odom / R_station）：
#   每条腿 = 往返平移（净位移 0 ⇒ 系统标度误差抵消，留下的就是随机游走项 q·L）；
#   腿末 0x16 把车拉回像素参考位（同时给 R_station 的 du/dv 样本）；
#   随后的 0x06 三参数消费"站点位姿量测"⇒ 固件打印 [KF] station meas 的 ν 与 NIS；
#   0x17 连做两次**中间插一次 LOCATE** ⇒ 第二次用的是新测的环表，才是同一物理位姿的独立量测
#   （实测教训：不插 LOCATE 时两次 z 完全相同，因为用的是同一份环表，等于没测）。
# 腿长取 200/400/800/1200/200（往返里程 400/800/1600/2400/400mm）：σ²=P0+q·L 随 L 线性 ⇒ 可分离，
# 200mm 那条专门用来压 P0（截距）。
NISEG = [
    ("CALIB", 1200, 2050, 0.0),                 # 起点锚定（同时消费上一段量测）
    ("MOVE", 1200, 1850, 150), ("MOVE", 1200, 2050, 150),   # 腿1 往返 200mm（压 P0 截距）
    ("ALIGN",), ("CALIB", 1200, 2050, 0.0),
    ("LOCATE",), ("HEADING", 0.0), ("LOCATE",), ("HEADING", 0.0),
    ("MOVE", 1200, 1650, 150), ("MOVE", 1200, 2050, 150),   # 腿2 往返 400mm
    ("ALIGN",), ("CALIB", 1200, 2050, 0.0),
    ("LOCATE",), ("HEADING", 0.0), ("LOCATE",), ("HEADING", 0.0),
    ("MOVE", 1200, 1250, 150), ("MOVE", 1200, 2050, 150),   # 腿3 往返 800mm
    ("ALIGN",), ("CALIB", 1200, 2050, 0.0),
    ("LOCATE",), ("HEADING", 0.0), ("LOCATE",), ("HEADING", 0.0),
    ("MOVE", 1200, 850, 150), ("MOVE", 1200, 2050, 150),    # 腿4 往返 1200mm
    ("ALIGN",), ("CALIB", 1200, 2050, 0.0),
    ("LOCATE",), ("HEADING", 0.0), ("LOCATE",), ("HEADING", 0.0),
    ("MOVE", 1200, 1850, 150), ("MOVE", 1200, 2050, 150),   # 腿5 往返 200mm（重复）
    ("ALIGN",), ("CALIB", 1200, 2050, 0.0),
]

# 重锚的绝对航向验收：
#   ① 故意把车转偏 12°（地图航向此时是真值，TURN_TO 是绝对动作）；
#   ② 跑完整重锚事务——0x17 用**标定过的参考线角**测绝对偏移并把它纠回，0x16 纠位置，0x06 落定；
#   ③ 再定位量一次：dpsi_arm 是臂三环给的真值，应 ≈ 0（不看 IMU 自报）。
# 参考点集必须来自"车在标称位姿"的那次 0x18 op=0（标定 psi 时顺带建的），所以本序列不重建参考。
#   ④ 参考点集由本序列自己在"重锚后的标称位姿"上建（不依赖上一次实验残留）：
#      先 LOCATE+TURNREF 建参考 → 再故意转偏 → 重锚 → 再量。dpsi_arm 是臂三环刚体拟合给的真值。
ANCHOVER = [
    # ① 先做一次重锚事务，把车放到基准位姿（这样下面 TURNREF 的参考点集就落在基准上）
    ("STOW",), ("LOCATE",), ("STOW",), ("HEADING", 0.0), ("ALIGN",),
    ("CALIB", 1200, 2050, 0.0),
    # ② 在基准位姿建参考点集（臂三环刚体拟合，与 IMU 无关 ⇒ 独立量）
    ("LOCATE",), ("TURNREF",),
    # ③ 故意转偏 12° 再量：dpsi_before 应 ≈ +12°
    ("TURN", 12.0),
    ("LOCATE",), ("TURNMEAS",),
    # ④ 再重锚一次：符号对 ⇒ 车被转回基准（dpsi_after 应 ≈ 0）；符号错 ⇒ 误差翻倍（≈ +24）
    ("STOW",), ("LOCATE",), ("STOW",), ("HEADING", 0.0), ("ALIGN",),
    ("CALIB", 1200, 2050, 0.0),
    ("LOCATE",), ("TURNMEAS",),
]

# 样本段单独成条：prep（LOCATE→STOW→HEADING→ALIGN→CALIB_POS→LOCATE→TURNREF）已经跑过、
# 参考点集已在固件 RAM 里时，用它接续；被 CAN 抖动打断后不必从头再做一遍起步事务。
TURN_LOOP = [
    ("TURNERR", 10, 5, 0.0),
]

SEQUENCES = {"round": ROUND_TRIP, "return": RETURN, "observe": OBSERVE,
             "turn_err": TURN_ERR, "turn_loop": TURN_LOOP, "anchor": ANCHOR,
             "niseg": NISEG, "anchover": ANCHOVER}


def _validate_zone(zone):
    """启停区号校验（1/2）；参数错在**发任何命令前**抛出。"""
    try:
        z = int(zone)
    except Exception:
        raise RoutineError("zone 必须是 1 或 2（启停区），得到 %r" % (zone,))
    if z not in params.ZONES:
        raise RoutineError("未知启停区 %r（支持 %s）" % (z, sorted(params.ZONES)))
    return z


def _new_mission_stats():
    # grasp_ok/place_ok = 命题要的"抓取正确次数/放置正确次数"（固件判据，0x29 携带；
    # 与上面几项"执行次数"不是一回事：那几项只说明动作发出去了）。
    return {"raw_pick": 0, "rough_place": 0, "rough_pick": 0,
            "temp_place": 0, "actions": 0, "grasp_ok": 0, "place_ok": 0}


def mission_prefix_steps(zone):
    """任务码未知时的安全前缀：到二维码站、停住扫码。"""
    z = _validate_zone(zone)
    try:
        from . import planner
        return planner.mission_prefix_steps(z)
    except Exception as exc:
        raise RoutineError("二维码前缀步骤生成失败：%s" % exc)


def mission_steps(zone, task):
    """完整赛时步骤：站号 + 原料/三环取放操作，来源 planner.mission_steps。

    由二维码站扫描成功后动态追加；task 必须是通过 TaskCode.parse 的对象。
    """
    z = _validate_zone(zone)
    try:
        from . import planner
        steps = planner.mission_steps(z, task)
    except Exception as exc:
        raise RoutineError("赛时任务步骤生成失败（planner.mission_steps(%d)）：%s"
                           % (z, exc))
    if not steps:
        raise RoutineError("赛时任务步骤为空（mission_steps(%d) 返回空）" % z)
    for step in steps:
        op = step[0]
        if op == "GOTO" and (len(step) < 2 or step[1] not in protocol.GOTO_STATIONS):
            raise RoutineError("任务步骤含未知站点：%r" % (step,))
    return steps


def station_steps(zone):
    """站点序列（唯一来源 = planner.mission_station_sequence(zone)，禁止硬编码任务链）。

    只有一步一个站：("GOTO", sid)。**不出现场地坐标、不出现锚定/收臂等执行层动作**：
    - 站间怎么走 = ESP32 的事（0x1B 固定走廊路网：轴对齐 MOVE_TO + 到站 TURN_TO）；
    - 到站后要不要重锚（把位置/航向偏移纠回正确值）= ESP32 的事（按站点表 has_ring 自己判断），
      桥只等 ARRIVED；ARRIVED 的语义 = 到位 **且**（有真值时）两笔偏移已纠回、基准已落。
    zone/序列参数错在**发任何命令前**抛 RoutineError（HTTP 4xx）。
    """
    z = _validate_zone(zone)
    try:
        from . import planner
    except Exception as exc:
        raise RoutineError("站点序列来源 planner 不可用：%s" % exc)
    try:
        ids = planner.mission_station_sequence(z)
    except Exception as exc:
        raise RoutineError("赛时站点序列生成失败（mission_station_sequence(%d)）：%s"
                           % (z, exc))
    steps = []
    for sid in ids or ():
        try:
            sid = int(sid)
        except Exception:
            raise RoutineError("站点序列含非法站点 ID：%r" % (sid,))
        if sid not in protocol.GOTO_STATIONS:
            raise RoutineError("站点序列含未知站点 ID %r（协议站点表 %s）"
                               % (sid, sorted(protocol.GOTO_STATIONS)))
        steps.append(("GOTO", sid))
    if not steps:
        raise RoutineError("站点序列为空（mission_station_sequence(%d) 返回空）" % z)
    return steps


def _send(bridge, name, payload):
    """下发一条命令。只有"确证没发出去/被拒"才抛；ACK 超时按现行纪律不当失败。"""
    written, acked, status = bridge.send(name, payload)
    if not written:
        raise RoutineError("%s 未发出（串口未连接）" % name)
    if status == "maintenance":
        raise RoutineError("串口维护中，%s 未执行" % name)
    if status == "cancelled":
        raise RoutineError("执行上下文失效（STOP/BOOT），%s 中止" % name)
    if acked and status != 1:
        raise RoutineError("%s 被 ESP32 拒绝（ACK=0）" % name)
    return True


def _wait_arrival(bridge, since, timeout_s=60.0, context=None):
    """等一次新的 ARRIVED（0x09 是权威完成事件）；超时不判失败以外的任何东西。

    timeout_s=None = **不设等待上限**（站点级移动用：只等 ARRIVED / 执行上下文失效，
    不设超时配额）。context 非空时按 bridge.sequence_epoch() 判 STOP/BOOT/维护：
    这是既有的"执行上下文失效"语义（真实中止），不是进度/超时判据。
    """
    t0 = time.time()
    while timeout_s is None or (time.time() - t0) < timeout_s:
        if (context is not None and hasattr(bridge, "sequence_epoch")
                and bridge.sequence_epoch() != context):
            raise RoutineError("执行上下文失效（STOP/BOOT/维护），等待 ARRIVED 中止")
        a = bridge.last_arrived()
        if a and a.get("at", 0.0) > since:
            return a
        time.sleep(0.05)
    raise RoutineError("等 ARRIVED 超时 %.0fs（未确认到位）" % timeout_s)


def _wait_action(bridge, action, since, context=None):
    """等新的 0x29 ACTION_RESULT(action)；不设累计超时配额。

    真实中止只有执行上下文失效（STOP/BOOT/维护）与固件明确失败。
    """
    while True:
        if (context is not None and hasattr(bridge, "sequence_epoch")
                and bridge.sequence_epoch() != context):
            raise RoutineError("执行上下文失效（STOP/BOOT/维护），等待 0x29 中止")
        ar = bridge.snapshot().get("action_result") or {}
        if int(ar.get("action", -1)) == int(action) and float(ar.get("at", 0.0)) > since:
            if int(ar.get("result", -1)) != 0:
                raise RoutineError("MANIP_ACTION(%d) 失败 result=%s"
                                   % (int(action), ar.get("result")))
            return ar
        time.sleep(0.05)


def _manip_action(bridge, action, param=0, context=None, label=""):
    """下发一个 0x20 原子动作，等它自己的 0x29 结果。不重试、不叠超时。"""
    since = float((bridge.snapshot().get("action_result") or {}).get("at", 0.0))
    _send(bridge, "MANIP_ACTION(%d,%d)" % (int(action), int(param)),
          protocol.pack_manip_action(int(action), int(param)))
    ar = _wait_action(bridge, action, since, context=context)
    bridge.log("[TASK] action=%d param=%d 完成%s"
               % (int(action), int(param), (" " + label) if label else ""))
    return ar


def _chain_plan(bridge, ring_for_slot, ring_order):
    """0x3A：原子下发“环→槽映射 + 任务环序”，避免两步之间出现半套映射。"""
    _send(bridge, "CHAIN_MAP(%s|%s)" % (ring_for_slot, ring_order),
          protocol.pack_chain_map(list(ring_for_slot), list(ring_order)))


def display_at(steps, index):
    """第 index 步开始时应该显示什么：区域 = 该步所在/要去的站，两批各自的进度。

    完成情况口径：某批的 RAW_BATCH 开始 ⇒ RUN；该批 TEMP_PLACE 结束 ⇒ DONE。
    这属于任务语义，只能在桥里算（固件只渲染，不做判断）。
    """
    area = protocol.DISPLAY_AREA_UNSET
    states = [0, 0]
    for i, step in enumerate(steps):
        op = step[0]
        if i < index:
            if op == "RAW_BATCH":
                states[int(step[1])] = protocol.DISPLAY_STATE["RUN"]
            elif op == "TEMP_PLACE":
                states[int(step[1])] = protocol.DISPLAY_STATE["DONE"]
        if op == "GOTO" and i <= index:
            area = int(step[1])
    return area, states[0], states[1]


def _require_fallback_arm_ready(bridge):
    """发车前用本次 0x28 回读确认升降、伸缩轴均已校准且静止。"""
    statuses = [(axis, label, bridge.query_arm_pos(axis))
                for axis, label in ((0, "升降"), (1, "伸缩"))]
    for axis, label, ap in statuses:
        if not ap:
            raise RoutineError("发车前%s轴未收到新鲜 0x28 回读" % label)
        if (not ap.get("present") or not ap.get("calibrated")
                or ap.get("busy") or ap.get("failed")):
            raise RoutineError(
                "发车前%s轴状态不允许：present=%s calibrated=%s busy=%s failed=%s"
                % (label, ap.get("present"), ap.get("calibrated"),
                   ap.get("busy"), ap.get("failed")))


def _arm_pos(bridge, axis, tries=4):
    """只读回读：单次超时/ACK=0 视为链路抖动而重发，不把"读一次没回"升级成序列失败。
    连续 tries 次读不到才报真故障（臂在动时命令排队、应答可能超时）。
    """
    last = None
    for _ in range(tries):
        try:
            _send(bridge, "ARM_POS(%d)" % axis, protocol.pack_arm_pos(axis))
        except RoutineError as exc:
            last = exc
            time.sleep(0.3)
            continue
        ap = bridge.wait_arm_pos(axis)
        if ap:
            return ap
        time.sleep(0.2)
    raise RoutineError("臂轴 %d 回读失败（%d 次）：%s" % (axis, tries, last))


def _arm_move(bridge, dir_id, mm, timeout_s=20.0):
    """0x26 相对 mm 移动，并按 0x28 回读等到轴停（不用固定睡时间赌）。"""
    mm = int(round(mm))
    if mm <= 1:
        return
    axis = 0 if dir_id in (0, 1) else 1   # 0/1=升降 2/3=伸缩
    _send(bridge, "ARM_MOVE_MM(dir=%d,mm=%d)" % (dir_id, mm),
          protocol.pack_arm_move_mm(dir_id, mm))
    t0 = time.time()
    while time.time() - t0 < timeout_s:
        ap = _arm_pos(bridge, axis)
        if ap and not ap.get("busy"):
            return
        time.sleep(0.25)   # 臂在动时主循环阻塞、查询会排队：别用 0.1s 刷
    raise RoutineError("轴 %d 移动未确认停止（%.0fs）" % (axis, timeout_s))


def _arm_stow(bridge):
    """收到运输/停靠姿态：转臂 40°、伸缩收回读数 100mm、升降 35mm。

    唯一来源在固件 config/manip.h 的 ARM_TRANSIT_*（桥不能 include C 头，故按同值同步）。
    为什么是这三个数：ψ40°/d≈104 就是车载物料盘取放位，臂每一件都经过该空间 ⇒ 实机反复
    验证不撞料；升降 35mm 比"转臂安全高度 45mm"还高 10mm。旧实现是"升到顶 + 缩回到
    120mm"，与固件旧 STOW（ψ135°/28.23mm，15000 counts 占位值）差 91.8mm，两套口径现已
    统一。_arm_goto 自带"先抬到安全高度再横移"的顺序，从任何位姿进入都安全。
    """
    _arm_goto(bridge, ARM_TRANSIT_PSI_DEG, ARM_TRANSIT_RETRACT_MM, ARM_TRANSIT_LOWER_MM)


# 转臂前的安全深度（mm）。口径与固件链式取料一致：ARM_LIFT_TURNTABLE_SAFE_MM=45.0f
# （见 config/manip.h）；扫掠包络只在 lower_mm > ARM_SAFE_ENVELOPE_MIN_DEPTH_MM(72mm)
# 时生效，所以深度 ≤45mm 上伸缩/转臂都不受包络限制。lower_mm 越大＝越低。
ARM_SAFE_LOWER_MM = 45.0

# 运输/停靠姿态（站间行车时的臂姿态）：与固件 config/manip.h 的 ARM_TRANSIT_* 同值。
# 口径唯一来源仍在固件宏；这里只做同一组数字的桥侧引用（_arm_stow 用）。
ARM_TRANSIT_PSI_DEG = 40.0
ARM_TRANSIT_RETRACT_MM = 100.0
ARM_TRANSIT_LOWER_MM = 35.0


def _arm_goto(bridge, psi, retract, lower):
    """绝对臂位姿。顺序：先抬到安全高度 → 伸缩 → 转臂 → 最后降到目标深度。

    为什么不再是"伸缩 → 转臂 → 升降"：旧顺序的自述前提是"从收拢状态出发"，而
    LOCATE 结束时臂停在环工作深度（实测环1 ψ=218.64°/d=38.56mm/z=144.69mm），
    前提被破坏——包络只在 lower_mm>72mm 生效（=144.69 落在包络判据里），带着工作
    深度直接伸缩会被机构/包络卡死（实机：0x26 下发后 910ms 只走 6 counts，ESP 停车
    并故障锁存，整轮中止）。固件链式步表（manip/arm/task/chain.cpp build_ring_steps）
    也是这个口径：先提到收拢高度再伸缩（[8]→[9]）、转臂（[10]），最后才降到目标
    深度（[11]）。
    安全深度取 min(当前深度, 目标深度, 45.0mm)（lower_mm 越大越低 ⇒ min = 最高）：
    当前已在收拢位（当前 ≤ 安全深度）时抬升步不产生任何移动（空动作）。
    """
    # 伸缩轴回读是 retract_mm：数值增大 = 更回缩。所以 0x26 的方向是反的：
    # 目标比当前大 ⇒ 继续收回（dir=3）；目标比当前小 ⇒ 伸长（dir=2）。
    cur = _arm_pos(bridge, 1)
    cur_ret = float(cur.get("pos_mm", 0.0)) if cur else 0.0
    cur = _arm_pos(bridge, 0)
    cur_low = float(cur.get("pos_mm", 0.0)) if cur else 0.0
    # ① 先抬到安全高度：绝不带着工作深度去伸缩/转臂
    safe_low = min(cur_low, float(lower), ARM_SAFE_LOWER_MM)
    if cur_low > safe_low + 1.0:
        _arm_move(bridge, 0, cur_low - safe_low)   # 0=上升
    # ② 在安全高度上伸缩
    if retract > cur_ret + 1.0:
        _arm_move(bridge, 3, retract - cur_ret)    # 3=收回
    elif retract < cur_ret - 1.0:
        _arm_move(bridge, 2, cur_ret - retract)    # 2=伸长
    # ③ 转臂（此时深度 ≤45mm）
    _send(bridge, "SERVO_SET(0,%.1f)" % psi, protocol.pack_servo_set(0, float(psi)))
    time.sleep(0.5)
    # ④ 最后降到目标深度（按抬升后的实际回读算，不拿抬升前的老值）
    cur = _arm_pos(bridge, 0)
    cur_low = float(cur.get("pos_mm", 0.0)) if cur else safe_low
    if lower > cur_low + 1.0:
        _arm_move(bridge, 1, lower - cur_low)      # 1=降低
    elif lower < cur_low - 1.0:
        _arm_move(bridge, 0, cur_low - lower)      # 0=上升


def _arm_observe(bridge):
    """进 0x16 要求的标准观测位姿（J/参考像素的标定位姿，见 OBS_* 段）。

    为什么收在 _align_station 里：0x16 的 J 与参考像素只在该位姿成立，而 LOCATE 结束时
    臂停在环1 工作深度、STOW 后停在收拢位——都不是标定位姿。把"先摆位姿"做成 0x16 事务的
    第一步，调用点就无处可漏（2026-10-22 两次踩过：一次是环位直接发 0x16 跑了 68 轮，
    一次是收拢位直接发 0x16，把车带偏 112mm 还"自认为"进了精度带——像素闭环只认环心，
    不认臂位姿，位姿错了它照样收敛到错的地方）。
    _arm_goto 自身先抬到安全高度再伸缩/转臂（见其 docstring），从任何位姿进入都安全。
    """
    _arm_goto(bridge, OBS_PSI_DEG, OBS_RETRACT_MM, OBS_LOWER_MM)


def arm_observe(bridge):
    """HTTP /arm_observe 入口：把臂摆到 0x16 标定观测位姿（0x16 的硬前置）。

    为什么单独暴露：0x16 的 J/参考像素只在 OBS_* 位姿成立，任何调用点在 0x16 之前
    都必须先摆位姿（2026-10-22 两次踩过；2026-10-26 又因漏摆位姿把车带出场外一次）。
    把“摆位姿”做成可单独调用的幂等动作，调用方（验收工具/人工）显式先调它，再发 0x16。
    """
    _arm_observe(bridge)
    lift = _arm_pos(bridge, 0) or {}
    ext = _arm_pos(bridge, 1) or {}
    return {"psi_deg": OBS_PSI_DEG, "retract_mm": OBS_RETRACT_MM, "lower_mm": OBS_LOWER_MM,
            "lift_read_mm": lift.get("pos_mm"), "ext_read_mm": ext.get("pos_mm")}


def _align_station(bridge, timeout_s=300.0):
    """0x16 站点精定位闭环：固件自己测环心→算修正→动底盘，1~2 步收敛；等 0x3B 结果。

    **第一步先把臂摆到标准观测位姿**（J 的标定位姿，见 _arm_observe）。

    判据：code=0 才算进精度带（验收 1cm）；其它 code 是固件如实上报的失败/边界，
    本函数原样返回，由序列日志与调用方看 note——不把失败伪装成"到位"。

    等待上限给足：固件按设计没有"整段时长门/迭代上限"（只认视觉无新帧、或操作员 STOP），
    正常位姿下几轮就进带。桥等不够就先抛，等于把仍在动的车丢进无人监管的阻塞动作里
    （实测 2026-10-22：从环1 位姿直接精定位，固件 68 轮才进带，桥 60s 先超时）。
    """
    _arm_observe(bridge)
    since = (bridge.snapshot().get("station_align") or {}).get("at", 0.0)
    _send(bridge, "STATION_ALIGN(start)", protocol.pack_station_align(0))
    t0 = time.time()
    while time.time() - t0 < timeout_s:
        sa = bridge.snapshot().get("station_align")
        if sa and sa.get("at", 0.0) > since:
            return sa
        time.sleep(0.1)
    raise RoutineError("等站点精定位结果超时（0x3B 未到）%.0fs" % timeout_s)


def _calib(bridge, x, y, heading_deg):
    """0x06 带航向重播种：把车此刻的物理位姿定义为 (x, y, θ)。

    只在站点精定位闭环成功之后调用（车已停在站点精确位姿上）——把地图坐标系
    重新锚到站点标称位姿，清掉这一程累积的 odom 偏移，误差不跨站。
    必须回读校验：0x06 单帧丢失时固件不报错（实测有过静默不生效），不确认就抛。
    """
    tx, ty = int(round(float(x))), int(round(float(y)))
    hc = int(round(float(heading_deg) * 100.0))
    hd = None
    for _attempt in range(3):
        _send(bridge, "CALIBRATE(%d,%d,%.1f°)" % (tx, ty, float(heading_deg)),
              protocol.pack_calibrate(tx, ty, hc))
        time.sleep(0.3)
        st = bridge.snapshot()
        hd = st.get("heading_deg")
        if st.get("calibrated") and hd is not None:
            d = abs(((float(hd) - float(heading_deg) + 180.0) % 360.0) - 180.0)
            if d <= 1.0:
                return
    raise RoutineError("标定未生效：回读 heading=%r（目标 %.1f°）" % (hd, float(heading_deg)))


def _locate_rings(bridge, timeout_s=240.0):
    """0x20 action=8 三环批量定位（纯定位不取放）：等 0x29(action=8) 结果。

    返回 True=三环定位完成（result=0）；False=定位失败（result!=0，如实返回）。
    耗时与当前任务无关（KF 调优期，超时只作等待上限）。环位姿留在固件里，
    供紧随其后的 0x17 航向订正读取。
    """
    base = bridge.snapshot().get("action_result") or {}
    since = float(base.get("at", 0.0))
    _send(bridge, "MANIP_ACTION(8,0)", protocol.pack_manip_action(8, 0))
    t0 = time.time()
    while time.time() - t0 < timeout_s:
        ar = bridge.snapshot().get("action_result")
        if ar and float(ar.get("at", 0.0)) > since and int(ar.get("action", -1)) == 8:
            return int(ar.get("result", -1)) == 0
        time.sleep(0.2)
    raise RoutineError("三环定位等 0x29 超时 %.0fs" % timeout_s)


def _locate_or_align(bridge, allow_realign=True):
    """三环定位；失败时回退一次"先位置闭环、再定位"。

    失败原因通常是车离站点太远（尤其回程 odom 残差），扫描入口帧里没有环。
    回退用 0x16 车体系像素闭环把车拉回站点，再重做一次定位；不是航向订正的迭代。
    回退后仍失败就如实抛错（不原地死循环）。

    allow_realign=False：**累积样本**用它——那些样本要的就是"不修正看漂移"，
    回退对齐会把车拉回参考位、把要测的累积量抹掉，所以累积段宁可如实失败也不修正。
    """
    if _locate_rings(bridge):
        return
    if not allow_realign:
        raise RoutineError("三环定位失败（累积段不允许回退对齐：会把累积量抹掉）")
    bridge.log("三环定位失败 → 回退：先 0x16 对齐再重试一次")
    _arm_goto(bridge, 180.0, 80.0, 100.0)
    sa = _align_station(bridge)
    if sa.get("code") != 0:
        raise RoutineError("回退对齐未进精度带：code=%s" % sa.get("code"))
    if not _locate_rings(bridge):
        raise RoutineError("三环定位失败（回退对齐后重试仍失败）")


def _turn_to(bridge, heading_deg, timeout_s=60.0):
    """0x08 TURN_TO 绝对航向 + 等 ARRIVED(reason=1)。"""
    since = (bridge.last_arrived() or {}).get("at", 0.0)
    _send(bridge, "TURN_TO(%.1f)" % float(heading_deg),
          protocol.pack_turn_to(int(round(float(heading_deg) * 100))))
    return _wait_arrival(bridge, since)


def _turn_meas(bridge, op):
    """0x18 转向误差标定：op=0 建参考 / op=1 量测（回 0x3E → /status.turnmeas）。"""
    since = (bridge.snapshot().get("turnmeas") or {}).get("at", 0.0)
    _send(bridge, "STATION_TURNMEAS(op=%d)" % int(op),
          protocol.pack_station_turnmeas(int(op)))
    if op == 0:
        return None
    t0 = time.time()
    while time.time() - t0 < 5.0:
        tm = bridge.snapshot().get("turnmeas")
        if tm and tm.get("at", 0.0) > since:
            return tm
        time.sleep(0.02)
    raise RoutineError("转向误差量测超时（0x3E 未到）")


def _turn_error_loop(bridge, n_indep, n_cum, base_deg):
    """转向误差标定主循环（一次一圈 = 4×90° 绝对 TURN_TO）。

    每个样本：收臂 → 转 4×90° 回原航向 → 摆标准观测位姿 → 三环定位 → 0x18 量测。
    前 n_indep 个样本测完用 0x16 把车拉回参考位（独立样本，偏差不累积）；
    后 n_cum 个样本**不修正**（看累积）。全程不发 0x06：重播种会重置 KF 与轮速航向基准。
    为什么必须 4×90°：TURN_TO(360) 被 Chassis_Wrap180 归一成 0 ⇒ 空动作。
    """
    samples = []
    total = int(n_indep) + int(n_cum)
    for k in range(total):
        independent = k < int(n_indep)
        _arm_stow(bridge)                  # 臂此刻在环位工作深度：转车前必须收臂
        for i in range(1, 5):
            _turn_to(bridge, float(base_deg) + 90.0 * i)
        _arm_goto(bridge, OBS_PSI_DEG, OBS_RETRACT_MM, OBS_LOWER_MM)
        _locate_or_align(bridge, allow_realign=independent)
        tm = _turn_meas(bridge, 1)
        att = bridge.snapshot().get("attitude") or {}
        rec = {"kind": "turn_sample", "index": k + 1, "independent": bool(independent),
               "dpsi_arm_deg": tm.get("dpsi_deg"), "dx_mm": tm.get("dx_mm"),
               "dy_mm": tm.get("dy_mm"), "rmse_mm": tm.get("rmse_mm"),
               "valid": tm.get("valid"),
               "yaw_imu_deg": att.get("yaw_imu_deg"),
               "yaw_enc_deg": att.get("yaw_enc_deg")}
        if independent:
            sa = _align_station(bridge)     # 拉回参考位（独立样本的前提）
            rec["align_code"] = sa.get("code")
            rec["df0_mm"] = sa.get("df0_mm")
            rec["dr0_mm"] = sa.get("dr0_mm")
            if sa.get("code") != 0:
                raise RoutineError("样本 %d 拉回参考位失败：code=%s" % (k + 1, sa.get("code")))
        samples.append(rec)
        bridge.log("[TURN] 样本 %d/%d indep=%s dpsi=%.2f dx=%.1f dy=%.1f rmse=%.1f"
                   % (k + 1, total, independent, rec["dpsi_arm_deg"] or 0.0,
                      rec["dx_mm"] or 0.0, rec["dy_mm"] or 0.0, rec["rmse_mm"] or 0.0))
    return samples


def _heading(bridge, target_deg, timeout_s=60.0):
    """0x17 站点三环**航向量测**（纯量测）→ 0x06 三参数声明基准 → 0x08 绝对纠偏。

    口径（docs/KF航向量测口径决策.md 方案 A）：0x17 只量测并上报 e（0x3E，flags bit1=来源 0x17），
    不写航向基准、不动车；航向基准的唯一写点是 0x06 带航向（整机 odom 重置）——旧实现让 0x17
    自己用同一个 h_true 硬置基准（量测双吃 + P/NIS 自证），已废。物理纠偏是本函数随后发的 TURN_TO。

    0x06 的 (x,y) 取**当前地图位姿**：语义是"只声明航向、位置不动"（不是宣称站点标称位姿，
    位置真值由 0x16/站点事务建立）。完成回 ARRIVED(reason=0)；失败回 reason=2。
    """
    since = (bridge.last_arrived() or {}).get("at", 0.0)
    bridge.turnmeas = None                      # 防止读到上一次 0x18 的旧量测
    _send(bridge, "STATION_HEADING(%.1f)" % float(target_deg),
          protocol.pack_station_heading(int(round(float(target_deg) * 100.0))))
    t0 = time.time()
    while time.time() - t0 < timeout_s:
        a = bridge.last_arrived()
        if a and float(a.get("at", 0.0)) > since:
            if int(a.get("reason", -1)) != 0:
                raise RoutineError("航向量测未完成：ARRIVED reason=%s（应 0）" % a.get("reason"))
            break
        time.sleep(0.05)
    else:
        raise RoutineError("航向量测等 ARRIVED 超时 %.0fs" % timeout_s)
    tm = bridge.turnmeas
    if not tm:
        raise RoutineError("0x17 未回报航向量测（0x3E）")
    e_deg = float(tm.get("dpsi_deg") or 0.0)    # 0x17 复用 0x3E：dpsi := 航向误差 e
    h_true = float(target_deg) + e_deg
    snap = bridge.snapshot() or {}
    _calib(bridge, float(snap.get("x", 0.0)), float(snap.get("y", 0.0)), h_true)  # 声明（唯一基准写点）
    _turn_to(bridge, float(target_deg))                                           # 纠偏
    return {"h_true_deg": h_true, "e_deg": e_deg, "arrived": a}


def _anchor_station(bridge, x_nom, y_nom, target_deg):
    """保底到站重锚（与 script/measure_straight_crab.py 的 align_reanchor 同序同容错）：
    arm_observe（在 _align_station 内）→ 0x16 → 0x20 → 0x17 → 0x06 → 0x08。

    0x16 失败不中止：脚本就是继续扫三环；0x17 成功时用当前地图 x/y 只写航向，
    0x16 成功才写站点名义位姿（位置+航向）。0x20 失败如实记录，不伪造重锚。
    """
    rec = {"align": None, "locate_ok": False, "heading": None, "calib": None}
    sa = _align_station(bridge)
    rec["align"] = sa
    bridge.log("[ANCHOR] 0x16 code=%s df0=%s dr0=%s"
               % (sa.get("code"), sa.get("df0_mm"), sa.get("dr0_mm")))
    located = False
    try:
        located = _locate_rings(bridge)
    except RoutineError as exc:
        rec["locate_err"] = str(exc)[:100]
        bridge.log("[ANCHOR] 0x20 失败：%s" % rec["locate_err"])
    rec["locate_ok"] = bool(located)
    if located:
        try:
            rec["heading"] = _heading(bridge, float(target_deg))
        except RoutineError as exc:
            rec["heading_err"] = str(exc)[:100]
            bridge.log("[ANCHOR] 0x17 失败：%s" % rec["heading_err"])
    head_ok = bool(rec.get("heading"))
    if sa.get("code") == 0:
        if head_ok:
            _calib(bridge, x_nom, y_nom, float(target_deg))
            rec["calib"] = "pos+heading"
        else:
            tx, ty = int(round(float(x_nom))), int(round(float(y_nom)))
            _send(bridge, "CALIBRATE_POS(%d,%d)" % (tx, ty),
                  protocol.pack_calibrate(tx, ty))
            time.sleep(0.3)
            rec["calib"] = "pos-only"
    elif head_ok:
        rec["calib"] = "heading-only"
    bridge.log("[ANCHOR] locate=%s heading=%s calib=%s"
               % (rec["locate_ok"], head_ok, rec["calib"]))
    return rec


class Routine:
    """序列执行器（单例由 httpd 持有）。一次只跑一条序列；STOP 由 bridge 上下文失效自然中止。

    序列来源：静态表 SEQUENCES（round/return/observe/... 调试与验收序列）+ 动态 fallback(zone)
    （赛时站点序列，派生自 planner.mission_station_sequence）。POST /run 启动 fallback，
    立即返回；进度/结果用 GET /routine 轮询（running/step/total/zone/step_label/error）。
    """

    def __init__(self):
        self._lock = threading.Lock()
        self._thread = None
        self._task_code = None
        self._display_key = None   # 上次推给任务码显示装置的 (任务码,区域,A,B)，相同就不重发
        self._state = {"name": None, "zone": None, "running": False, "step": 0, "total": 0,
                       "done": False, "error": None, "observations": [],
                       "started_at": None, "finished_at": None,
                       "step_op": None, "step_label": None,
                       "task_code": None, "mission_stats": {}}

    def snapshot(self):
        with self._lock:
            return dict(self._state)

    def task_code(self):
        return self._task_code

    def set_task_code(self, text):
        """手动调试任务码注入；赛时由二维码站扫码，不走此入口。
        解析失败的码不改变现有任务码。"""
        parsed = task_code_mod.TaskCode.parse(text)
        with self._lock:
            self._task_code = parsed
            self._state["task_code"] = parsed.as_dict()
        return parsed

    def is_running(self):
        """是否有序列正在执行（供忙保护判断；不猜、只看执行器真实状态）。"""
        with self._lock:
            return bool(self._state["running"])

    def steps_for(self, name, zone=None, task=None):
        """序列名 → 步骤表。fallback 是动态任务（站点+物料来源 planner）。

        参数/来源错误在**发任何命令前**抛 RoutineError（HTTP 4xx）。
        """
        if name == "fallback":
            # 任务码尚未知时只走二维码前缀。
            if task is None:
                return mission_prefix_steps(zone)
            return mission_steps(zone, task)
        if name not in SEQUENCES:
            raise RoutineError("未知序列 %r（可选：%s）"
                               % (name, ",".join(sorted(list(SEQUENCES) + ["fallback"]))))
        return list(SEQUENCES[name])

    def start(self, bridge, name, zone=None, task_code=None):
        task = None
        if name == "fallback":
            zone = _validate_zone(zone)     # 先校验再起线程：参数错不发任何帧
            # 赛时以二维码为唯一任务码来源；启动时只走二维码前缀。
            # task_code 参数只保留兼容，不参与赛时任务生成。
            with self._lock:
                self._task_code = None
                self._state["task_code"] = None
            if hasattr(bridge, "clear_qr_task_code"):
                bridge.clear_qr_task_code()
        steps = self.steps_for(name, zone, task)  # 序列来源错误同样在起线程前抛
        with self._lock:
            if self._state["running"]:
                raise RoutineError("已有序列在跑：%s" % self._state["name"])
            self._state.update({"name": name, "zone": zone, "running": True, "step": 0,
                                "total": len(steps), "done": False,
                                "error": None, "observations": [],
                                "started_at": time.time(), "finished_at": None,
                                "step_op": None, "step_label": None,
                                "mission_stats": _new_mission_stats()})
        self._thread = threading.Thread(target=self._run,
                                        args=(bridge, name, steps, task),
                                        daemon=True)
        self._thread.start()
        return self.snapshot()

    def _set(self, **kw):
        with self._lock:
            self._state.update(kw)

    def _push_display(self, bridge, task, steps, index):
        """0x41：把「任务码 + 区域 + 两批完成情况」推给任务码显示装置。

        只在内容变化时发（_display_key 去重）：固件收到后也只重画变化的行，
        避免每步都整屏重绘白占 9600 的带宽和命令任务时间。
        """
        area, sa, sb = display_at(steps, index)
        text = task.text if task is not None else None
        key = (text, area, sa, sb)
        if key == self._display_key:
            return
        _send(bridge, "DISPLAY_STATE(%s A=%d B=%d)"
              % (protocol.GOTO_STATIONS.get(area, "?"), sa, sb),
              protocol.pack_display_state(task_code=text, area=area,
                                          state_a=sa, state_b=sb))
        self._display_key = key
        bridge.log("[DISP] %s A=%d B=%d%s"
                   % (protocol.GOTO_STATIONS.get(area, "?"), sa, sb,
                      "" if text is None else " code=%s" % text))

    def _run(self, bridge, name, steps, task=None):
        zone = self.snapshot().get("zone")   # fallback 的区号由 start() 存入状态
        self._display_key = None             # 新一单：强制重推一屏
        stats = _new_mission_stats()
        def bump(key):
            stats[key] = int(stats.get(key, 0)) + 1
            stats["actions"] = int(stats.get("actions", 0)) + 1
            # 正确次数来自固件判据（0x29 的 grasp_ok/place_ok），每次动作后同步一次。
            ar = bridge.snapshot().get("action_result") or {}
            stats["grasp_ok"] = int(ar.get("grasp_ok", stats.get("grasp_ok", 0)))
            stats["place_ok"] = int(ar.get("place_ok", stats.get("place_ok", 0)))
            self._set(mission_stats=dict(stats))
        try:
            # 前置：坐标系已建立（calibrated）**且航向与物理大致一致**。复位后的自动标定
            # 把车播种到启停区1/朝西，与实际站位/朝向完全不符 —— 那种状态下精定位的场地系
            # 换算会整体旋转 2δ（δ=地图航向−真实航向），δ 接近 90° 时修正方向会反向；
            # fallback 的站点级移动同样以 Map 位姿为 0x1B 执行输入。所以真值必须由 /calibrate
            # 建立；本序列只在精定位成功后标定，不拿未验证的位姿去改地图。
            # 这是既有前置（/routine 各序列共用），不是新增安全门：只声明"没标定就没法执行"。
            st = bridge.snapshot()
            if not st.get("calibrated"):
                raise RoutineError("未标定：序列入口要求地图坐标系已建立"
                                   "（等自动标定或先 /calibrate）")
            # 一键入口必须先把 odom 重置到本区启停区：ESP 复位后 Map 默认播种启停区1，
            # 若发车区是2（或车被搬过），直接跑会把整条路线按错误起点规划、跑出地图。
            # 这里用带航向的 0x06 把地图锚到 dock 位姿，并回读 /status 核对后才发运动。
            if name == "fallback" and zone is not None:
                _require_fallback_arm_ready(bridge)
                dz = params.ZONES[int(zone)]
                hd = float(params.RUN_DEFAULT_HEADING_DEG)
                _calib(bridge, float(dz["x"]), float(dz["y"]), hd)
                st2 = bridge.snapshot()
                if (abs(float(st2.get("x", 0.0)) - float(dz["x"])) > 1.0 or
                        abs(float(st2.get("y", 0.0)) - float(dz["y"])) > 1.0):
                    raise RoutineError(
                        "odom 重置到启停区%d 失败：地图 (%.0f,%.0f)"
                        % (int(zone), float(st2.get("x", 0.0)), float(st2.get("y", 0.0))))
                bridge.log("[RUN] odom 重置到启停区%d (%.0f,%.0f,%.0f°)"
                           % (int(zone), float(dz["x"]), float(dz["y"]), hd))
            # 执行上下文：STOP/BOOT/维护会让 bridge.sequence_epoch 变化（既有语义）。
            # 站点级移动的 ARRIVED 等待不设超时配额，只按"上下文失效"判真实中止。
            context = bridge.sequence_epoch() if hasattr(bridge, "sequence_epoch") else None
            obs = []
            for i, step in enumerate(steps):
                op = step[0]
                if op == "GOTO":
                    label = "保底去" + protocol.GOTO_STATIONS[step[1]]
                else:
                    label = None
                self._set(step=i + 1, step_op=op, step_label=label)
                # 任务码显示装置：进入每一步前推一屏（区域 + 两批完成情况）
                self._push_display(bridge, task, steps, i)
                if op == "GOTO":
                    # 站间运动只有 0x1B（固定走廊路网）。桥只发站号，不参与选路/坐标/锚定。
                    sid = int(step[1])
                    spd = int(params.DEFAULT_SPEED_MM_S)
                    # 可选第三元素 flags（bit0 = 本站环位姿只认物料框；暂存区码垛批次）
                    gflags = int(step[2]) if len(step) > 2 else 0
                    since = (bridge.last_arrived() or {}).get("at", 0.0)
                    _send(bridge, "FALLBACK_GOTO_STATION(%d %s)"
                          % (sid, protocol.GOTO_STATIONS.get(sid, "?")),
                          protocol.pack_fallback_goto_station(sid, spd, gflags))
                    arr = _wait_arrival(bridge, since, timeout_s=None, context=context)
                    if int(arr.get("reason", -1)) == 2:
                        raise RoutineError(
                            "保底到站失败（reason=2：走不通，或站点事务未把位姿纠回）")
                    obs.append({"fallback": {"station_id": sid, "arrived": arr}})
                    self._set(observations=list(obs))
                elif op == "TASK_CODE":
                    if task is None:
                        # 赛时唯一来源：底盘相机扫码；未识别就原地继续等。
                        try:
                            from .qr_scan import QRScanStopped, QRUnavailable
                        except Exception as exc:
                            raise RoutineError("二维码扫描模块不可用：%s" % exc)

                        def qr_status(text):
                            self._set(step_label="二维码：%s" % text)

                        def qr_stopped():
                            return (context is not None and hasattr(bridge, "sequence_epoch")
                                    and bridge.sequence_epoch() != context)

                        try:
                            task = bridge.scan_qr(on_status=qr_status, stop=qr_stopped)
                        except QRScanStopped as exc:
                            raise RoutineError(str(exc))
                        except QRUnavailable as exc:
                            raise RoutineError("二维码识别不可用：%s" % exc)
                        self._task_code = task
                        self._set(task_code=task.as_dict())
                        full = mission_steps(zone, task)
                        if len(steps) < 2 or full[:2] != steps[:2]:
                            raise RoutineError("二维码前后任务前缀不一致：%r vs %r"
                                               % (steps[:2], full[:2]))
                        steps[i + 1:] = full[2:]
                        self._set(total=len(steps))
                        bridge.log("[TASK] 二维码识别成功：%s" % task.display())
                    else:
                        bridge.log("[TASK] 使用已校验任务码：%s" % task.display())
                    obs.append({"task_code": task.as_dict()})
                    self._set(observations=list(obs))
                elif op == "RAW_BATCH":
                    batch = int(step[1])
                    picks = task.raw_picks(batch)
                    palette = [p["color"] for p in picks]
                    _send(bridge, "RAW_PALETTE(%s)" % palette,
                          protocol.pack_raw_palette(palette))
                    # 一条指令抓完一批：0x3F palette 就是批次规格（颜色顺序 → 车载槽1/2/3），
                    # 0x20 action=12 由固件连续做完三件（末件动作内收臂），件间不回上位机。
                    self._set(step_label="第%d批原料：颜色%s→车载槽1/2/3（固件内一次抓完）"
                              % (batch + 1, palette))
                    _manip_action(bridge, 12, 0, context,
                                  label="原料第%d批（整批一条指令）" % (batch + 1))
                    for _ in picks:
                        bump("raw_pick")
                elif op == "ROUGH_PLACE":
                    batch = int(step[1])
                    plan = task.rough_place(batch)
                    self._set(step_label="第%d批粗加工放置：环序%s"
                              % (batch + 1, list(plan["ring_order"])))
                    _chain_plan(bridge, plan["ring_for_slot"], plan["ring_order"])
                    # 粗加工放料后面紧跟同站回取（mission_steps 里 ROUGH_PLACE 与
                    # ROUGH_PICKBACK 相邻，中间不移动）⇒ 不置 bit7：不收臂，省掉
                    # "回 HOME 再立刻伸回环上"的 4 条指令往返。
                    _manip_action(bridge, 7, int(plan["level"]), context,
                                  label="粗加工第%d批放料（不收臂）" % (batch + 1))
                    for _ in range(3):
                        bump("rough_place")
                elif op == "ROUGH_PICKBACK":
                    batch = int(step[1])
                    plan = task.rough_place(batch)
                    self._set(step_label="第%d批粗加工回取：环序%s"
                              % (batch + 1, list(plan["ring_order"])))
                    _chain_plan(bridge, plan["ring_for_slot"], plan["ring_order"])
                    _manip_action(bridge, 11, 0, context,
                                  label="粗加工第%d批回取" % (batch + 1))
                    for _ in range(3):
                        bump("rough_pick")
                elif op == "TEMP_PLACE":
                    batch = int(step[1])
                    plan = task.temp_place(batch)
                    self._set(step_label="第%d批暂存放置%s：环序%s"
                              % (batch + 1, "码垛" if plan["level"] else "平面",
                                 list(plan["ring_order"])))
                    _chain_plan(bridge, plan["ring_for_slot"], plan["ring_order"])
                    # 暂存批次之后要跨区移动 ⇒ bit7=1：末件在动作内收臂。
                    _manip_action(bridge, 7, int(plan["level"]) | 0x80, context,
                                  label="暂存第%d批%s（动作内收臂）"
                                  % (batch + 1, "码垛" if plan["level"] else "放料"))
                    for _ in range(3):
                        bump("temp_place")
                elif op == "STOW":
                    _arm_stow(bridge)
                elif op == "MOVE":
                    _, x, y, speed = step
                    since = (bridge.last_arrived() or {}).get("at", 0.0)
                    _send(bridge, "MOVE_TO(%d,%d)" % (x, y),
                          protocol.pack_move_to(int(x), int(y), int(speed)))
                    _wait_arrival(bridge, since)
                elif op == "TURN":
                    _, hd = step
                    since = (bridge.last_arrived() or {}).get("at", 0.0)
                    _send(bridge, "TURN_TO(%.1f)" % hd,
                          protocol.pack_turn_to(int(round(float(hd) * 100))))
                    _wait_arrival(bridge, since)
                elif op == "ARM":
                    _, psi, retract, lower = step
                    _arm_goto(bridge, float(psi), float(retract), float(lower))
                elif op == "LOCATE":
                    _locate_or_align(bridge)
                elif op == "HEADING":
                    _, hd = step
                    _heading(bridge, float(hd))
                elif op == "ANCHOR":
                    _, ax, ay, ahd = step
                    rec = _anchor_station(bridge, ax, ay, ahd)
                    obs.append({"anchor": rec})
                    self._set(observations=list(obs))
                elif op == "ALIGN":
                    sa = _align_station(bridge)
                    obs.append({"align": sa})
                    self._set(observations=list(obs))
                    # 如实判定：code=0 才算进精度带；其它 code 是固件上报的失败/边界，
                    # 此时**不得**继续标定（会把漂移的位姿当成精确位姿锚进地图）。
                    if sa.get("code") != 0:
                        raise RoutineError(
                            "站点精定位未达标：code=%s（%s）du=%s dv=%s px"
                            % (sa.get("code"), sa.get("note"),
                               sa.get("du_px"), sa.get("dv_px")))
                elif op == "CALIB":
                    _, cx, cy, chd = step
                    _calib(bridge, cx, cy, chd)
                elif op == "CALIB_POS":
                    # 0x06 两参数：只锚位置（航向基准不动）。用在"位置真值已由 0x16 建立、
                    # 航向真值已由 0x17 建立"之后清掉 odom 位置偏移——不重新定义车头朝向。
                    _, cx, cy = step
                    _send(bridge, "CALIBRATE_POS(%d,%d)" % (cx, cy),
                          protocol.pack_calibrate(int(cx), int(cy)))
                    time.sleep(0.3)
                    st = bridge.snapshot()
                    if not st.get("calibrated"):
                        raise RoutineError("位置重播种未生效（calibrated 仍为假）")
                    obs.append({"calib_pos": {"x": cx, "y": cy,
                                              "heading_deg": st.get("heading_deg")}})
                    self._set(observations=list(obs))
                elif op == "TURNREF":
                    _turn_meas(bridge, 0)      # 0x18 op=0：建参考点集（含 IMU/轮速/航向快照）
                    att = bridge.snapshot().get("attitude") or {}
                    obs.append({"turn_ref": {"yaw_imu_deg": att.get("yaw_imu_deg"),
                                             "yaw_enc_deg": att.get("yaw_enc_deg")}})
                    self._set(observations=list(obs))
                elif op == "TURNMEAS":
                    tm = _turn_meas(bridge, 1)          # 0x18 op=1：单次量测（臂三环真值）
                    obs.append({"turnmeas": tm})
                    self._set(observations=list(obs))
                    bridge.log("[TURN] dpsi_arm=%.2f dx=%.1f dy=%.1f rmse=%.1f"
                               % (tm.get("dpsi_deg") or 0.0, tm.get("dx_mm") or 0.0,
                                  tm.get("dy_mm") or 0.0, tm.get("rmse_mm") or 0.0))
                elif op == "TURNERR":
                    _, n_ind, n_cum, base_hd = step
                    samples = _turn_error_loop(bridge, n_ind, n_cum, float(base_hd))
                    obs.append({"turn_samples": samples})
                    self._set(observations=list(obs))
                elif op == "WAIT":
                    time.sleep(float(step[1]))
                else:
                    raise RoutineError("未知步骤 %r" % (step,))
            # 最后一步做完再推一屏，否则尾部那批的 DONE 停在最后一步之前的状态
            self._push_display(bridge, task, steps, len(steps))
            self._set(running=False, done=True, finished_at=time.time())
        except Exception as exc:      # 如实上报；不吞
            self._set(running=False, error="%s: %s" % (type(exc).__name__, exc),
                      finished_at=time.time())

# -*- coding: utf-8 -*-
"""标定序列执行（POST /goto 调试执行通路的内核）—— 对基础方法的纯包装。

赛时执行链不走本模块：POST /run {zone} 由 app/routine.py 的 race 序列逐站发
0x1A GOTO_STATION（桥不规划路径、不生成坐标）。本模块只服务调试/验收通路。

为什么有它：绝对航向命令（TURN_TO/MOVE_TO）的正确性依赖"标定基准 = 车的物理位姿"；
把"重置"收进接口本身（入口必做），调用方不需要记得做。

两条执行通路（都从同一个入口重置开始）：
  A) 逐 step —— run_sequence（无 legs 的通路，/goto 与 script/*.py 兼容）：
     1) 0x06 带航向 CALIBRATE(启停区中心, heading) —— 航向 + odom 一起重定义；
     2) 回读 /status 校验航向 ≈ 期望（不通过立即中止，不带坏基准跑）；
     3) 逐条执行 steps 里的 turn/move：原样下发，不量化/不改向/不插值/不加动作，
        每条等 ESP32 的 ARRIVED 再发下一条；
  B) 连续路径 —— run_plan_continuous（POST /goto 带 body.legs）：
     1) 同一入口重置/航向校验；
     2) 逐腿（planner legs）发一帧 0x0C PATH_LEG：固件腿内不停车、位置走 C2 连续曲线、
        航向与平移解耦；桥每条腿只等**一次** ARRIVED；
     3) 腿末 trailing turn（最后一个 move 之后的 turn 步骤）补发 TURN_TO；
        腿内其它 turn 已被固件路径切线吸收，不再逐条下发。
  两条通路都不按累计时长放弃；拒绝/STOP/BOOT/断链/真实故障使序列中止，
  回传未完成步骤（A）或未完成腿（B）。

边界（调用方负责，软件无法自查）：车的物理摆放。
重置的语义是"把车当前朝向定义为 heading"——摆错了就是定义错了。
"""

import threading
import time

from . import params, protocol

# 序列互斥锁：并发两路 /goto 会让两串命令交错下发（车会收到矛盾的 MOVE/TURN）。
# 语义：拿不到锁 → 抛 SeqError（HTTP 409），**不发任何命令**（A §11.6）。
# 用非阻塞获取，绝不排队等待——排队等于让第二个请求在后台突然开始动。
SEQ_LOCK = threading.Lock()


def is_active():
    """是否有序列正在执行（供 UI 决定"任务期间暂停重绘"）。

    MaixCAM 单核：全量重绘一帧会抢占 CPU/GIL，串口 reader 可能收不到 ACK 而使桥
    误判"无应答"。任务期间暂停屏幕刷新，监视走网页（HTTP，不占这块屏）。
    """
    return SEQ_LOCK.locked()


class SeqError(Exception):
    """参数/前置条件错误（HTTP 400）。执行中的失败不抛异常，放 result 里。"""


def _norm180(a):
    return (a + 180.0) % 360.0 - 180.0


def _mdist(ax, ay, bx, by):
    return ((ax - bx) ** 2 + (ay - by) ** 2) ** 0.5


def _send(bridge, name, payload, retries=None, context=None):
    """下发一条命令并判定"是否被固件接纳"。

    **"没听到 ACK" ≠ "这一步失败了"**：ACK 只是 4 字节的"命令帧已受理"回执，
    固件受理后当场 link_ack 再执行阻塞动作；ACK 超时的成因是桥主机调度抖动。
    判定顺序（只有"确证没发出去"才是致命）：
      1) status=="maintenance" / written=False → 字节没进串口，致命；
      2) status==0（固件明确拒绝）→ 致命（参数/方向错，重发无意义）；
      3) acked=False（超时）→ 受理状态未知，返回 None，由调用方按"实际是否到位"
         判定（等 ARRIVED —— 可恢复的权威完成信号）。
    返回 True=已确认受理；False=固件拒绝（抛异常）；None=受理状态未知（超时，继续观察）。

    重发（params.CMD_ACK_RETRY，默认 0=不重发）：TURN_TO/MOVE_TO 目标是幂等的，
    但无命令号的 ACK 无法区分迟到应答，重发会在"等 ARRIVED"处错位；要重发必须先给
    ACK 帧加命令号。
    """
    tries = (params.CMD_ACK_RETRY + 1) if retries is None else retries
    for attempt in range(tries):
        _check_context(bridge, context)
        if context is not None:
            written, acked, status = bridge.send(name, payload, expected_sequence_epoch=context)
        else:
            written, acked, status = bridge.send(name, payload)
        if status == "cancelled":
            raise SeqError("STOP/BOOT/维护使序列上下文失效，不自动续发")
        if status == "maintenance":
            raise SeqError("串口维护中（正在烧录），%s 未执行" % name)
        if not written:
            raise SeqError("串口未连接，%s 未发出" % name)
        if acked:
            if status != 1:
                raise SeqError("%s 被 ESP32 拒绝（ACK=0）" % name)
            return True
        # 超时：可重发（仅当还有次数）
        if attempt + 1 < tries:
            bridge.log("%s 未获 ACK（链路/调度抖动，非执行失败）：重发第 %d 次"
                       % (name, attempt + 2))
    return None     # 受理状态未知：由调用方以"实际是否到位"为准


def _check_context(bridge, context):
    if context is not None and bridge.sequence_epoch() != context:
        raise SeqError("STOP/BOOT/维护使执行上下文失效，不自动续发")


def _wait_arrival(bridge, since, context=None):
    """等新ARRIVED，不按累计时长丢步骤；STOP/BOOT显式取消，不盲重发。

    串口断链 = 真实故障（不是超时）：连续断开超过 params.LINK_LOST_ABORT_S 就
    如实中止序列，不再无限等；车可能仍在执行当前指令（有限时长），不盲目重发。
    """
    closed_since = None
    while True:
        _check_context(bridge, context)
        if hasattr(bridge, "link_open"):
            if bridge.link_open():
                closed_since = None
            else:
                now = time.time()
                if closed_since is None:
                    closed_since = now
                elif now - closed_since > params.LINK_LOST_ABORT_S:
                    raise SeqError("串口断链超过 %.1fs，无法确认到位；"
                                   "车可能仍在执行当前指令/路径（会停在当前腿站点），"
                                   "恢复链路后先读 /status 再决定" % params.LINK_LOST_ABORT_S)
        a = bridge.last_arrived()
        if a and a.get("at", 0.0) > since:
            return a
        time.sleep(0.05)


def _preflight_guard(bridge, plan_id):
    """真实运行前的 plan_id / 时效守卫（app/planner.py / app/sequence.py 头注（行为以源码为准） §4.4.3）。

    - plan_id is None：**完全跳过**（兼容红线：script/*.py 裸发 steps 行为与今日一致）。
    - 给了 plan_id：用当前快照重算计划 ID，不一致 → SeqError（HTTP 409），
      **且在此之前不发任何串口命令**（防"拿旧计划发实车"）。
    重算依赖 planner；planner 不可用（未部署）时保守拒绝，不静默放行。
    """
    if plan_id is None:
        return
    try:
        from . import planner
    except Exception as exc:
        raise SeqError("带 plan_id 调用但规划器不可用：%s" % exc)
    cur = planner.current_plan(bridge)
    if cur is None:
        raise SeqError("带 plan_id 调用但当前无法生成计划（雷达/标定/链路不满足）")
    if cur.get("plan_id") != plan_id:
        raise SeqError("plan_id 不匹配（拿旧计划发实车会被拒）：请求 %s，当前 %s，"
                       "reason=%s" % (plan_id, cur.get("plan_id"), cur.get("reason")))
    if not cur.get("feasible"):
        raise SeqError("当前计划不可行（%s），拒绝下发" % cur.get("reason"))


def _validate_zone(zone):
    """启停区号校验（1/2）；参数错在**发任何命令前**抛出。"""
    try:
        z = int(zone)
    except Exception:
        raise SeqError("zone 必须是 1 或 2（启停区），得到 %r" % (zone,))
    if z not in params.ZONES:
        raise SeqError("未知启停区 %r（支持 %s）" % (z, sorted(params.ZONES)))
    return z


def _prepare_context(bridge, zone, heading_deg, reset, context):
    """入口重置/检查（run_sequence 用）。返回 (info, error|None)。

    reset=True：0x06 带航向 CALIBRATE(zone 中心) → 回读校验航向；
    reset=False：只检查"已标定"，不动位姿。
    """
    if reset:
        base = params.ZONES[int(zone)]
        heading = (params.RUN_DEFAULT_HEADING_DEG if heading_deg is None
                   else float(heading_deg))
        _send(bridge, "CALIBRATE(zone%d)" % int(zone),
              protocol.pack_calibrate(base["x"], base["y"], int(round(heading * 100))),
              context=context)
        time.sleep(params.SEQ_RESET_WAIT_S)
        snap = bridge.snapshot()
        herr = _norm180(snap["heading_deg"] - heading)
        info = {
            "zone_x": base["x"], "zone_y": base["y"], "heading_deg": heading,
            "readback": {"x": snap["x"], "y": snap["y"],
                         "heading_deg": snap["heading_deg"],
                         "calibrated": snap["calibrated"]},
            "heading_err_deg": round(herr, 3),
        }
        if abs(herr) > params.SEQ_RESET_TOL_DEG:
            return info, ("重置后航向回读 %.2f° 与期望 %.2f° 相差 %.2f°（容差 %.1f°），"
                          "中止序列" % (snap["heading_deg"], heading, herr,
                                      params.SEQ_RESET_TOL_DEG))
        return info, None
    snap = bridge.snapshot()
    info = {"skipped": True, "readback": {
        "x": snap["x"], "y": snap["y"], "heading_deg": snap["heading_deg"],
        "calibrated": snap["calibrated"]}}
    if not snap.get("calibrated"):
        return info, "reset=False 但底盘未标定：先跑一次带重置的段再续跑"
    return info, None


def run_fallback_goto_station(bridge, station_id, speed=None):
    """0x1B 保底去站点：Avoid 通道 → TURN_TO/MOVE_TO；不经过 Route/C2。
    只用于显式保底模式；失败如实返回，不静默降级。
    """
    sid = int(station_id)
    if sid not in protocol.GOTO_STATIONS:
        raise SeqError("station_id 需为 %s 之一" % (sorted(protocol.GOTO_STATIONS),))
    spd = params.DEFAULT_SPEED_MM_S if speed is None else int(speed)
    if not 0 <= spd <= 65535:
        raise SeqError("speed 需在 0..65535 mm/s")
    if not SEQ_LOCK.acquire(blocking=False):
        raise SeqError("已有序列在执行中（并发执行被拒），本次不下发任何命令")
    try:
        res = {"ok": False, "mode": "fallback", "station_id": sid,
               "station": protocol.GOTO_STATIONS[sid], "speed": spd,
               "arrived": None, "elapsed_s": 0.0, "error": None}
        t_all = time.time()
        context = bridge.sequence_epoch() if hasattr(bridge, "sequence_epoch") else None
        snap = bridge.snapshot()
        if not snap.get("calibrated"):
            res["error"] = "底盘未标定：先做一次带航向的 /calibrate"
            res["elapsed_s"] = round(time.time() - t_all, 2)
            return res
        since = time.time()
        _send(bridge, "FALLBACK_GOTO_STATION(%d %s)" % (sid, protocol.GOTO_STATIONS[sid]),
              protocol.pack_fallback_goto_station(sid, spd), context=context)
        arr = _wait_arrival(bridge, since, context)
        snap = bridge.snapshot()
        res["arrived"] = {"reason": arr.get("reason"), "x": snap["x"], "y": snap["y"],
                          "heading_deg": snap["heading_deg"]}
        if arr.get("reason") == 2:
            res["error"] = "保底到站失败（reason=2：通道/动作不可行或传感器无数据）"
        else:
            res["ok"] = True
        res["elapsed_s"] = round(time.time() - t_all, 2)
        return res
    finally:
        SEQ_LOCK.release()


def run_goto_station(bridge, station_id, zone=None, heading_deg=None, speed=None,
                     reset=False):
    """去站点（0x1A GOTO_STATION）：桥只发站点 ID，站间路径由固件 core0 生成。

    为什么这条通路是赛时主通路（用户定案 2026-10-24）：任务序列里不出现场地坐标，
    桥不持有站点坐标表（A2）；站间折线/选路/C2 圆角/速度航向剖面全在固件内，
    桥只等一次 ARRIVED。0x0C PATH_LEG 保留为调试/分段下发通路，planner 的走廊复核
    只在 0x0C 上有效。

    参数：
      station_id：0..5（protocol.GOTO_STATIONS）；越界在发任何命令前抛 SeqError。
      zone/heading_deg/reset：与 run_sequence 同语义（reset=True 时先 0x06 带航向重置）。
        **默认 reset=False**：去站点是从当前位置出发，重置会把位姿拉回启停区中心。
      speed：腿内限速 mm/s；None → params.DEFAULT_SPEED_MM_S。

    返回 dict：ok/mode="goto_station"/station_id/station/speed/reset/arrived/elapsed_s/error。
    参数/前置错误抛 SeqError（HTTP 4xx，**未发任何命令**）。
    执行中的失败放 result（不抛）：reason=2（固件规划不可行/传感器无数据）如实上报。
    """
    try:
        sid = int(station_id)
    except Exception:
        raise SeqError("station_id 需为整数，得到 %r" % (station_id,))
    if sid not in protocol.GOTO_STATIONS:
        raise SeqError("station_id 需为 %s 之一，得到 %r"
                       % (sorted(protocol.GOTO_STATIONS), station_id))
    spd = params.DEFAULT_SPEED_MM_S if speed is None else int(speed)
    if not 0 <= spd <= 65535:
        raise SeqError("speed 需在 0..65535 mm/s，得到 %r" % (spd,))

    if not SEQ_LOCK.acquire(blocking=False):
        raise SeqError("已有序列在执行中（并发执行被拒），本次不下发任何命令")
    try:
        res = {"ok": False, "mode": "goto_station", "station_id": sid,
               "station": protocol.GOTO_STATIONS[sid], "speed": spd,
               "zone": zone, "reset": None, "arrived": None, "elapsed_s": 0.0,
               "error": None}
        t_all = time.time()
        context = bridge.sequence_epoch() if hasattr(bridge, "sequence_epoch") else None
        try:
            if reset:
                zone = _validate_zone(zone)
                info, prep_err = _prepare_context(bridge, zone, heading_deg, True, context)
                res["reset"] = info
                if prep_err:
                    res["error"] = prep_err
                    res["elapsed_s"] = round(time.time() - t_all, 2)
                    return res
            else:
                snap = bridge.snapshot()
                if not snap.get("calibrated"):
                    res["error"] = "reset=False 但底盘未标定：先跑一次带重置的段再续跑"
                    res["elapsed_s"] = round(time.time() - t_all, 2)
                    return res

            since = time.time()
            # 0x1A：ACK 表示"规划已受理"，完成信号是 ARRIVED（长动作，ACK 先于执行）
            _send(bridge, "GOTO_STATION(%d %s)" % (sid, protocol.GOTO_STATIONS[sid]),
                  protocol.pack_goto_station(sid, spd), context=context)
            arr = _wait_arrival(bridge, since, context)
            snap = bridge.snapshot()
            res["arrived"] = {"reason": arr.get("reason"), "x": snap["x"], "y": snap["y"],
                              "heading_deg": snap["heading_deg"]}
            if arr.get("reason") == 2:
                res["error"] = ("到站点 %d(%s) 无法执行（reason=2：规划不可行/传感器无数据）"
                                % (sid, protocol.GOTO_STATIONS[sid]))
            else:
                res["ok"] = True
            res["elapsed_s"] = round(time.time() - t_all, 2)
            return res
        except SeqError as exc:
            res["error"] = str(exc)
            res["elapsed_s"] = round(time.time() - t_all, 2)
            return res
    finally:
        SEQ_LOCK.release()


def run_sequence(bridge, zone, steps, heading_deg=None, speed=None, reset=True, plan_id=None):
    """执行"（可选）重置 + 序列"。返回结果 dict（含 ok/每步记录）；参数错抛 SeqError。

    reset=True（默认，整条 / 逐段的第一段）：入口做 0x06 带航向重置（航向+odom），
      把"车当前朝向"定义为 heading、位置定义为启停区中心，再逐条执行。
    reset=False（逐段的后续段）：**不重置**，从车当前已标定的位姿续跑。用于"下一段"
      分段下发——若每段都重置会把位姿错误地拉回启停区中心（车已经不在那儿了）。
      前置：必须先跑过一次带重置的段（否则 MOVE_TO 以复位后的默认位姿为基准，位置是假绿）。
    """
    if not isinstance(steps, (list, tuple)) or not steps:
        raise SeqError('steps 必须是非空数组，如 [{"turn":90},{"move":[2250,550]}]')

    # 并发守卫：同一时刻只允许一路序列（拿不到就拒绝，不排队）
    if not SEQ_LOCK.acquire(blocking=False):
        raise SeqError("已有序列在执行中（并发执行被拒），本次不下发任何命令")
    try:
        return _run_sequence_locked(bridge, zone, steps, heading_deg, speed, reset, plan_id)
    finally:
        SEQ_LOCK.release()


def _run_sequence_locked(bridge, zone, steps, heading_deg, speed, reset, plan_id):
    # plan_id 守卫：**必须在重置/任何下发之前**（否则等于先动再校验）
    _preflight_guard(bridge, plan_id)

    if reset:
        zone = _validate_zone(zone)     # 先校验再动：参数错在发命令前抛出
    default_speed = (params.DEFAULT_SPEED_MM_S if speed is None else int(speed))

    res = {"ok": False, "zone": zone, "reset": None, "steps": [],
           "elapsed_s": 0.0, "failed_step": None, "error": None}
    t_all = time.time()
    context = bridge.sequence_epoch() if hasattr(bridge, "sequence_epoch") else None

    try:
        # ── 1) 入口重置/检查（_prepare_context）──
        info, prep_err = _prepare_context(bridge, zone, heading_deg, reset, context)
        res["reset"] = info
        if prep_err:
            res["error"] = prep_err
            res["elapsed_s"] = round(time.time() - t_all, 2)
            return res

        # ── 2) 逐条执行（原样下发，等 ARRIVED）──
        for i, st in enumerate(steps, 1):
            if not isinstance(st, dict):
                raise SeqError("第 %d 条不是对象：%r" % (i, st))
            t0 = time.time()
            since = time.time()
            # _send 返回 None = "受理状态未知"（ACK 重发后仍超时）——**不是执行失败**：
            # 设备可能已经在动。绝不据此中止整条序列，改为按"实际是否到位"判定（见 _send 注释）。
            accepted = True
            if "turn" in st:
                tgt = float(st["turn"])
                accepted = _send(bridge, "TURN_TO(%.2f°)" % tgt,
                                 protocol.pack_turn_to(int(round(tgt * 100))), context=context) is not None
                kind, want = "turn", tgt
            elif "move" in st:
                mv = st["move"]
                try:
                    tx, ty = int(mv[0]), int(mv[1])
                except Exception:
                    raise SeqError("第 %d 条 move 需为 [tx, ty]，得到 %r" % (i, mv))
                spd = int(st.get("speed", default_speed))
                accepted = _send(bridge, "MOVE_TO(%d,%d)@%d" % (tx, ty, spd),
                                 protocol.pack_move_to(tx, ty, spd), context=context) is not None
                kind, want = "move", (tx, ty)
            else:
                raise SeqError("第 %d 条既无 turn 也无 move：%r" % (i, st))

            arr = _wait_arrival(bridge, since, context)
            snap = bridge.snapshot()
            rec = {"i": i, "kind": kind, "target": want,
                   "x": snap["x"], "y": snap["y"], "heading_deg": snap["heading_deg"],
                   "dt_s": round(time.time() - t0, 2)}
            if not accepted:
                rec["ack_lost"] = True      # 受理回执丢失（链路抖动），已按实际到位判定
            if kind == "turn":
                rec["err_deg"] = round(_norm180(snap["heading_deg"] - want), 3)
            else:
                rec["err_mm"] = round(_mdist(snap["x"], snap["y"], want[0], want[1]), 1)
            rec["reason"] = arr.get("reason")
            res["steps"].append(rec)

        res["ok"] = True
        res["elapsed_s"] = round(time.time() - t_all, 2)
        return res
    except SeqError as exc:
        res["error"] = str(exc)
        res["elapsed_s"] = round(time.time() - t_all, 2)
        # 失败步 = 已完成步数 + 1（失败可能发生在第 1 步的 _send，此时 steps 记录为空）。
        if res["failed_step"] is None:
            res["failed_step"] = len(res["steps"]) + 1
        res["remaining_steps"] = steps[max(0, res["failed_step"]-1):]
        return res


# ══════════════════ 连续路径通路（0x0C PATH_LEG；POST /goto body.legs 调试）══════════════
def _leg_waypoints(leg, start_xy, default_speed):
    """一条腿的 steps → 点位序列 [(x, y, speed), ...]（turn 步骤不产生位移）。

    口径沿用历史实现（git e2714d9 的 _leg_waypoints）：只取 move；连续重复点丢弃；
    与"腿起点（= 车当前位姿）"重合的首点丢弃——固件从当前 Map 位姿起步，
    零长首段没有意义。speed 缺省 = default_speed。
    """
    pts = []
    for st in leg.get("steps", ()):
        if not isinstance(st, dict) or "move" not in st:
            continue
        mv = st["move"]
        try:
            x, y = int(mv[0]), int(mv[1])
        except Exception:
            raise SeqError("腿 %r 的 move 需为 [tx, ty]，得到 %r" % (leg.get("label"), mv))
        spd = int(st.get("speed", default_speed))
        if pts and (x, y) == (pts[-1][0], pts[-1][1]):
            continue
        pts.append((x, y, spd))
    while pts and _mdist(start_xy[0], start_xy[1], pts[0][0], pts[0][1]) < 1.0:
        pts.pop(0)
    return pts


def _leg_trailing_turns(leg):
    """腿内最后一个 move 之后的 turn（站点收尾转向），按序返回（历史同口径）。"""
    turns = []
    seen_move = False
    for st in leg.get("steps", ()):
        if not isinstance(st, dict):
            continue
        if "move" in st:
            seen_move = True
            turns = []
        elif "turn" in st and seen_move:
            turns.append(float(st["turn"]))
    return turns


def _validate_plan_legs(legs):
    """连续路径的结构校验（**拿锁/发任何命令之前**）：形状 + 单腿点位上限 + i16 坐标。

    点位数超过 0x0C 单帧上限（protocol.MAX_PATH_LEG_POINTS）属"基础设施不支持"：
    直接报错，**不得静默截断**——截断会偷偷改变车的实际路径（拐角/站点都变）。
    """
    for idx, leg in enumerate(legs, 1):
        if not isinstance(leg, dict):
            raise SeqError("第 %d 腿不是对象：%r" % (idx, leg))
        steps = leg.get("steps")
        if not isinstance(steps, (list, tuple)) or not steps:
            raise SeqError("第 %d 腿缺少 steps（应传 planner 计划里的 legs 原样）" % idx)
        n = 0
        prev = None
        for st in steps:
            if not isinstance(st, dict) or ("move" not in st and "turn" not in st):
                raise SeqError("第 %d 腿有非法 step：%r" % (idx, st))
            if "move" not in st:
                continue
            mv = st["move"]
            try:
                x, y = int(mv[0]), int(mv[1])
            except Exception:
                raise SeqError("第 %d 腿 move 需为 [tx, ty]，得到 %r" % (idx, mv))
            if not (-32768 <= x <= 32767 and -32768 <= y <= 32767):
                raise SeqError("第 %d 腿点位 (%d,%d) 超出 i16（场地系 mm）" % (idx, x, y))
            if (x, y) != prev:
                n += 1
                prev = (x, y)
        if n > protocol.MAX_PATH_LEG_POINTS:
            raise SeqError("第 %d 腿有 %d 个点位，超过 0x0C 单帧上限 %d"
                           "（基础设施不支持，未下发任何命令；不得静默截断）"
                           % (idx, n, protocol.MAX_PATH_LEG_POINTS))


def run_plan_continuous(bridge, zone, legs, heading_deg=None, speed=None,
                        reset=True, plan_id=None):
    """执行"（可选）入口重置 + planner legs 逐腿连续下发"。返回结果 dict。

    与 run_sequence 的差别：不逐 step 下发 turn/move；每条腿只发一帧 0x0C PATH_LEG
    （固件腿内不停车、C2 连续路径、航向与平移解耦），桥每条腿只等**一次** ARRIVED。
    腿末 trailing turn（最后一个 move 之后的 turn 步骤）按"当前 /status 航向 +
    相对角和"求绝对目标补一条 TURN_TO；腿内其它 turn 已由固件路径切线吸收。

    legs = planner.current_plan()/static_plan() 返回的 plan["legs"] 原样。
    reset/heading 语义与 run_sequence 完全一致（共用 _prepare_context）。
    返回 dict：ok/mode="continuous"/zone/reset/legs/legs_done/legs_total/
    elapsed_s/failed_leg/error/plan_id，失败时 remaining_legs = 未完成腿。
    参数/前置错误抛 SeqError（HTTP 4xx，**未发任何命令**）。
    """
    if not isinstance(legs, (list, tuple)) or not legs:
        raise SeqError("legs 必须是非空数组（planner 计划里的 legs 原样）")
    _validate_plan_legs(legs)       # 参数错在拿锁/下发前抛出
    if not SEQ_LOCK.acquire(blocking=False):
        raise SeqError("已有序列在执行中（并发执行被拒），本次不下发任何命令")
    try:
        return _run_plan_continuous_locked(bridge, zone, legs, heading_deg,
                                           speed, reset, plan_id)
    finally:
        SEQ_LOCK.release()


def _run_plan_continuous_locked(bridge, zone, legs, heading_deg, speed, reset, plan_id):
    # plan_id 守卫：**必须在重置/任何下发之前**（与逐 step 通路同语义）
    _preflight_guard(bridge, plan_id)

    if reset:
        zone = _validate_zone(zone)     # 先校验再动：参数错在发命令前抛出
    default_speed = (params.DEFAULT_SPEED_MM_S if speed is None else int(speed))

    res = {"ok": False, "mode": "continuous", "zone": zone, "reset": None,
           "legs": [], "legs_done": 0, "legs_total": len(legs),
           "elapsed_s": 0.0, "failed_leg": None, "error": None,
           "plan_id": plan_id, "remaining_legs": None}
    t_all = time.time()
    context = bridge.sequence_epoch() if hasattr(bridge, "sequence_epoch") else None

    try:
        # ── 1) 入口重置/检查（与 run_sequence 共用 _prepare_context）──
        info, prep_err = _prepare_context(bridge, zone, heading_deg, reset, context)
        res["reset"] = info
        if prep_err:
            res["error"] = prep_err
            res["elapsed_s"] = round(time.time() - t_all, 2)
            return res

        # ── 2) 逐腿：一帧 0x0C + 一次 ARRIVED；腿末 trailing turn 补 TURN_TO ──
        for idx, leg in enumerate(legs):
            snap = bridge.snapshot()
            pts = _leg_waypoints(leg, (snap["x"], snap["y"]), default_speed)
            if not pts:
                res["legs"].append({"i": idx + 1, "label": leg.get("label"),
                                    "skipped": True,
                                    "reason": "该腿没有 move（已在目标点？）"})
                res["legs_done"] = idx + 1
                continue
            # 腿内限速 = 该腿所有 move step 的 speed 最小值（缺省 = default_speed）
            spd = min(p[2] for p in pts)
            waypoints = [(p[0], p[1]) for p in pts]
            t0 = time.time()
            since = time.time()
            try:
                payload = protocol.pack_path_leg(waypoints, spd)
            except ValueError as exc:
                raise SeqError("第 %d 腿 0x0C 组帧失败：%s" % (idx + 1, exc))
            # _send 返回 None = ACK 超时（受理状态未知，不是失败）：仍按 ARRIVED 判定到位
            accepted = _send(
                bridge, "PATH_LEG(%d,%dpt@%d)" % (idx + 1, len(waypoints), spd),
                payload, context=context) is not None
            arr = _wait_arrival(bridge, since, context)
            snap = bridge.snapshot()
            rec = {"i": idx + 1, "label": leg.get("label"),
                   "points": len(waypoints), "speed": spd,
                   "last": [waypoints[-1][0], waypoints[-1][1]],
                   "x": snap["x"], "y": snap["y"],
                   "heading_deg": snap["heading_deg"],
                   "err_mm": round(_mdist(snap["x"], snap["y"],
                                          waypoints[-1][0], waypoints[-1][1]), 1),
                   "dt_s": round(time.time() - t0, 2),
                   "reason": arr.get("reason")}
            if not accepted:
                rec["ack_lost"] = True     # 受理回执丢失（链路抖动），已按实际到位判定
            fault = None
            if arr.get("reason") == 2:
                fault = "第 %d 腿无法执行（reason=2：几何退化/传感器无数据）" % (idx + 1)
            # 腿末 trailing turn：legs 里最后一个 move 之后的 turn 步骤取和，
            # 绝对目标 = 当前 /status 航向 + 相对角和（腿内 turn 已被路径切线吸收）。
            turns = _leg_trailing_turns(leg)
            if turns and fault is None:
                rel_sum = float(sum(turns))
                # 绝对目标归一到 [0, 360)（固件场地系航向口径：0=东 90=南 180=西 270=北；
                # -180 与 180 物理同向，但保持正数便于现场核对与日志比对）
                tgt = (float(snap["heading_deg"]) + rel_sum) % 360.0
                t1 = time.time()
                since2 = time.time()
                _send(bridge, "TURN_TO(%.2f°)" % tgt,
                      protocol.pack_turn_to(int(round(tgt * 100.0))), context=context)
                arr2 = _wait_arrival(bridge, since2, context)
                rec["turns"] = [{"target": round(tgt, 2), "rel_sum": round(rel_sum, 2),
                                 "reason": arr2.get("reason"),
                                 "dt_s": round(time.time() - t1, 2)}]
                if arr2.get("reason") == 2:
                    fault = "第 %d 腿收尾转向无法执行（reason=2：几何退化/传感器无数据）" % (idx + 1)
            res["legs"].append(rec)
            res["legs_done"] = idx + 1
            if fault:
                res["failed_leg"] = idx + 1
                res["error"] = fault
                res["elapsed_s"] = round(time.time() - t_all, 2)
                res["remaining_legs"] = list(legs[idx:])
                return res

        res["ok"] = True
        res["elapsed_s"] = round(time.time() - t_all, 2)
        return res
    except SeqError as exc:
        res["error"] = str(exc)
        res["elapsed_s"] = round(time.time() - t_all, 2)
        if res["failed_leg"] is None:
            res["failed_leg"] = res["legs_done"] + 1
        res["remaining_legs"] = list(legs[max(0, res["failed_leg"] - 1):])
        return res
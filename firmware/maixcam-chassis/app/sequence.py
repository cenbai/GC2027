# -*- coding: utf-8 -*-
"""标定序列执行（POST /run 的内核）—— 对基础方法的纯包装。

为什么有它：绝对航向命令（TURN_TO/MOVE_TO）的正确性依赖"标定基准 = 车的物理位姿"；
把"重置"收进接口本身（入口必做），调用方不需要记得做。

流程（只做这些，不多做）：
  1) 0x06 带航向 CALIBRATE(启停区中心, heading) —— 航向 + odom 一起重定义；
  2) 回读 /status 校验航向 ≈ 期望（不通过立即中止，不带坏基准跑）；
  3) 逐条执行 steps 里的 turn/move：原样下发，不量化/不改向/不插值/不加动作，
     每条等 ESP32 的 ARRIVED 再发下一条；
  4) 不按累计时长放弃；拒绝/STOP/BOOT/维护使序列中止，回传未完成步骤。

边界（调用方负责，软件无法自查）：车的物理摆放。
重置的语义是"把车当前朝向定义为 heading"——摆错了就是定义错了。
"""

import threading
import time

from . import params, protocol

# 序列互斥锁：并发两路 /run 会让两串命令交错下发（车会收到矛盾的 MOVE/TURN）。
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
        raise SeqError("已有序列在执行中（并发 /run 被拒），本次不下发任何命令")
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

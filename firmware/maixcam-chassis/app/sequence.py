# -*- coding: utf-8 -*-
"""标定序列执行（POST /goto 调试执行通路的内核）—— 对基础方法的纯包装。

赛时执行链不走本模块：POST /run {zone,mode:"fallback"} 由 app/routine.py 的 fallback
序列逐站发 0x1B FALLBACK_GOTO_STATION（桥不规划路径、不生成坐标）。本模块只服务
调试/验收通路：
  1) run_sequence —— POST /goto 的逐 step 通路（0x07 MOVE_TO / 0x08 TURN_TO）：
     1) 0x06 带航向 CALIBRATE(启停区中心, heading) —— 航向 + odom 一起重定义；
     2) 回读 /status 校验航向 ≈ 期望（不通过立即中止，不带坏基准跑）；
     3) 逐条执行 steps 里的 turn/move：原样下发，不量化/不改向/不插值/不加动作，
        每条等 ESP32 的 ARRIVED 再发下一条；
  2) run_fallback_goto_station —— POST /fallback_station 的单站 0x1B。
  不按累计时长放弃；拒绝/STOP/BOOT/断链/真实故障使序列中止，回传未完成步骤。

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
    """0x1B 去站点（**唯一站间运动通路**）：固定走廊路网 → 轴对齐 MOVE_TO + 到站 TURN_TO。
    失败如实返回，不静默降级。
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


def run_sequence(bridge, zone, steps, heading_deg=None, speed=None, reset=True):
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
        return _run_sequence_locked(bridge, zone, steps, heading_deg, speed, reset)
    finally:
        SEQ_LOCK.release()


def _run_sequence_locked(bridge, zone, steps, heading_deg, speed, reset):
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

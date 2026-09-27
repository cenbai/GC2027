# -*- coding: utf-8 -*-
"""标定序列执行（POST /run 的内核）—— 对基础方法的纯包装。

为什么要有它：绝对航向命令（TURN_TO/MOVE_TO）的正确性完全依赖"标定基准
是否等于车的物理位姿"。之前反复出问题，根因都是"忘了重置 / 基准陈旧"——
于是把"重置"这件事收进接口本身，入口必做，调用方不用记得。

流程（只做这些，不多做）：
  1) 0x06 带航向 CALIBRATE(启停区中心, heading) —— 航向 + odom 一起重定义；
  2) 回读 /status 校验航向 ≈ 期望（不通过立即中止，绝不带着坏基准跑）；
  3) 逐条执行 steps 里的 turn/move：【原样下发】，不量化/不改向/不插值/不加动作，
     每条等 ESP32 的 ARRIVED 再发下一条；
  4) 任一步失败或看门狗(reason=2) → 立即中止并如实回报（不继续跑剩下的）。

边界（必须由调用方负责，无法由软件自查）：车的【物理摆放】。
重置的语义是"把车当前朝向定义为 heading"——摆错了就是定义错了。
"""

import time

from . import params, protocol


class SeqError(Exception):
    """参数/前置条件错误（HTTP 400）。执行中的失败不抛异常，放 result 里。"""


def _norm180(a):
    return (a + 180.0) % 360.0 - 180.0


def _mdist(ax, ay, bx, by):
    return ((ax - bx) ** 2 + (ay - by) ** 2) ** 0.5


def _send(bridge, name, payload):
    written, acked, status = bridge.send(name, payload)
    if status == "maintenance":
        raise SeqError("串口维护中（正在烧录），%s 未执行" % name)
    if not written:
        raise SeqError("串口未连接，%s 未发出" % name)
    if not acked:
        raise SeqError("%s 无应答（ACK 超时）" % name)
    if status != 1:
        raise SeqError("%s 被 ESP32 拒绝（ACK=0）" % name)


def _wait_arrival(bridge, since, timeout):
    """等一条【新】ARRIVED（at > since）。返回事件 dict；超时返回 None。"""
    deadline = time.time() + timeout
    while time.time() < deadline:
        a = bridge.last_arrived()
        if a and a.get("at", 0.0) > since:
            return a
        time.sleep(0.05)
    return None


def run_sequence(bridge, zone, steps, heading_deg=None, speed=None, reset=True):
    """执行"（可选）重置 + 序列"。返回结果 dict（含 ok/每步记录）；参数错抛 SeqError。

    reset=True（默认，整条 / 逐段的第一段）：入口做 0x06 带航向重置（航向+odom），
      把"车当前朝向"定义为 heading、位置定义为启停区中心，再逐条执行。
    reset=False（逐段的后续段）：**不重置**，从车当前已标定的位姿续跑。用于"下一段"
      分段下发——若每段都重置会把位姿错误地拉回启停区中心（车已经不在那儿了）。
      前置：必须先跑过一次带重置的段（否则 MOVE_TO 会被固件"未标定"拒绝，如实回报）。
    """
    if not isinstance(steps, (list, tuple)) or not steps:
        raise SeqError('steps 必须是非空数组，如 [{"turn":90},{"move":[2250,550]}]')

    base = None
    if reset:
        try:
            zone = int(zone)
        except Exception:
            raise SeqError("zone 必须是 1 或 2（启停区），得到 %r" % (zone,))
        if zone not in params.ZONES:
            raise SeqError("未知启停区 %r（支持 %s）" % (zone, sorted(params.ZONES)))
        base = params.ZONES[zone]

    heading = (params.RUN_DEFAULT_HEADING_DEG if heading_deg is None
               else float(heading_deg))
    default_speed = (params.DEFAULT_SPEED_MM_S if speed is None else int(speed))

    res = {"ok": False, "zone": zone, "reset": None, "steps": [],
           "elapsed_s": 0.0, "failed_step": None, "error": None}
    t_all = time.time()

    try:
        # ── 1) 入口重置：航向 + odom（这是本接口存在的理由；reset=False 时跳过）──
        if reset:
            _send(bridge, "CALIBRATE(zone%d)" % zone,
                  protocol.pack_calibrate(base["x"], base["y"], int(round(heading * 100))))
            time.sleep(params.SEQ_RESET_WAIT_S)
            snap = bridge.snapshot()
            herr = _norm180(snap["heading_deg"] - heading)
            res["reset"] = {
                "zone_x": base["x"], "zone_y": base["y"], "heading_deg": heading,
                "readback": {"x": snap["x"], "y": snap["y"],
                             "heading_deg": snap["heading_deg"], "calibrated": snap["calibrated"]},
                "heading_err_deg": round(herr, 3),
            }
            if abs(herr) > params.SEQ_RESET_TOL_DEG:
                res["error"] = ("重置后航向回读 %.2f° 与期望 %.2f° 相差 %.2f°（容差 %.1f°），"
                                "中止序列" % (snap["heading_deg"], heading, herr,
                                            params.SEQ_RESET_TOL_DEG))
                res["elapsed_s"] = round(time.time() - t_all, 2)
                return res
        else:
            snap = bridge.snapshot()
            res["reset"] = {"skipped": True, "readback": {
                "x": snap["x"], "y": snap["y"], "heading_deg": snap["heading_deg"],
                "calibrated": snap["calibrated"]}}
            if not snap.get("calibrated"):
                res["error"] = "reset=False 但底盘未标定：先跑一次带重置的段再续跑"
                res["elapsed_s"] = round(time.time() - t_all, 2)
                return res

        # ── 2) 逐条执行（原样下发，等 ARRIVED）──
        for i, st in enumerate(steps, 1):
            if not isinstance(st, dict):
                raise SeqError("第 %d 条不是对象：%r" % (i, st))
            t0 = time.time()
            since = time.time()
            if "turn" in st:
                tgt = float(st["turn"])
                _send(bridge, "TURN_TO(%.2f°)" % tgt,
                      protocol.pack_turn_to(int(round(tgt * 100))))
                kind, want = "turn", tgt
            elif "move" in st:
                mv = st["move"]
                try:
                    tx, ty = int(mv[0]), int(mv[1])
                except Exception:
                    raise SeqError("第 %d 条 move 需为 [tx, ty]，得到 %r" % (i, mv))
                spd = int(st.get("speed", default_speed))
                _send(bridge, "MOVE_TO(%d,%d)@%d" % (tx, ty, spd),
                      protocol.pack_move_to(tx, ty, spd))
                kind, want = "move", (tx, ty)
            else:
                raise SeqError("第 %d 条既无 turn 也无 move：%r" % (i, st))

            arr = _wait_arrival(bridge, since, params.SEQ_STEP_TIMEOUT_S)
            snap = bridge.snapshot()
            rec = {"i": i, "kind": kind, "target": want,
                   "x": snap["x"], "y": snap["y"], "heading_deg": snap["heading_deg"],
                   "dt_s": round(time.time() - t0, 2)}
            if kind == "turn":
                rec["err_deg"] = round(_norm180(snap["heading_deg"] - want), 3)
            else:
                rec["err_mm"] = round(_mdist(snap["x"], snap["y"], want[0], want[1]), 1)
            if arr is None:
                rec["reason"] = None
                rec["error"] = "等待 ARRIVED 超时（%.0fs）" % params.SEQ_STEP_TIMEOUT_S
                res["steps"].append(rec)
                res["failed_step"] = i
                res["error"] = "第 %d 条 %s 未在 %.0fs 内到位" % (
                    i, kind, params.SEQ_STEP_TIMEOUT_S)
                res["elapsed_s"] = round(time.time() - t_all, 2)
                return res
            rec["reason"] = arr.get("reason")
            res["steps"].append(rec)
            if arr.get("reason") == 2:
                res["failed_step"] = i
                res["error"] = "第 %d 条 %s 触发看门狗超时（reason=2）" % (i, kind)
                res["elapsed_s"] = round(time.time() - t_all, 2)
                return res

        res["ok"] = True
        res["elapsed_s"] = round(time.time() - t_all, 2)
        return res
    except SeqError as exc:
        res["error"] = str(exc)
        res["elapsed_s"] = round(time.time() - t_all, 2)
        if res["failed_step"] is None and res["steps"]:
            res["failed_step"] = len(res["steps"]) + 1
        return res

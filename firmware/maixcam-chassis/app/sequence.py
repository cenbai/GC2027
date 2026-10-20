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
  4) 累计等待不退出；真实故障(reason=2)/拒绝/STOP/BOOT/维护停止续发，回传未完成步骤。

边界（必须由调用方负责，无法由软件自查）：车的【物理摆放】。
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

    ⚠ 2026-10-07 事故的结构性对策：MaixCAM 只有 1 个核，屏幕面板重绘一帧实测 ≈570ms
    （draw_string 纯软件渲染，中文字体下每字符 ~0.7ms）。只要它在任务执行期间抢 CPU/GIL，
    串口 reader 就可能收不到 4 字节 ACK ⇒ 桥误判"无应答" ⇒ 中止整条路径。
    与其反复调参，不如**在任务执行期间彻底停掉屏幕刷新**：任务期间真正的监视手段是
    网页（http://<ip>:8080，走 HTTP、不占这块屏），屏幕是调试面板，让位。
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

    ⚠ 语义要点（2026-10-07 实机事故后修正）：
    **"没听到 ACK" ≠ "这一步失败了"。** ACK 只是 4 字节的"命令帧已受理"回执，
    固件是「先执行/锁存目标、当场 link_ack」——所以丢失一帧 ACK 时车其实照常动了。
    而 ACK 超时的真实成因是**桥主机（MaixCAM 单核）被 UI 全量重绘打满**，
    reader 线程拿不到调度：实测桥侧 ACK 延迟 p99=1583ms、max=2710ms，
    超过 CMD_TIMEOUT_S=1.5s 就误判。原实现把它当致命错误 → 整条 29/30 步的计划作废
    （实机：第 20 步 TURN_TO 报无应答，1.7s 后车实际转向到位，序列却已中止）。

    现在的判定顺序（只有"确证没发出去"才是致命）：
      1) status=="maintenance" / written=False → 字节没进串口，**致命**（安全必需）
      2) status==0（固件明确拒绝） → **致命**（未标定/互锁/参数错，重发无意义）
      3) acked=False（超时）→ **不是致命**：受理状态未知，返回 None，由调用方
         **按实际是否到位判定**（等 ARRIVED —— 它是 15B、可恢复的权威完成信号，
         实机已证 ACK 丢失时命令照样执行、照样发 ARRIVED）
    返回 True=已确认受理；False=固件拒绝（抛异常）；None=受理状态未知（超时，继续观察）。

    关于重发（params.CMD_ACK_RETRY，**默认 0 = 不重发**）：
    目标本身是幂等的（TURN_TO/MOVE_TO 是绝对目标，重设不会叠加位移），
    但**重发不安全**：NAV 忙时它会把重复命令塞进**单槽** pending_cmd（nav.cpp），
    原命令完成后再发一次 ARRIVED，会被 sequence 的下一步**误当成自己的到位**（错位）。
    要启用重发，必须先让 ACK 帧带上命令号（protocol 无命令号时无法区分迟到 ACK）。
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
    如实中止序列，不再无限等；车可能仍在执行当前指令/路径（有限时长，会停在
    当前腿的站点），不盲目重发。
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
    """入口重置/检查（run_sequence 与 run_path 共用）。返回 (info, error|None)。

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


def _leg_waypoints(leg, start_xy, default_speed):
    """把一条腿的 steps 转成点位序列 [(x, y, speed), ...]。

    只取 move；turn 由 ESP 从相邻段方向自行推出（起点/站点原地转向由 traj 处理）。
    与当前位置重合的首点丢弃（traj 要求段长 ≥1mm）。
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
    """腿内最后一个 move 之后的 turn（到站/收尾转向），按序返回。"""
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


def run_sequence(bridge, zone, steps, heading_deg=None, speed=None, reset=True, plan_id=None):
    """执行"（可选）重置 + 序列"。返回结果 dict（含 ok/每步记录）；参数错抛 SeqError。

    reset=True（默认，整条 / 逐段的第一段）：入口做 0x06 带航向重置（航向+odom），
      把"车当前朝向"定义为 heading、位置定义为启停区中心，再逐条执行。
    reset=False（逐段的后续段）：**不重置**，从车当前已标定的位姿续跑。用于"下一段"
      分段下发——若每段都重置会把位姿错误地拉回启停区中心（车已经不在那儿了）。
      前置：必须先跑过一次带重置的段（否则 MOVE_TO 会被固件"未标定"拒绝，如实回报）。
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
        # ── 1) 入口重置/检查（与 run_path 共用 _prepare_context）──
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
            if arr.get("reason") == 2:
                res["failed_step"] = i
                res["error"] = "第 %d 条 %s 触发反馈/边界安全停车（reason=2）" % (i, kind)
                res["elapsed_s"] = round(time.time() - t_all, 2)
                res["remaining_steps"] = steps[i-1:]
                return res

        res["ok"] = True
        res["elapsed_s"] = round(time.time() - t_all, 2)
        return res
    except SeqError as exc:
        res["error"] = str(exc)
        res["elapsed_s"] = round(time.time() - t_all, 2)
        # 失败步 = 已完成的步数 + 1。
        # ⚠ 原条件 "and res[steps]" 是错的：如果失败发生在**第 1 步的 _send**
        #   （此时 res["steps"] 还是空），failed_step 会留成 None，现场只能靠
        #   cmds.last 里的命令名去猜是哪一步（2026-10-07 事故复盘时踩到）。
        #   现在无条件补位：只要还没记过 failed_step，就取"下一步"。
        if res["failed_step"] is None:
            res["failed_step"] = len(res["steps"]) + 1
        res["remaining_steps"] = steps[max(0, res["failed_step"]-1):]
        return res



def run_path(bridge, zone, plan, heading_deg=None, speed=None, reset=True, replan=None):
    """执行"（可选）重置 + 按腿下发点位序列"（POST /run_path 的内核）。

    与 run_sequence 的差别：不再逐 step 下发 turn/move；每条腿只发一条点位序列
    （0x0C/0x0D/0x0E），执行序列（加减速/圆角/起点转向）由 ESP32 生成。
    入口重置、失败语义、互斥锁、等 ARRIVED 的逻辑与 run_sequence 一致。

    replan(completed_legs) -> plan|None：可选。每完成一条腿、下一条腿开始前调用，
      用"从当前站位姿继续走剩余任务点"的新计划替换剩余腿（到站切换语义）。
      返回 None/不可行时保留原剩余腿，不中断（避免无根据失败）。
    """
    if not isinstance(plan, dict) or not plan.get("legs"):
        raise SeqError("plan 缺少 legs（先 GET /plan 生成计划）")
    if not SEQ_LOCK.acquire(blocking=False):
        raise SeqError("已有序列在执行中（并发 /run_path 被拒），本次不下发任何命令")
    try:
        return _run_path_locked(bridge, zone, plan, heading_deg, speed, reset, replan)
    finally:
        SEQ_LOCK.release()


def _run_path_locked(bridge, zone, plan, heading_deg, speed, reset, replan=None):
    legs = list(plan.get("legs") or [])
    if reset:
        zone = _validate_zone(zone)     # 先校验再动
    default_speed = (params.DEFAULT_SPEED_MM_S if speed is None else int(speed))
    res = {"ok": False, "zone": zone, "reset": None, "legs": [],
           "elapsed_s": 0.0, "failed_leg": None, "error": None,
           "plan_id": plan.get("plan_id"), "replans": []}
    t_all = time.time()
    context = bridge.sequence_epoch() if hasattr(bridge, "sequence_epoch") else None
    completed = 0
    cur_leg = None
    try:
        info, prep_err = _prepare_context(bridge, zone, heading_deg, reset, context)
        res["reset"] = info
        if prep_err:
            res["error"] = prep_err
            res["elapsed_s"] = round(time.time() - t_all, 2)
            return res

        while legs:
            # 到站重规划：只用"剩余任务点"重新规划，从车当前真实位姿继续。
            if replan is not None and completed > 0:
                try:
                    new_plan = replan(completed)
                except Exception as exc:
                    new_plan = None
                    res["replans"].append({"at_leg": completed, "error": repr(exc)})
                if new_plan and new_plan.get("feasible") and new_plan.get("legs"):
                    if (new_plan.get("plan_id") != res["plan_id"]):
                        res["replans"].append({"at_leg": completed,
                                               "plan_id": new_plan.get("plan_id"),
                                               "legs": len(new_plan["legs"])})
                        res["plan_id"] = new_plan.get("plan_id")
                    legs = list(new_plan["legs"])
            cur_leg = legs.pop(0)
            snap = bridge.snapshot()
            pts = _leg_waypoints(cur_leg, (snap["x"], snap["y"]), default_speed)
            if not pts:
                res["legs"].append({"i": completed + 1, "label": cur_leg.get("label"),
                                    "skipped": True,
                                    "reason": "该腿没有 move（已在目标点？）"})
                completed += 1
                cur_leg = None
                continue
            wps = [{"x": p[0], "y": p[1], "stop": (i == len(pts) - 1), "speed": p[2]}
                   for i, p in enumerate(pts)]
            t0 = time.time()
            since = time.time()
            written, acked, status = bridge.send_path(wps)
            if not written:
                raise SeqError("串口未连接：第 %d 腿点位未发出" % (completed + 1))
            if status == 0:
                raise SeqError("第 %d 腿点位被 ESP32 拒绝（未标定/收点不全/忙）"
                               % (completed + 1))
            # ACK 丢失不致命：等 ARRIVED（15B、可恢复的完成信号）
            arr = _wait_arrival(bridge, since, context)
            snap = bridge.snapshot()
            rec = {"i": completed + 1, "label": cur_leg.get("label"), "points": len(wps),
                   "last": [wps[-1]["x"], wps[-1]["y"]],
                   "x": snap["x"], "y": snap["y"], "heading_deg": snap["heading_deg"],
                   "err_mm": round(_mdist(snap["x"], snap["y"],
                                          wps[-1]["x"], wps[-1]["y"]), 1),
                   "dt_s": round(time.time() - t0, 2),
                   "reason": arr.get("reason"), "ack_lost": not acked}
            # 到站收尾转向：点位协议暂不带 heading 字段，先用已验证的 TURN_TO。
            for tgt in _leg_trailing_turns(cur_leg):
                t1 = time.time()
                since2 = time.time()
                _send(bridge, "TURN_TO(%.2f°)" % tgt,
                      protocol.pack_turn_to(int(round(tgt * 100.0))), context=context)
                arr2 = _wait_arrival(bridge, since2, context)
                rec.setdefault("turns", []).append(
                    {"target": tgt, "reason": arr2.get("reason"),
                     "dt_s": round(time.time() - t1, 2)})
            res["legs"].append(rec)
            completed += 1
            cur_leg = None
            if arr.get("reason") == 2:
                res["failed_leg"] = completed
                res["error"] = "第 %d 腿触发反馈/边界安全停车（reason=2）" % completed
                res["elapsed_s"] = round(time.time() - t_all, 2)
                res["remaining_legs"] = legs
                return res

        res["ok"] = True
        res["elapsed_s"] = round(time.time() - t_all, 2)
        return res
    except SeqError as exc:
        res["error"] = str(exc)
        res["elapsed_s"] = round(time.time() - t_all, 2)
        if res["failed_leg"] is None:
            res["failed_leg"] = completed + 1
        res["remaining_legs"] = ([cur_leg] if cur_leg is not None else []) + legs
        return res
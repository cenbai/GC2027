# -*- coding: utf-8 -*-
"""场景序列模块：在底盘 MaixCAM 本机执行预定义序列（KF 收敛用）。

为什么必须在本机执行：卡尔曼滤波需要"同一条序列反复跑、每趟取一次站点观测"。
序列若由上位机一步步手动下发，时序不可复现、观测口径会漂，人也必须一直在场。
本模块把序列定义与执行收进桥（机器人自己的决策层）：一次 POST 触发，桥本地
逐步推进、本地取 ESP32 侧观测；上位机只读状态，不参与每一步。

序列 = 步骤表（纯数据，加新序列只加一个 tuple 列表）：
  ("STOW",)                      出发前收臂：先升到顶再缩回（安全包络里最稳的序）
  ("MOVE", x, y, speed)          0x07 MOVE_TO：nav_move_to 锁当前航向 ⇒ 平移不改航向
  ("TURN", heading_deg)          0x08 TURN_TO：原地转向
  ("ARM", psi, retract, lower)   0x26 伸缩/升降（mm）+ 0x21 转臂（度）到绝对位姿
  ("MEASURE", window_s)          0x2F 开上行窗口，读 ESP32 侧 [KF]/[AC] 作为本趟观测
  ("ALIGN",)                     0x16 站点精定位闭环（固件测环心→修底盘，等 0x3B 结果）
  ("WAIT", s)

观测口径（唯一判据）：MEASURE 读 ESP32 串口文本里的
  [KF] id=1 station_align x=[du,dv] ...   ← 卡尔曼滤波后的像素误差
  [AC] item0 cu=.. cv=.. w=.. h=.. score=.. no=..  ← 本帧原始环心
不读 /status 的位置/航向做对错判断：odom 只用于给底盘发相对动作，不是量测。
"""
import re
import threading
import time

from . import protocol

class RoutineError(Exception):
    pass

# ── 序列定义（用户定的第一条流程；后续序列照此追加）────────────────────
# seq1：启停区2 → (2050,2050) → (1200,2050) → 原地转 180°(朝东)
#        → 臂展开到标准观测位姿【转臂180°、伸缩80mm、升降100mm】→ 取站点观测。
SEQ1 = [
    ("STOW",),
    ("MOVE", 2050, 2050, 150),
    ("MOVE", 1200, 2050, 150),
    ("TURN", 0),
    ("ARM", 180.0, 80.0, 100.0),
    ("MEASURE", 2.5),
    ("ALIGN",),          # 固件闭环：按本趟环心误差把底盘修到参考像素（验收 1cm）
]

# return：把 seq1 原序列【倒过来】走回启停区2 —— 不是另开一条回程线。
# 终点(1200,2050) → 收臂 → 转回 180°(朝西) → 回 (2050,2050) → 回 (2250,2250)。
# 这样回程就是出程同一条几何路径的反向，路径唯一，不再每次一条新线。
RETURN = [
    ("STOW",),
    ("TURN", 180),
    ("MOVE", 2050, 2050, 150),
    ("MOVE", 2250, 2250, 150),
]

SEQUENCES = {"seq1": SEQ1, "return": RETURN}

_KF_RE = re.compile(
    r"\[KF\] id=(\d+) \S+ x=\[([-\d.]+),([-\d.]+)\] Pdiag=\[([-\d.]+),([-\d.]+)\]"
    r" upd=(\d+) inn=\[([-\d.]+),([-\d.]+)\] ok=(\d+)")
_AC_RE = re.compile(
    r"\[AC\] item0 cu=([-\d.]+) cv=([-\d.]+) w=(\d+) h=(\d+) score=(\d+) no=(\d+) fl=(\S+)")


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


def _wait_arrival(bridge, since, timeout_s=60.0):
    """等一次新的 ARRIVED（0x09 是权威完成事件）；超时不判失败以外的任何东西。"""
    t0 = time.time()
    while time.time() - t0 < timeout_s:
        a = bridge.last_arrived()
        if a and a.get("at", 0.0) > since:
            return a
        time.sleep(0.05)
    raise RoutineError("等 ARRIVED 超时 %.0fs（未确认到位）" % timeout_s)


def _arm_pos(bridge, axis):
    _send(bridge, "ARM_POS(%d)" % axis, protocol.pack_arm_pos(axis))
    return bridge.wait_arm_pos(axis)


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
        time.sleep(0.1)
    raise RoutineError("轴 %d 移动未确认停止（%.0fs）" % (axis, timeout_s))


def _arm_stow(bridge):
    """出发前收臂：升到顶 → 缩回。先升后缩是安全包络里最稳的顺序。"""
    up = _arm_pos(bridge, 0)
    lower_mm = float(up.get("pos_mm", 0.0)) if up else 0.0
    # 留 2mm 余量：升降零点在上端软限位，顶死会被 arm_move_mm 判越限直接拒绝
    # （实测：lower=99.76 时升 100mm → 目标 -0.24mm → ACK=0）。
    raise_mm = lower_mm - 2.0
    if raise_mm > 1.0:
        _arm_move(bridge, 0, raise_mm)            # 0=上升
    cur = _arm_pos(bridge, 1)
    ret = float(cur.get("pos_mm", 0.0)) if cur else 0.0
    if ret < 118.0:
        _arm_move(bridge, 3, 120.0 - ret)         # 3=收回


def _arm_goto(bridge, psi, retract, lower):
    """绝对臂位姿。顺序：伸缩 → 转臂 → 升降（从收拢状态出发最稳）。"""
    # 伸缩轴回读是 retract_mm：数值增大 = 更回缩。所以 0x26 的方向是反的：
    # 目标比当前大 ⇒ 继续收回（dir=3）；目标比当前小 ⇒ 伸长（dir=2）。
    cur = _arm_pos(bridge, 1)
    cur_ret = float(cur.get("pos_mm", 0.0)) if cur else 0.0
    if retract > cur_ret + 1.0:
        _arm_move(bridge, 3, retract - cur_ret)   # 3=收回
    elif retract < cur_ret - 1.0:
        _arm_move(bridge, 2, cur_ret - retract)   # 2=伸长
    _send(bridge, "SERVO_SET(0,%.1f)" % psi, protocol.pack_servo_set(0, float(psi)))
    time.sleep(0.5)
    cur = _arm_pos(bridge, 0)
    cur_low = float(cur.get("pos_mm", 0.0)) if cur else 0.0
    if lower > cur_low + 1.0:
        _arm_move(bridge, 1, lower - cur_low)     # 1=降低
    elif lower < cur_low - 1.0:
        _arm_move(bridge, 0, cur_low - lower)     # 0=上升


def _align_station(bridge, timeout_s=60.0):
    """0x16 站点精定位闭环：固件自己测环心→算修正→动底盘，1~2 步收敛；等 0x3B 结果。

    判据：code=0 才算进精度带（验收 1cm）；其它 code 是固件如实上报的失败/边界，
    本函数原样返回，由序列日志与调用方看 note——不把失败伪装成"到位"。
    """
    since = (bridge.snapshot().get("station_align") or {}).get("at", 0.0)
    _send(bridge, "STATION_ALIGN(start)", protocol.pack_station_align(0))
    t0 = time.time()
    while time.time() - t0 < timeout_s:
        sa = bridge.snapshot().get("station_align")
        if sa and sa.get("at", 0.0) > since:
            return sa
        time.sleep(0.1)
    raise RoutineError("等站点精定位结果超时（0x3B 未到）%.0fs" % timeout_s)


def _measure(bridge, window_s):
    """开臂端相机上行窗口，取 ESP32 侧 [KF]/[AC] 作为本趟观测。窗口结束立刻关上行。"""
    _send(bridge, "ARM_CAM(mode=1)", protocol.pack_arm_cam_ctl(0, 1))
    try:
        time.sleep(float(window_s))
        rows = list(bridge.raw_lines)
    finally:
        try:
            _send(bridge, "ARM_CAM(mode=0)", protocol.pack_arm_cam_ctl(0, 0))
        except Exception:
            pass
    kf = None
    ring = None
    for _ts, text in rows:
        m = _KF_RE.search(text)
        if m:
            kf = {"id": int(m.group(1)), "du": float(m.group(2)), "dv": float(m.group(3)),
                  "pdu": float(m.group(4)), "pdv": float(m.group(5)),
                  "updates": int(m.group(6)),
                  "inn_u": float(m.group(7)), "inn_v": float(m.group(8)),
                  "ok": int(m.group(9))}
        m = _AC_RE.search(text)
        if m:
            ring = {"cu": float(m.group(1)), "cv": float(m.group(2)),
                    "w": int(m.group(3)), "h": int(m.group(4)),
                    "score": int(m.group(5)), "ring_no": int(m.group(6)),
                    "flags": m.group(7)}
    if kf is None and ring is None:
        raise RoutineError("观测窗口内没有 [KF]/[AC] 行（检查臂端相机上行与链路）")
    return {"kf": kf, "ring": ring, "window_s": float(window_s)}


class Routine:
    """序列执行器（单例由 httpd 持有）。一次只跑一条序列；STOP 由 bridge 上下文失效自然中止。"""

    def __init__(self):
        self._lock = threading.Lock()
        self._thread = None
        self._state = {"name": None, "running": False, "step": 0, "total": 0,
                       "done": False, "error": None, "observations": [],
                       "started_at": None, "finished_at": None}

    def snapshot(self):
        with self._lock:
            return dict(self._state)

    def start(self, bridge, name):
        if name not in SEQUENCES:
            raise RoutineError("未知序列 %r（可选：%s）" % (name, ",".join(sorted(SEQUENCES))))
        with self._lock:
            if self._state["running"]:
                raise RoutineError("已有序列在跑：%s" % self._state["name"])
            self._state.update({"name": name, "running": True, "step": 0,
                                "total": len(SEQUENCES[name]), "done": False,
                                "error": None, "observations": [],
                                "started_at": time.time(), "finished_at": None})
        self._thread = threading.Thread(target=self._run, args=(bridge, name), daemon=True)
        self._thread.start()
        return self.snapshot()

    def _set(self, **kw):
        with self._lock:
            self._state.update(kw)

    def _run(self, bridge, name):
        try:
            obs = []
            for i, step in enumerate(SEQUENCES[name]):
                op = step[0]
                self._set(step=i + 1)
                if op == "STOW":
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
                elif op == "MEASURE":
                    obs.append(_measure(bridge, step[1]))
                    self._set(observations=list(obs))
                elif op == "ALIGN":
                    obs.append({"align": _align_station(bridge)})
                    self._set(observations=list(obs))
                elif op == "WAIT":
                    time.sleep(float(step[1]))
                else:
                    raise RoutineError("未知步骤 %r" % (step,))
            self._set(running=False, done=True, finished_at=time.time())
        except Exception as exc:      # 如实上报；不吞
            self._set(running=False, error="%s: %s" % (type(exc).__name__, exc),
                      finished_at=time.time())

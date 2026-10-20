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
  ("CALIB", x, y, heading_deg)   0x06 带航向重播种：把车此刻位姿定义为站点标称位姿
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

# ── 序列定义 ─────────────────────────────────────────────────────────
# round：粗加工区 ⇄ 暂存区，去回同一条路径；每站「精定位 → 重播种标定」。
#
# 航向约定：场地系 x 右正 = 东、y 下正 = 南；航向 = 车头方向角（0=东 90=南 180=西 270=北）。
# 臂端相机在 ψ=180° 观测位姿下看向**车体右侧**（实测：粗加工区站位车头朝东即可把环
# 收进画面正中）——这就是两站航向的由来：
#   粗加工区 (1200,2050)：环心 (1200,2325) 在车正南 ⇒ 车头朝**东 0°**，右侧指向南；
#   暂存区   (350,1200) ：环心 (75,1200)   在车正西 ⇒ 车头朝**南 90°**，右侧指向西。
# 两站都是「环在车右 275mm」，同一观测臂位姿、同一 J，精定位参数完全一致。
#
# 路径（去回同一条，只差航向切换点）：
#   (1200,2050) --朝东--> (1200,1200) --朝东--> (350,1200) --顺时针90°--> 朝南(观测/精定位)
#   ｜回程同一路径反向：朝南 --逆时针90°--> 朝东 --> (1200,1200) --> (1200,2050) --> 朝东(观测/精定位)
# 朝东期间都是保航向平移（车体左侧/后方蟹行），到站才原地转向 —— 转向只在站点发生。
#
# 每站为什么必须「精定位 → 标定」：精定位把车拉到站点精确位姿（环心回参考像素），
# 标定把地图坐标重新锚到该站标称位姿，清掉这一程累积的 odom 偏移 —— 误差不跨站。
# ⚠ 前置：启动序列前地图航向必须与物理航向大致一致（精定位要用 map_get 的航向把
#   车体系修正量旋到场地系）；复位后默认播种启停区1/朝西，与粗加工区/朝东不符，
#   所以起步前要先 /calibrate 到 (1200,2050,0)。序列内部只在精定位成功后标定。
ROUND_TRIP = [
    # ── 粗加工区：观测 → 精定位 → 重播种（车头朝东 0°）──
    ("ARM", 180.0, 80.0, 100.0),   # 标准观测位姿（已在该位姿时不动）
    ("ALIGN",),                    # 0x16 精定位（验收 1cm）
    ("CALIB", 1200, 2050, 0.0),    # 重播种：粗加工区精确位姿（车头朝东）
    # ── 去程：保航向朝东 → 场心 → 暂存区 ──
    ("STOW",),                     # 收臂再走（安全包络）
    ("MOVE", 1200, 1200, 150),     # 朝东不变：车体左移北上
    ("MOVE", 350, 1200, 150),      # 朝东不变：车体后退西行
    ("TURN", 90.0),                # 顺时针 90°：东 0° → 南 90°，臂指向暂存区环
    ("ARM", 180.0, 80.0, 100.0),   # 臂展开到环上方
    ("ALIGN",),                    # 暂存区精定位（参数与粗加工区相同）
    ("CALIB", 350, 1200, 90.0),    # 重播种：暂存区精确位姿（车头朝南）
    # ── 回程：同一路径反向 ──
    ("STOW",),
    ("TURN", 0.0),                 # 逆时针 90°：南 90° → 东 0°，转回出发航向
    ("MOVE", 1200, 1200, 150),     # 朝东不变：车体前进东行
    ("MOVE", 1200, 2050, 150),     # 朝东不变：车体右移南下
    ("ARM", 180.0, 80.0, 100.0),
    ("ALIGN",),                    # 回程终点精定位（误差不跨站）
    ("CALIB", 1200, 2050, 0.0),    # 重播种：回粗加工区精确位姿
]

SEQUENCES = {"round": ROUND_TRIP}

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


def _arm_pos(bridge, axis, tries=4):
    """只读回读：超时/单帧 ACK=0 一律重发，不把"读一次没回"升级成序列失败。

    实机依据（2026-10-20）：臂轴移动时主循环被速度闭环阻塞约 1.7s，期间 USB 命令排队，
    ARM_POS 查询会超时（桥日志 1.5s timeout），排队帧偶尔还会被截断——固件对短帧回 ACK=0。
    读失败不是任务失败，重发即可；连续 4 次读不到才是真故障。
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
            # 前置：坐标系已建立 **且航向与物理大致一致**。复位后的自动标定把车播种到
            # 启停区1/朝西，与实际站位/朝向完全不符 —— 那种状态下精定位的场地系换算会
            # 整体旋转 2δ（δ=地图航向−真实航向），δ 接近 90° 时修正方向会反向、来回乱走。
            # 所以到手第一步是先 /calibrate 到真实物理位姿；本序列只在精定位成功后标定，
            # 不拿未验证的位姿去改地图（上一次跑出地图外就是这一步做错了）。
            st = bridge.snapshot()
            if not st.get("calibrated"):
                raise RoutineError("未标定：精定位闭环入口被固件拒绝（等自动标定或先 /calibrate）")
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
                elif op == "WAIT":
                    time.sleep(float(step[1]))
                else:
                    raise RoutineError("未知步骤 %r" % (step,))
            self._set(running=False, done=True, finished_at=time.time())
        except Exception as exc:      # 如实上报；不吞
            self._set(running=False, error="%s: %s" % (type(exc).__name__, exc),
                      finished_at=time.time())

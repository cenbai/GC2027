#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""赛时一键入口 POST /run 的桥级回归（FakeBridge，无硬件）。

被测链路：HTTP POST /run {"zone":1|2,"mode":"fallback"} → routine fallback(zone) 线程 →
0x1B FALLBACK_GOTO_STATION。断言（唯一赛时执行链口径）：
1) 只发 0x1B（protocol.pack_fallback_goto_station）；站点顺序 ==
   planner.mission_station_sequence(zone)（唯一来源，不是硬编码——本测试会把该函数
   替换成自定义序列再验一次）；
2) 全程不发 0x07/0x08（MOVE_TO/TURN_TO）/0x01 MOVE/0x04 TURN；
   桥不再有 0x1A（GOTO_STATION）与 0x0C（PATH_LEG）两条通路；
3) 原料整批契约（0x20 action=12，routine.py RAW_BATCH）：每批原料 = **一条**
   0x20 action=12（param=0，批次规格 = palette），其前**紧邻**一条 0x3F
   ARM_RAW_PALETTE，颜色顺序 == 该批任务码 A/C 的槽1/2/3；全程不出现 action=9
   （旧的逐件取料）与旧参数编码 param=0x颜色<<4|槽；期望序列一律由
   planner.mission_steps + task_code 派生，不硬编码；
4) mode 缺省 = fallback；传 "race" 等其它值 → 400 且**未发任何帧**（0x1A 已废弃）；
   zone 缺失/非法 → 400 且未发任何帧；已有序列在跑时再 POST /run → 409
   （rejected_by=concurrency）且未发任何帧；
5) 站点级 ARRIVED reason=2（固件如实上报"无法执行"）→ 序列如实中止，不发下一站。

运行：cd firmware/maixcam-chassis && python tests/test_run_fallback.py
"""
import json
import os
import sys
import threading
import time
import urllib.error
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from app import httpd, params, planner, protocol  # noqa: E402
from app.task_code import TaskCode  # noqa: E402

TASK_CODE = "156+123+516+231"
TASK = TaskCode.parse(TASK_CODE)     # 期望值从任务码派生（A=(1,5,6) C=(5,1,6)）

# 站内物料步骤 → 0x20 动作码。接入契约（routine.py 的 fallback 分支）：
#   RAW_BATCH      = 12 PICK_RAW_BATCH（一条指令抓完整批；批次规格 = 先发的 0x3F palette）
#   ROUGH_PLACE    =  7 CHAIN_PICK（车载槽→环；后面紧跟同站回取 ⇒ param 不收臂）
#   ROUGH_PICKBACK = 11 CHAIN_PICKBACK（环→车载槽；param 未用）
#   TEMP_PLACE     =  7 CHAIN_PICK（暂存批次之后要跨区移动 ⇒ param 置 bit7 收臂）
OP_ACTION = {"RAW_BATCH": 12, "ROUGH_PLACE": 7, "ROUGH_PICKBACK": 11, "TEMP_PLACE": 7}

FORBIDDEN_CMDS = {
    "0x07 MOVE_TO": protocol.CMD_MOVE_TO,
    "0x08 TURN_TO": protocol.CMD_TURN_TO,
    "0x01 MOVE": protocol.CMD_MOVE,
    "0x04 TURN": protocol.CMD_TURN,
}


class FakeBridge(object):
    """只实现赛时执行链用到的桥接口；记录每一帧并按脚本回 ARRIVED。

    reasons: 每个 GOTO 对应的 ARRIVED reason（缺省 0=到位；2=固件上报无法执行）。
    gate_at: 第 N 帧 send 时阻塞（模拟"序列正在执行"以测并发拒绝）。
    """

    def __init__(self, reasons=None, gate_at=None):
        self.sends = []                  # [(name, payload_bytes), ...]
        self.reasons = list(reasons or [])
        self._i = 0
        self._arrived_at = 0.0
        self._action_at = 0.0
        self.arrived = None
        self.action_result = None
        self.calibrated = True
        self.heading_deg = 0.0
        self.x = 0
        self.y = 0
        self.epoch = 0
        self.gate = threading.Event() if gate_at is not None else None
        self.gate_hit = threading.Event() if gate_at is not None else None
        self.gate_at = gate_at

    def reset(self):
        self.sends = []
        self.reasons = []
        self._i = 0
        self._arrived_at = 0.0
        self._action_at = 0.0
        self.arrived = None
        self.action_result = None
        self.heading_deg = 0.0
        self.x = 0
        self.y = 0

    # ── 桥接口（routine 路径所需）──
    def sequence_epoch(self):
        return self.epoch

    def snapshot(self):
        return {"calibrated": self.calibrated, "x": self.x, "y": self.y,
                "heading_deg": self.heading_deg,
                "serial": {"open": True}, "boot": None,
                "action_result": dict(self.action_result) if self.action_result else None}

    def last_arrived(self):
        return dict(self.arrived) if self.arrived else None

    def scan_qr(self, on_status=None, stop=None):
        """桥侧二维码相机替身：返回固定合法任务码。"""
        if on_status:
            on_status("已识别测试二维码")
        return TaskCode.parse(TASK_CODE)

    def link_open(self):
        return True

    def log(self, text):
        pass

    def count_http(self):
        pass

    def send(self, name, payload):
        payload = bytes(payload)
        self.sends.append((name, payload))
        if self.gate is not None and self.gate_at is not None \
                and len(self.sends) - 1 == self.gate_at:
            self.gate_hit.set()
            self.gate.wait(10.0)        # 等测试放行；超时则继续（避免挂死）
        cmd = payload[1]
        if cmd == protocol.CMD_MANIP_ACTION:
            # 原子动作：立即回一条成功 0x29（完整执行由固件主机回归覆盖）。
            self._action_at += 0.001
            self.action_result = {"action": int(payload[2]), "result": 0,
                                  "at": self._action_at}
        elif cmd == protocol.CMD_CALIBRATE and len(payload) >= 14:
            import struct as _struct
            self.x, self.y = _struct.unpack(">ii", payload[2:10])
            self.heading_deg = _struct.unpack(">i", payload[10:14])[0] / 100.0
            self.calibrated = True
        elif cmd == protocol.CMD_FALLBACK_GOTO_STATION:
            # 0x1B 的完成事件：立刻回一条 ARRIVED（reason 由脚本给定，缺省 0）
            reason = self.reasons[self._i] if self._i < len(self.reasons) else 0
            self._i += 1
            self._arrived_at += 0.001
            self.arrived = {"reason": reason, "x": 0, "y": 0, "yaw_deg": 0.0,
                            "at": self._arrived_at}
        return (True, True, 1)


def _post(port, path, body):
    req = urllib.request.Request("http://127.0.0.1:%d%s" % (port, path),
                                 data=json.dumps(body).encode(),
                                 headers={"Content-Type": "application/json"},
                                 method="POST")
    try:
        with urllib.request.urlopen(req, timeout=5) as resp:
            return resp.status, json.loads(resp.read())
    except urllib.error.HTTPError as exc:
        return exc.code, json.loads(exc.read())


def _get_json(port, path):
    with urllib.request.urlopen("http://127.0.0.1:%d%s" % (port, path), timeout=5) as resp:
        return json.loads(resp.read())


def _wait_routine(port, timeout_s=8.0):
    deadline = time.time() + timeout_s
    last = None
    while time.time() < deadline:
        last = _get_json(port, "/routine")["routine"]
        if not last.get("running"):
            return last
        time.sleep(0.02)
    raise AssertionError("routine 未在 %.1fs 内结束：%r" % (timeout_s, last))


def _stations(bridge):
    """只取 0x1B 站点帧（线格式 FE 1B [sid][speed_u16]）。"""
    return [p[2] for _, p in bridge.sends if p[1] == protocol.CMD_FALLBACK_GOTO_STATION]


def _cmds(bridge):
    return [p[1] for _, p in bridge.sends]


def _speeds(bridge):
    """只取 0x1B 的站点帧速度（线格式 FE 1B [sid][speed_u16]）。"""
    return [(p[3] << 8) | p[4] for _, p in bridge.sends
            if p[1] == protocol.CMD_FALLBACK_GOTO_STATION]


def _actions(bridge):
    return [(p[2], p[3]) for _, p in bridge.sends if p[1] == protocol.CMD_MANIP_ACTION]


def _raw_batches(zone, task=TASK):
    """原料批次号 = planner.mission_steps 里的 RAW_BATCH 步（任务链唯一来源）。"""
    return [int(s[1]) for s in planner.mission_steps(zone, task) if s[0] == "RAW_BATCH"]


def _want_palettes(zone, task=TASK):
    """每批 0x3F palette = 该批任务码颜色顺序（raw_picks 的槽1/2/3，即 A 批 / C 批）。"""
    return [tuple(int(p["color"]) for p in task.raw_picks(b))
            for b in _raw_batches(zone, task)]


def _want_actions(zone, task=TASK):
    """物料动作序列 = planner.mission_steps 的物料步按 OP_ACTION 契约映射。"""
    return [OP_ACTION[s[0]] for s in planner.mission_steps(zone, task) if s[0] in OP_ACTION]


def _want_params(zone, task=TASK):
    """每个物料动作的 param（层数/收臂位由 task_code 的映射派生，不是硬编码）。"""
    out = []
    for step in planner.mission_steps(zone, task):
        op = step[0]
        if op == "RAW_BATCH":
            out.append(0)                     # 整批：批次规格在 0x3F palette，param 未用
        elif op == "ROUGH_PLACE":
            # 放料后同站紧跟回取 ⇒ 不收臂（bit7=0），param = 码垛层
            out.append(int(task.rough_place(int(step[1]))["level"]))
        elif op == "ROUGH_PICKBACK":
            out.append(0)                     # action=11 的 param 未用
        elif op == "TEMP_PLACE":
            # 暂存批次之后跨区移动 ⇒ 末件动作内收臂：param = 层 | bit7
            out.append(int(task.temp_place(int(step[1]))["level"]) | 0x80)
    return out


def _check_stats(fails, tag, rt, zone, task=TASK):
    pieces = sum(len(task.raw_picks(b)) for b in _raw_batches(zone, task))
    want = {"raw_pick": pieces, "rough_place": pieces, "rough_pick": pieces,
            "temp_place": pieces, "actions": 4 * pieces}
    got = rt.get("mission_stats") or {}
    if got != want:
        fails.append("%s 物料统计 %r != %r" % (tag, got, want))


def _check_raw_batch(fails, tag, bridge, zone, task=TASK):
    """原料整批契约（0x20 action=12）：palette 紧邻其后的整批动作，颜色 == 该批任务码。

    固件侧依据：action=12 启动即读 0x3F palette（无 palette 直接拒绝启动），
    件数 = palette 条数、第 i 件 → 车载槽 i+1；param 未用。
    """
    batches = _raw_batches(zone, task)
    want_pal = _want_palettes(zone, task)
    got_pal = [tuple(p[2:]) for _, p in bridge.sends if p[1] == protocol.CMD_RAW_PALETTE]
    if got_pal != want_pal:
        fails.append("%s 原料 palette 序列 %r != 任务码各批颜色 %r（批次 %r）"
                     % (tag, got_pal, want_pal, batches))
    sends = bridge.sends
    n = 0
    for i, (_, p) in enumerate(sends):
        if p[1] != protocol.CMD_MANIP_ACTION or p[2] != 12:
            continue
        if p[3] != 0:
            fails.append("%s action=12 的 param=%d（应为 0：批次规格在 palette）"
                         % (tag, p[3]))
        prev = sends[i - 1] if i else None
        if prev is None or prev[1][1] != protocol.CMD_RAW_PALETTE:
            fails.append("%s 第%d批 action=12 的前一条不是 0x3F palette（前一条=%s）"
                         % (tag, n + 1, prev[0] if prev else "无"))
        elif n < len(want_pal) and tuple(prev[1][2:]) != want_pal[n]:
            fails.append("%s 第%d批 palette %r != 该批任务码颜色 %r"
                         % (tag, n + 1, tuple(prev[1][2:]), want_pal[n]))
        n += 1
    if n != len(batches):
        fails.append("%s 原料整批动作数 %d != 批次数 %d（批次 %r）"
                     % (tag, n, len(batches), batches))


def _check_chain(fails, tag, bridge, zone, task=TASK):
    got = _stations(bridge)
    want = list(planner.mission_station_sequence(zone))
    if got != want:
        fails.append("%s 站点序列 %r != planner.mission_station_sequence(%d)=%r"
                     % (tag, got, zone, want))
    cmds = _cmds(bridge)
    # 0x41 DISPLAY_STATE：任务码显示装置整屏状态（routine._push_display，随任务码接入新增）——
    # 白名单必须同批跟上，否则本用例会把正常帧误判成非任务帧。
    allowed = {protocol.CMD_FALLBACK_GOTO_STATION, protocol.CMD_MANIP_ACTION,
               protocol.CMD_CHAIN_MAP, protocol.CMD_RAW_PALETTE,
               protocol.CMD_CALIBRATE, protocol.CMD_DISPLAY_STATE}
    bad = [c for c in cmds if c not in allowed]
    if bad:
        fails.append("%s 出现非任务帧：%r" % (tag, bad))
    spd = _speeds(bridge)
    if any(s != int(params.DEFAULT_SPEED_MM_S) for s in spd):
        fails.append("%s 站点帧速度 %r != params.DEFAULT_SPEED_MM_S=%d"
                     % (tag, spd, int(params.DEFAULT_SPEED_MM_S)))
    hit = [(name, c) for (name, _), c in zip(bridge.sends, cmds) if c in FORBIDDEN_CMDS.values()]
    if hit:
        fails.append("%s 赛时路径发了调试/坐标命令：%r" % (tag, hit))
    # 站内物料动作：每条 0x20 一个动作；序列/参数/批次规格全部由任务链+任务码派生。
    want_actions = _want_actions(zone, task)
    got_actions = [a for a, _ in _actions(bridge)]
    if got_actions != want_actions:
        fails.append("%s 物料动作序列 %r != 由 planner.mission_steps(%d)+任务码派生的 %r"
                     % (tag, got_actions, zone, want_actions))
    # 契约锚点（防派生表与实现一起漂）：每批原料 = 一条 action=12，不是旧 3×action=9。
    if want_actions != [12, 7, 11, 7, 12, 7, 11, 7]:
        fails.append("%s 派生动作序列 %r != 接入契约 [12,7,11,7,12,7,11,7]"
                     % (tag, want_actions))
    if 9 in got_actions:
        fails.append("%s 仍出现 action=9 逐件取料（旧契约）：%r" % (tag, got_actions))
    got_params = [p for _, p in _actions(bridge)]
    want_params = _want_params(zone, task)
    if got_params != want_params:
        fails.append("%s 物料动作 param 序列 %r != 由任务码派生的 %r"
                     % (tag, got_params, want_params))
    _check_raw_batch(fails, tag, bridge, zone, task)


def main():
    fails = []
    old_bind, old_port = params.HTTP_BIND, params.HTTP_PORT
    params.HTTP_BIND, params.HTTP_PORT = "127.0.0.1", 0
    bridge = FakeBridge()
    srv = httpd.make_server(bridge, object())
    thread = threading.Thread(target=srv.serve_forever, daemon=True)
    thread.start()
    port = srv.server_address[1]

    orig_mission = planner.mission_station_sequence
    try:
        # 二维码是赛时唯一任务码来源；测试桥的 scan_qr 返回固定合法码。
        st0, js0 = _post(port, "/task_code", {"task_code": TASK_CODE})
        if st0 != 200 or not js0.get("ok"):
            fails.append("POST /task_code 失败：%s %r" % (st0, js0))
        # ── 1) 真实任务序列（zone 1/2 各跑一遍；mode 显式 fallback）──
        for zone in (1, 2):
            bridge.reset()
            st, js = _post(port, "/run", {"zone": zone, "mode": "fallback"})
            if st != 200 or not js.get("ok") or not js.get("started"):
                fails.append("zone=%d POST /run -> %s %r" % (zone, st, js))
                continue
            if js.get("mode") != "fallback":
                fails.append("zone=%d /run 响应 mode=%r（应 fallback）" % (zone, js.get("mode")))
            rt = _wait_routine(port)
            if rt.get("error") or not rt.get("done"):
                fails.append("zone=%d routine 未正常完成：%r" % (zone, rt))
            if rt.get("step") != rt.get("total"):
                fails.append("zone=%d 进度不完整：%r" % (zone, rt))
            _check_stats(fails, "zone=%d" % zone, rt, zone)
            _check_chain(fails, "zone=%d" % zone, bridge, zone)

        # ── 2) mode 缺省 = fallback（唯一剩下的模式）──
        bridge.reset()
        st, js = _post(port, "/run", {"zone": 1})
        if st != 200 or not js.get("started") or js.get("mode") != "fallback":
            fails.append("缺省 mode 的 /run 应走 fallback：%s %r" % (st, js))
        else:
            _wait_routine(port)

        # ── 3) mode=race 已废弃：400 且不发任何帧 ──
        for body in ({"zone": 1, "mode": "race"}, {"zone": 1, "mode": "full"},
                     {"zone": 1, "mode": 0}):
            bridge.reset()
            st, js = _post(port, "/run", body)
            if st != 400:
                fails.append("非 fallback 的 mode %r 应 400，实际 %s %r" % (body, st, js))
            if "已废弃" not in str(js.get("error")):
                fails.append("拒绝理由应写清 0x1A/race 已废弃：%r" % (js,))
            if bridge.sends:
                fails.append("非法 mode %r 发出了帧：%r" % (body, bridge.sends))

        # ── 4) 序列唯一来源：把 mission_station_sequence 换成自定义序列，帧必须跟着变 ──
        planner.mission_station_sequence = lambda z: [2, 3, 4, 0]
        bridge.reset()
        st, js = _post(port, "/run", {"zone": 1})
        if st != 200 or not js.get("started"):
            fails.append("自定义序列 POST /run -> %s %r" % (st, js))
        else:
            _wait_routine(port)
            if _stations(bridge) != [2, 3, 4, 0]:
                fails.append("自定义站点序列未生效（说明有硬编码）：%r" % (_stations(bridge),))
        planner.mission_station_sequence = orig_mission

        # ── 5) 参数错：400 且不发任何帧 ──
        for body in ({}, {"zone": 3}, {"zone": "x"}, {"zone": None}):
            bridge.reset()
            st, js = _post(port, "/run", body)
            if st != 400:
                fails.append("非法 body %r 应 400，实际 %s %r" % (body, st, js))
            if bridge.sends:
                fails.append("非法 body %r 发出了帧：%r" % (body, bridge.sends))

        # ── 6) 并发：序列在跑时再 POST /run / POST /goto /goto 都 409 且不发帧 ──
        gate_bridge = FakeBridge(gate_at=0)
        params.HTTP_BIND, params.HTTP_PORT = "127.0.0.1", 0
        srv2 = httpd.make_server(gate_bridge, object())
        th2 = threading.Thread(target=srv2.serve_forever, daemon=True)
        th2.start()
        port2 = srv2.server_address[1]
        try:
            st, js = _post(port2, "/run", {"zone": 1, "mode": "fallback"})
            if st != 200 or not js.get("started"):
                fails.append("并发用例启动失败：%s %r" % (st, js))
            if not gate_bridge.gate_hit.wait(5.0):
                fails.append("并发用例未到达第一帧阻塞点")
            else:
                frames_before = len(gate_bridge.sends)
                st2, js2 = _post(port2, "/run", {"zone": 1})
                if st2 != 409 or js2.get("rejected_by") != "concurrency":
                    fails.append("忙时 POST /run 应 409+concurrency，实际 %s %r" % (st2, js2))
                st3, js3 = _post(port2, "/goto", {"zone": 1, "steps": [{"turn": 90}]})
                if st3 != 409 or js3.get("rejected_by") != "concurrency":
                    fails.append("忙时 POST /goto 应 409+concurrency，实际 %s %r" % (st3, js3))
                if len(gate_bridge.sends) != frames_before:
                    fails.append("忙时被拒请求仍发出了帧：%d -> %d"
                                 % (frames_before, len(gate_bridge.sends)))
            gate_bridge.gate.set()
            rt = _wait_routine(port2)
            if rt.get("error") or not rt.get("done"):
                fails.append("并发用例 routine 未正常完成：%r" % (rt,))
            _check_stats(fails, "并发用例", rt, 1)
            _check_chain(fails, "并发用例", gate_bridge, 1)
        finally:
            gate_bridge.gate.set() if gate_bridge.gate else None
            srv2.shutdown()
            srv2.server_close()
            th2.join(timeout=2.0)

        # ── 7) 站点失败 reason=2：如实中止，不发下一站 ──
        fail_bridge = FakeBridge(reasons=[0, 2])
        srv3 = httpd.make_server(fail_bridge, object())
        th3 = threading.Thread(target=srv3.serve_forever, daemon=True)
        th3.start()
        port3 = srv3.server_address[1]
        try:
            st, js = _post(port3, "/run", {"zone": 1, "mode": "fallback"})
            if st != 200 or not js.get("started"):
                fails.append("失败用例启动失败：%s %r" % (st, js))
            rt = _wait_routine(port3)
            if not rt.get("error") or "reason=2" not in str(rt.get("error")):
                fails.append("reason=2 应如实中止并报错：%r" % (rt,))
            if rt.get("done"):
                fails.append("reason=2 后不应标记 done：%r" % (rt,))
            want = list(planner.mission_station_sequence(1))[:2]
            if _stations(fail_bridge) != want:
                fails.append("reason=2 后未及时中止：帧=%r 期望=%r"
                             % (_stations(fail_bridge), want))
            if len(_stations(fail_bridge)) != len(want):
                fails.append("失败用例仍有额外站点帧：%r" % (_stations(fail_bridge),))
        finally:
            srv3.shutdown()
            srv3.server_close()
            th3.join(timeout=2.0)
    finally:
        planner.mission_station_sequence = orig_mission
        srv.shutdown()
        srv.server_close()
        thread.join(timeout=2.0)
        params.HTTP_BIND, params.HTTP_PORT = old_bind, old_port

    if fails:
        print("FAIL test_run_fallback")
        for f in fails:
            print(" -", f)
        return 1
    print("PASS test_run_fallback")
    return 0


if __name__ == "__main__":
    sys.exit(main())

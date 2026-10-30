#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""赛时一键入口 POST /run {zone} 的桥级回归（FakeBridge，无硬件）。

被测链路：HTTP POST /run {"zone":1|2} → routine race(zone) 线程 → 0x1A GOTO_STATION。
断言（唯一赛时执行链口径，规范 §十二）：
1) 只发 0x1A（protocol.pack_goto_station）；站点顺序 == planner.mission_station_sequence(zone)
   （唯一来源，不是硬编码——本测试会把该函数替换成自定义序列再验一次）；
2) 全程不调用 planner.current_plan（monkeypatch 成 raise）、不发 0x0C/0x07/0x08/0x06/0x01/0x04；
3) zone 缺失/非法 → 400 且**未发任何帧**；已有序列在跑时再 POST /run → 409
   （rejected_by=concurrency）且未发任何帧；
4) 站点级 ARRIVED reason=2（固件如实上报"无法执行"）→ 序列如实中止，不发下一站。

运行：cd firmware/maixcam-chassis && python tests/test_race_sequence.py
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

TASK_CODE = "156+123+516+231"

FORBIDDEN_CMDS = {
    "0x0C PATH_LEG": protocol.CMD_PATH_LEG,
    "0x07 MOVE_TO": protocol.CMD_MOVE_TO,
    "0x08 TURN_TO": protocol.CMD_TURN_TO,
    "0x01 MOVE": protocol.CMD_MOVE,
    "0x04 TURN": protocol.CMD_TURN,
}


class FakeBridge(object):
    """只实现 race 执行链用到的桥接口；记录每一帧并按脚本回 ARRIVED。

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
        elif cmd == protocol.CMD_GOTO_STATION:
            # 0x1A 的完成事件：立刻回一条 ARRIVED（reason 由脚本给定，缺省 0）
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
    """只取 0x1A 站点帧（线格式 FE 1A [sid][speed_u16]）。"""
    return [p[2] for _, p in bridge.sends if p[1] == protocol.CMD_GOTO_STATION]


def _cmds(bridge):
    return [p[1] for _, p in bridge.sends]


def _speeds(bridge):
    """只取 0x1A 的腿速（线格式 FE 1A [sid][speed_u16]）。"""
    return [(p[3] << 8) | p[4] for _, p in bridge.sends
            if p[1] == protocol.CMD_GOTO_STATION]


def _actions(bridge):
    return [(p[2], p[3]) for _, p in bridge.sends if p[1] == protocol.CMD_MANIP_ACTION]


def _check_stats(fails, tag, rt):
    want = {"raw_pick": 6, "rough_place": 6, "rough_pick": 6,
            "temp_place": 6, "actions": 24}
    got = rt.get("mission_stats") or {}
    if got != want:
        fails.append("%s 物料统计 %r != %r" % (tag, got, want))


def _check_race(fails, tag, bridge, zone):
    got = _stations(bridge)
    want = list(planner.mission_station_sequence(zone))
    if got != want:
        fails.append("%s 站点序列 %r != planner.mission_station_sequence(%d)=%r"
                     % (tag, got, zone, want))
    cmds = _cmds(bridge)
    allowed = {protocol.CMD_GOTO_STATION, protocol.CMD_MANIP_ACTION,
               protocol.CMD_CHAIN_MAP, protocol.CMD_RAW_PALETTE,
               protocol.CMD_CALIBRATE}
    bad = [c for c in cmds if c not in allowed]
    if bad:
        fails.append("%s 出现非任务帧：%r" % (tag, bad))
    spd = _speeds(bridge)
    if any(s != int(planner.ROUTE_SPEED) for s in spd):
        fails.append("%s 赛时腿速 %r != planner.ROUTE_SPEED=%d"
                     % (tag, spd, int(planner.ROUTE_SPEED)))
    hit = [(name, c) for (name, _), c in zip(bridge.sends, cmds) if c in FORBIDDEN_CMDS.values()]
    if hit:
        fails.append("%s 赛时路径发了调试/坐标命令：%r" % (tag, hit))
    # 两批六件：每批原料3 + 粗加工放/回 + 暂存放；链式回取走独立 action=11。
    want_actions = [9, 9, 9, 4, 7, 11, 4, 7, 4,
                    9, 9, 9, 4, 7, 11, 4, 7, 4]
    got_actions = [a for a, _ in _actions(bridge)]
    if got_actions != want_actions:
        fails.append("%s 物料动作序列 %r != %r" % (tag, got_actions, want_actions))
    params = [p for a, p in _actions(bridge) if a == 9]
    if params != [0x11, 0x52, 0x63, 0x51, 0x12, 0x63]:
        fails.append("%s 原料颜色/槽参数 %r 不符合任务码" % (tag, params))
    palettes = [tuple(p[2:]) for _, p in bridge.sends if p[1] == protocol.CMD_RAW_PALETTE]
    if palettes != [(1, 5, 6), (5, 1, 6)]:
        fails.append("%s 原料 palette %r 不符合任务码" % (tag, palettes))


def main():
    fails = []
    old_bind, old_port = params.HTTP_BIND, params.HTTP_PORT
    params.HTTP_BIND, params.HTTP_PORT = "127.0.0.1", 0
    bridge = FakeBridge()
    srv = httpd.make_server(bridge, object())
    thread = threading.Thread(target=srv.serve_forever, daemon=True)
    thread.start()
    port = srv.server_address[1]

    # planner.current_plan 必须不被调用：赛时路径不读 /plan、不校验 plan_id
    orig_current_plan = planner.current_plan
    orig_mission = planner.mission_station_sequence

    def _forbidden_current_plan(*a, **kw):
        raise AssertionError("赛时 /run 不得调用 planner.current_plan")

    planner.current_plan = _forbidden_current_plan
    try:
        # 没有任务码必须先于任何帧被拒绝。
        bridge.reset()
        stx, jsx = _post(port, "/run", {"zone": 1})
        if stx != 400 or bridge.sends:
            fails.append("缺任务码应 400 且不发帧：%s %r sends=%r"
                         % (stx, jsx, bridge.sends))
        st0, js0 = _post(port, "/task_code", {"task_code": TASK_CODE})
        if st0 != 200 or not js0.get("ok"):
            fails.append("POST /task_code 失败：%s %r" % (st0, js0))
        # ── 1) 真实任务序列（zone 1/2 各跑一遍）──
        for zone in (1, 2):
            bridge.reset()
            st, js = _post(port, "/run", {"zone": zone, "task_code": TASK_CODE})
            if st != 200 or not js.get("ok") or not js.get("started"):
                fails.append("zone=%d POST /run -> %s %r" % (zone, st, js))
                continue
            rt = _wait_routine(port)
            if rt.get("error") or not rt.get("done"):
                fails.append("zone=%d routine 未正常完成：%r" % (zone, rt))
            if rt.get("step") != rt.get("total"):
                fails.append("zone=%d 进度不完整：%r" % (zone, rt))
            _check_stats(fails, "zone=%d" % zone, rt)
            _check_race(fails, "zone=%d" % zone, bridge, zone)

        # ── 2) 序列唯一来源：把 mission_station_sequence 换成自定义序列，帧必须跟着变 ──
        planner.mission_station_sequence = lambda z: [5, 3, 4, 0]
        bridge.reset()
        st, js = _post(port, "/run", {"zone": 1, "task_code": TASK_CODE})
        if st != 200 or not js.get("started"):
            fails.append("自定义序列 POST /run -> %s %r" % (st, js))
        else:
            _wait_routine(port)
            if _stations(bridge) != [5, 3, 4, 0]:
                fails.append("自定义站点序列未生效（说明有硬编码）：%r" % (_stations(bridge),))
        planner.mission_station_sequence = orig_mission

        # ── 3) 参数错：400 且不发任何帧 ──
        for body in ({}, {"zone": 3}, {"zone": "x"}, {"zone": None}):
            bridge.reset()
            st, js = _post(port, "/run", body)
            if st != 400:
                fails.append("非法 body %r 应 400，实际 %s %r" % (body, st, js))
            if bridge.sends:
                fails.append("非法 body %r 发出了帧：%r" % (body, bridge.sends))

        # ── 4) 并发：序列在跑时再 POST /run / POST /goto 都 409 且不发帧 ──
        gate_bridge = FakeBridge(gate_at=0)
        params.HTTP_BIND, params.HTTP_PORT = "127.0.0.1", 0
        srv2 = httpd.make_server(gate_bridge, object())
        th2 = threading.Thread(target=srv2.serve_forever, daemon=True)
        th2.start()
        port2 = srv2.server_address[1]
        try:
            st, js = _post(port2, "/run", {"zone": 1, "task_code": TASK_CODE})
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
            _check_stats(fails, "并发用例", rt)
            _check_race(fails, "并发用例", gate_bridge, 1)
        finally:
            gate_bridge.gate.set() if gate_bridge.gate else None
            srv2.shutdown()
            srv2.server_close()
            th2.join(timeout=2.0)

        # ── 5) 站点失败 reason=2：如实中止，不发下一站 ──
        fail_bridge = FakeBridge(reasons=[0, 2])
        srv3 = httpd.make_server(fail_bridge, object())
        th3 = threading.Thread(target=srv3.serve_forever, daemon=True)
        th3.start()
        port3 = srv3.server_address[1]
        try:
            st, js = _post(port3, "/run", {"zone": 1, "task_code": TASK_CODE})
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
        planner.current_plan = orig_current_plan
        planner.mission_station_sequence = orig_mission
        srv.shutdown()
        srv.server_close()
        thread.join(timeout=2.0)
        params.HTTP_BIND, params.HTTP_PORT = old_bind, old_port

    if fails:
        print("FAIL test_race_sequence")
        for f in fails:
            print(" -", f)
        return 1
    print("PASS test_race_sequence")
    return 0


if __name__ == "__main__":
    sys.exit(main())

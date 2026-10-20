# -*- coding: utf-8 -*-
"""点位序列协议（0x0C-0x0F）与桥 send_path 的本地回归（不需要硬件）。"""
import os
import struct
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from app import bridge as bridge_mod  # noqa: E402
from app import protocol  # noqa: E402
from app import sequence  # noqa: E402

FAILS = []


def check(cond, msg):
    print(("  [OK]   " if cond else "  [FAIL] ") + msg)
    if not cond:
        FAILS.append(msg)


class PathBridge(bridge_mod.Bridge):
    """只替换 send()：记录每帧 payload，按脚本返回状态。"""

    def __init__(self):
        super().__init__()
        self.calls = []
        self.reject_names = set()
        self.acked = True

    def send(self, name, payload, timeout=None, expected_sequence_epoch=None):
        self.calls.append((name, bytes(payload)))
        if name in self.reject_names:
            return True, self.acked, 0
        return True, self.acked, 1


def test_pack_layout():
    print("== 帧布局（与固件 len 口径对齐）==")
    p = protocol.pack_path_begin(3, 4)
    check(p == bytes([0xFE, 0x0C, 3, 4, 0]), "BEGIN = FE 0C ver n flags（len=5）")
    p = protocol.pack_path_point(3, 2, 1000, 2000, protocol.PATH_WP_STOP, 250)
    check(len(p) == 11, "POINT 帧长 11（含 FE/cmd）")
    ver, idx, x, y, flags, speed = struct.unpack(">BBBBhhBH", p)[2:]
    check((ver, idx, x, y, flags, speed) == (3, 2, 1000, 2000, 1, 250),
          "POINT 字段 ver/idx/x/y/flags/speed 大端正确")
    check(protocol.pack_path_commit(3) == bytes([0xFE, 0x0E, 3]), "COMMIT = FE 0E ver")
    check(protocol.pack_path_abort(3) == bytes([0xFE, 0x0F, 3]), "ABORT = FE 0F ver")


def test_send_path_sequence():
    print("== send_path：BEGIN → POINT×n → COMMIT，版本一致 ==")
    b = PathBridge()
    wps = [{"x": 2250, "y": 150, "stop": False},
           {"x": 1200, "y": 150, "stop": True, "speed": 300}]
    ok = b.send_path(wps)
    names = [n for n, _ in b.calls]
    check(ok == (True, True, 1), "整体返回 ACK=1")
    check([n.split("[")[0] for n in names] ==
          ["PATH_BEGIN", "PATH_POINT", "PATH_POINT", "PATH_COMMIT"], "帧顺序正确")
    vers = {p[2] for _, p in b.calls}
    check(len(vers) == 1, "所有帧同一版本号")
    p0 = b.calls[1][1]
    p1 = b.calls[2][1]
    check(struct.unpack(">hh", p0[4:8]) == (2250, 150), "POINT0 坐标正确")
    check(p0[8] == 0, "POINT0 = VIA（不停车）")
    check(p1[8] == protocol.PATH_WP_STOP, "POINT1 = STOP")
    check(struct.unpack(">H", p1[9:11])[0] == 300, "POINT1 限速 300")


def test_abort_on_point_reject():
    print("== POINT 被拒 → 自动发 ABORT，不提交 ==")
    b = PathBridge()
    b.reject_names = {"PATH_POINT[1]"}
    b.send_path([{"x": 0, "y": 0}, {"x": 1000, "y": 0}, {"x": 1000, "y": 1000}])
    names = [n for n, _ in b.calls]
    check("PATH_ABORT" in names, "失败后发了 ABORT")
    check(names[-1] == "PATH_ABORT", "ABORT 是最后一帧（没有 COMMIT）")
    check("PATH_COMMIT" not in names, "点被拒后不提交")


def test_empty_and_too_many():
    print("== 非法条数：桥侧先挡（与固件上限 16 一致）==")
    b = PathBridge()
    check(b.send_path([]) == (False, False, 0), "空序列不发帧，直接返回失败")
    check(b.calls == [], "空序列没有产生任何帧")
    b2 = PathBridge()
    check(b2.send_path([{"x": 0, "y": 0}] * 17) == (False, False, 0), "17 点被桥侧拒绝")
    check(b2.calls == [], "超限没有产生任何帧")


class FakeSeqBridge:
    """模拟序列所需的桥接口：命令记录 + 假 ARRIVED。"""

    def __init__(self, reason=0):
        self.calls = []
        self.logs = []
        self._arrived = None
        self._epoch = 0
        self.reason = reason
        self.status = {"x": 2250, "y": 150, "heading_deg": 180.0, "calibrated": True}

    def log(self, msg):
        self.logs.append(msg)

    def sequence_epoch(self):
        return self._epoch

    def snapshot(self):
        return dict(self.status)

    def send(self, name, payload, timeout=None, expected_sequence_epoch=None):
        p = bytes(payload)
        self.calls.append((name, p))
        if p[1] == protocol.CMD_CALIBRATE:
            x, y = struct.unpack(">ii", p[2:10])
            self.status.update(x=x, y=y, calibrated=True)
            if len(p) >= 14:
                self.status["heading_deg"] = struct.unpack(">i", p[10:14])[0] / 100.0
        elif p[1] == protocol.CMD_TURN_TO:
            time.sleep(0.01)
            tgt = struct.unpack(">i", p[2:6])[0] / 100.0
            self.status["heading_deg"] = tgt
            self._arrived = {"reason": 1, "x": self.status["x"], "y": self.status["y"],
                             "yaw_deg": tgt, "at": time.time()}
        return True, True, 1

    def send_path(self, waypoints, timeout=None):
        self.calls.append(("send_path", [dict(w) for w in waypoints]))
        time.sleep(0.02)
        last = waypoints[-1]
        self.status.update(x=last["x"], y=last["y"])
        self._arrived = {"reason": self.reason, "x": last["x"], "y": last["y"],
                         "yaw_deg": self.status["heading_deg"], "at": time.time()}
        return True, True, 1

    def last_arrived(self):
        return self._arrived

    def link_open(self):
        return True


def _plan(legs):
    return {"plan_id": "test", "feasible": True, "legs": legs}


def test_run_path_legs():
    print("== run_path：逐腿点位序列 + 到站收尾转向 ==")
    legs = [
        {"label": "二维码", "steps": [{"turn": 0}, {"move": [2050, 150]},
                                    {"move": [2250, 350]}]},
        {"label": "原料区", "steps": [{"move": [2250, 350]},
                                    {"move": [1200, 350]}, {"turn": 180}]},
    ]
    b = FakeSeqBridge()
    res = sequence.run_path(b, 1, _plan(legs))
    check(res["ok"] is True, "整体 ok")
    check(len(res["legs"]) == 2, "两条腿都执行")
    names = [n for n, _ in b.calls]
    check(names[0].startswith("CALIBRATE"), "入口先带航向重置")
    check(names.count("send_path") == 2, "每条腿一条点位序列")
    wps0 = b.calls[[i for i, (n, _) in enumerate(b.calls) if n == "send_path"][0]][1]
    check([(w["x"], w["y"]) for w in wps0] == [(2050, 150), (2250, 350)],
          "腿1点位 = plan 里的 move 点")
    check(wps0[-1]["stop"] is True and wps0[0]["stop"] is False, "腿末 STOP、中间 VIA")
    wps1 = b.calls[[i for i, (n, _) in enumerate(b.calls) if n == "send_path"][1]][1]
    check([(w["x"], w["y"]) for w in wps1] == [(1200, 350)],
          "腿2首点与当前位姿重合 → 丢弃")
    check("TURN_TO(180.00°)" in names, "到站收尾转向走 TURN_TO")
    check(res["legs"][0]["err_mm"] == 0.0, "腿末误差记录")


def test_run_path_reason2():
    print("== run_path：reason=2 立即中止并回传剩余腿 ==")
    legs = [{"label": "A", "steps": [{"move": [1000, 150]}]},
            {"label": "B", "steps": [{"move": [1000, 500]}]}]
    b = FakeSeqBridge(reason=2)
    res = sequence.run_path(b, 1, _plan(legs))
    check(res["ok"] is False, "整体失败")
    check(res["failed_leg"] == 1, "失败腿 = 1")
    check(len(res["remaining_legs"]) == 1, "回传未开始的剩余腿")


def test_run_path_link_lost():
    print("== run_path：串口断链 → 确认窗后如实中止，不死等 ==")
    class NoLinkBridge(FakeSeqBridge):
        def link_open(self):
            return False

        def send_path(self, waypoints, timeout=None):
            # 断链：帧写进去了但收不到 ARRIVED（真机行为）
            self.calls.append(("send_path", [dict(w) for w in waypoints]))
            return True, True, 1
    old = sequence.params.LINK_LOST_ABORT_S
    sequence.params.LINK_LOST_ABORT_S = 0.2
    try:
        b = NoLinkBridge()
        res = sequence.run_path(b, 1, _plan([{"label": "A",
                                              "steps": [{"move": [1000, 150]}]}]))
    finally:
        sequence.params.LINK_LOST_ABORT_S = old
    check(res["ok"] is False, "整体失败")
    check("串口断链" in (res["error"] or ""), "错误点明断链")
    check(res["failed_leg"] == 1, "失败腿可定位")


def test_planner_partial_plan():
    print("== planner：从当前站继续的剩余任务计划 ==")
    from app import planner
    dock_key = planner.START_KEY[1]
    targets = tuple(planner.TASK_SEQUENCE[1:]) + (dock_key,)
    p = planner.plan({"x": 2050, "y": 1200, "heading_deg": 90}, [], {}, 1,
                     {"completed_legs": 1}, start_key="4,2", targets=targets,
                     return_to=dock_key, origin=(2050, 1200))
    check(p["feasible"] is True, "中段计划可行")
    check(p["steps"], "有折线")
    check(p["inputs"]["route"][0] == "4,2", "从当前站节点出发")
    check(p["inputs"]["route"][-1] == dock_key, "终点回启停区节点")
    first = [s for s in p["steps"] if "move" in s][0]["move"]
    check(tuple(first) != (2050, 1200), "不再先回启停区中心")


def test_replan_at_station():
    print("== run_path：到站重规划替换剩余腿 ==")
    legs = [{"label": "A", "steps": [{"move": [1000, 150]}]},
            {"label": "B", "steps": [{"move": [1000, 500]}]}]
    seen = []

    def replan(completed):
        seen.append(completed)
        return {"feasible": True, "plan_id": "new-plan",
                "legs": [{"label": "B2", "steps": [{"move": [1200, 600]}]}]}

    b = FakeSeqBridge()
    res = sequence.run_path(b, 1, _plan(legs), replan=replan)
    check(res["ok"] is True, "整体 ok")
    check(seen == [1], "第一条腿完成后触发一次重规划")
    wps = [c[1] for c in b.calls if c[0] == "send_path"]
    check(wps[1][-1]["x"] == 1200 and wps[1][-1]["y"] == 600, "第二条腿用新计划的点位")
    check(res["replans"] and res["replans"][0]["plan_id"] == "new-plan", "记录重规划")


def test_replan_infeasible_keeps_queue():
    print("== run_path：重规划不可行 → 保留原剩余腿，不中断 ==")
    legs = [{"label": "A", "steps": [{"move": [1000, 150]}]},
            {"label": "B", "steps": [{"move": [1000, 500]}]}]
    b = FakeSeqBridge()
    res = sequence.run_path(b, 1, _plan(legs),
                            replan=lambda completed: {"feasible": False,
                                                      "reason": "NO_PATH"})
    check(res["ok"] is True, "整体仍完成")
    wps = [c[1] for c in b.calls if c[0] == "send_path"]
    check(wps[1][-1]["x"] == 1000 and wps[1][-1]["y"] == 500, "沿用原计划的点位")


def test_run_path_bad_plan():
    print("== run_path：缺 legs → SeqError，不发命令 ==")
    b = FakeSeqBridge()
    try:
        sequence.run_path(b, 1, {"plan_id": "x"})
        check(False, "应抛 SeqError")
    except sequence.SeqError:
        check(True, "抛 SeqError")
    check(b.calls == [], "没有下发任何命令")


def test_run_path_reset_false():
    print("== run_path：reset=False 不重置，只检查已标定 ==")
    legs = [{"label": "A", "steps": [{"move": [1000, 150]}]}]
    b = FakeSeqBridge()
    res = sequence.run_path(b, 1, _plan(legs), reset=False)
    check(res["ok"] is True, "整体 ok")
    names = [n for n, _ in b.calls]
    check(not any(n.startswith("CALIBRATE") for n in names), "没有 CALIBRATE")
    check(names.count("send_path") == 1, "仍下发点位序列")


if __name__ == "__main__":
    test_pack_layout()
    test_send_path_sequence()
    test_abort_on_point_reject()
    test_empty_and_too_many()
    test_run_path_legs()
    test_run_path_reason2()
    test_run_path_bad_plan()
    test_run_path_reset_false()
    test_replan_at_station()
    test_replan_infeasible_keeps_queue()
    test_planner_partial_plan()
    test_run_path_link_lost()
    print("")
    if FAILS:
        print("FAIL: %d 项" % len(FAILS))
        for m in FAILS:
            print("  -", m)
    else:
        print("PASS")
    sys.exit(1 if FAILS else 0)
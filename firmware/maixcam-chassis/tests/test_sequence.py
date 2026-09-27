# -*- coding: utf-8 -*-
"""标定序列（POST /run -> app/sequence.py）的本地回归测试 —— 不需要硬件。

用假桥校验：入口先重置(带航向 0x06)、steps 原样按序下发、每步等到位、
reason=2 立即中止、参数错误报 SeqError。

注意：bridge.send(name, payload) 收到的是 pack_* 的【裸 payload】，帧头（0xAA len）
由 send 内部 protocol.wrap() 添加，所以 payload[0]=0xFE、payload[1]=命令码。
"""
import os
import struct
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from app import protocol  # noqa: E402
from app import sequence  # noqa: E402

FAILS = []


def check(cond, msg):
    print(("  [OK]   " if cond else "  [FAIL] ") + msg)
    if not cond:
        FAILS.append(msg)


class FakeBridge:
    """按真实 payload 格式解码命令，模拟到位事件与状态回读。"""

    def __init__(self):
        self.calls = []
        self.status = {"x": 0, "y": 0, "heading_deg": 0.0, "calibrated": False}
        self.arrived = None
        self.turn_reason = 1

    def send(self, name, payload):
        p = bytes(payload)
        self.calls.append((name, p))
        assert p[0] == protocol.STREAM, "payload 应以 0xFE 开头"
        cmd = p[1]
        if cmd == protocol.CMD_CALIBRATE:
            x, y = struct.unpack(">ii", p[2:10])
            self.status.update(x=x, y=y, calibrated=True)
            if len(p) >= 14:
                self.status["heading_deg"] = struct.unpack(">i", p[10:14])[0] / 100.0
            return True, True, 1
        if cmd == protocol.CMD_TURN_TO:
            tgt = struct.unpack(">i", p[2:6])[0] / 100.0
            self.status["heading_deg"] = tgt
            self._emit(self.turn_reason, tgt)
            return True, True, 1
        if cmd == protocol.CMD_MOVE_TO:
            tx, ty = struct.unpack(">ii", p[2:10])
            self.status.update(x=tx, y=ty)
            self._emit(0, self.status["heading_deg"])
            return True, True, 1
        return True, True, 1

    def _emit(self, reason, yaw):
        self.arrived = {"reason": reason, "x": self.status["x"], "y": self.status["y"],
                        "yaw_deg": yaw, "at": time.time() + 0.001}

    def snapshot(self):
        d = dict(self.status)
        d.setdefault("moving", False)
        return d

    def last_arrived(self):
        return self.arrived


def main():
    print("== 1) 正常序列（入口重置 + 转 + 移动 + 转）==")
    b = FakeBridge()
    r = sequence.run_sequence(b, 1, [{"turn": 90}, {"move": [2250, 550]}, {"turn": 180}])
    check(r["ok"] is True, "整体 ok=True")
    check(len(r["steps"]) == 3, "3 步都有记录")
    first = b.calls[0][1]
    check(first[0] == protocol.STREAM and first[1] == protocol.CMD_CALIBRATE and len(first) == 14,
          "第 1 条就是【带航向】的 0x06 重置（payload 14 字节）")
    x, y = struct.unpack(">ii", first[2:10])
    hc = struct.unpack(">i", first[10:14])[0]
    check((x, y, hc) == (2250, 150, 18000), "重置坐标=启停区1、航向=180.00度")
    check([c[0].split("(")[0] for c in b.calls[1:]] == ["TURN_TO", "MOVE_TO", "TURN_TO"],
          "后续按序原样下发 turn/move/turn（无插入动作）")
    check(r["reset"]["heading_err_deg"] == 0.0, "重置回读校验通过")
    check(r["steps"][0]["err_deg"] == 0.0 and r["steps"][1]["err_mm"] == 0.0,
          "每步偏差记录正确")

    print("== 2) 启停区 2 -> 重置坐标不同 ==")
    b = FakeBridge()
    r = sequence.run_sequence(b, 2, [{"turn": 90}])
    xy = struct.unpack(">ii", b.calls[0][1][2:10])
    check(xy == (2250, 2250), "zone=2 -> (2250,2250)")

    print("== 3) 某步 reason=2（看门狗）-> 立即中止，不跑剩下的 ==")
    b = FakeBridge()
    b.turn_reason = 2
    r = sequence.run_sequence(b, 1, [{"turn": 90}, {"move": [2250, 550]}])
    check(r["ok"] is False, "整体 ok=False")
    check(r["failed_step"] == 1, "失败步=1")
    check(len(b.calls) == 2, "只发了 重置+第1步（共2条），第2步未下发")
    check("看门狗" in (r["error"] or ""), "错误信息说明看门狗超时")

    print("== 4) 参数错误 ==")
    for zone, steps, desc in ((9, [{"turn": 90}], "未知启停区"),
                              (1, [], "空 steps"),
                              (1, "x", "steps 非数组")):
        try:
            sequence.run_sequence(FakeBridge(), zone, steps)
            check(False, desc + " 应抛 SeqError")
        except sequence.SeqError:
            check(True, desc + " -> SeqError")

    print("== 5) heading_deg 可显式覆盖 ==")
    b = FakeBridge()
    sequence.run_sequence(b, 1, [{"turn": 180}], heading_deg=90)
    hc = struct.unpack(">i", b.calls[0][1][10:14])[0]
    check(hc == 9000, "重置航向下发 90 度（非默认 180）")

    print("")
    print("== 结果 ==")
    if FAILS:
        print("FAIL: %d 项 -> %s" % (len(FAILS), FAILS))
        return 1
    print("PASS: 标定序列行为符合预期")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

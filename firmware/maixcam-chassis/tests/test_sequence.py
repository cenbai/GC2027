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

from app import params  # noqa: E402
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
        # 故障注入：这些命令名在**第一次**下发时返回"无应答"，之后正常。
        # 模拟 2026-10-07 实机事故（桥主机单核被 UI 打满 → ACK 帧来不及收）。
        self.lose_ack_once = set()
        self._lost = set()
        self.logs = []

    def log(self, msg):
        self.logs.append(msg)

    def send(self, name, payload):
        """⚠ 忠实模拟真机：**"没收到 ACK" 不影响命令被执行**。

        2026-10-07 实机事故的关键就是这一点——ACK 帧（4B）在桥侧丢了/晚了，
        但 ESP32 早已受理并执行，随后照常发 ARRIVED（实测 1.7s 后到位）。
        所以这里先按命令语义更新状态并 _emit，再决定 ACK 返回值是否丢失。
        """
        p = bytes(payload)
        self.calls.append((name, p))
        assert p[0] == protocol.STREAM, "payload 应以 0xFE 开头"
        cmd = p[1]

        # 1) 命令照常执行（真机行为）
        if cmd == protocol.CMD_CALIBRATE:
            x, y = struct.unpack(">ii", p[2:10])
            self.status.update(x=x, y=y, calibrated=True)
            if len(p) >= 14:
                self.status["heading_deg"] = struct.unpack(">i", p[10:14])[0] / 100.0
        elif cmd == protocol.CMD_TURN_TO:
            tgt = struct.unpack(">i", p[2:6])[0] / 100.0
            self.status["heading_deg"] = tgt
            self._emit(self.turn_reason, tgt)
        elif cmd == protocol.CMD_MOVE_TO:
            tx, ty = struct.unpack(">ii", p[2:10])
            self.status.update(x=tx, y=ty)
            self._emit(0, self.status["heading_deg"])

        # 2) ACK 回执可能丢失（第 N 次下发该命令时丢一次），但命令**已经执行了**
        base = name.split("(")[0]
        if base in self.lose_ack_once and base not in self._lost:
            self._lost.add(base)
            return True, False, None        # 写成功、无 ACK（ACK 超时）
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
    check("安全停车" in (r["error"] or ""), "错误信息说明真实安全停车")
    check(len(r["remaining_steps"]) == 2, "失败步与剩余步回传，不默默丢弃")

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

    print("== 6) ACK 超时（2026-10-07 实机事故）不得中止整条序列 ==")
    # 故障注入：第 1 步 TURN_TO 的 ACK 丢失，但真机**照常执行并发 ARRIVED**。
    # 原实现：_send 抛 SeqError ⇒ 整条计划作废（实机第 20 步 TURN_TO 报无应答，
    # 1.7s 后车其实转向到位，序列却已中止、车停在 (1198,2052)）。
    # 现实现：ACK 超时不再致命，改以 ARRIVED（权威完成信号）为准。
    b = FakeBridge()
    b.lose_ack_once = {"TURN_TO"}
    r = sequence.run_sequence(b, 1, [{"turn": 90}, {"move": [2250, 550]}, {"turn": 180}])
    check(r["ok"] is True, "丢 ACK 后整条序列仍然跑完（ok=True）")
    check(len(r["steps"]) == 3, "后续步照常下发（3 步全有记录）")
    check(r["failed_step"] is None, "没有失败步")
    check(b.status["heading_deg"] == 180.0, "车实际走到了最后一步目标（未被中止）")
    # 默认 CMD_ACK_RETRY=0 ⇒ 不重发（重发会往单槽 pending_cmd 塞重复命令，
    # 导致原命令完成后再发一个 ARRIVED，被下一步误当成自己的到位）。共 2 次 TURN_TO。
    n_turn = len([c for c in b.calls if c[0].startswith("TURN_TO")])
    check(params.CMD_ACK_RETRY == 0, "默认不重发（避免 pending_cmd 重复 → ARRIVED 错位）")
    check(n_turn == 2, "TURN_TO 只下发 2 次（90 与 180，未重复下发）")
    check(r["steps"][0].get("ack_lost") is True,
          "丢 ACK 的那步标记 ack_lost（如实记录，不假装有 ACK）")
    check(r["steps"][0]["err_deg"] == 0.0, "该步仍按实际到位判定（err_deg=0）")

    # 入口重置的 ACK 丢失：同样不许中止（若 CALIBRATE 的 ACK 丢了，读回校验仍能确认）
    b3 = FakeBridge()
    b3.lose_ack_once = {"CALIBRATE"}
    r3 = sequence.run_sequence(b3, 1, [{"turn": 90}])
    check(r3["ok"] is True, "入口重置的 ACK 丢失也不中止（靠航向回读确认）")

    print("== 7) 第 1 步就失败时 failed_step 必须能定位（原为 None）==")
    # 串口未连接：_send 直接抛 SeqError，此时 res["steps"] 还是空的。
    # 原实现条件 "failed_step is None and res[steps]" 不成立 ⇒ failed_step=None，
    # 现场只能靠 cmds.last 猜是哪一步（2026-10-07 复盘时踩到）。
    class DeadSerial(FakeBridge):
        """入口 CALIBRATE 正常，之后所有命令都"字节没进串口"。

        这样失败点落在**第 1 步**（turn），且此时 res["steps"] 仍为空
        —— 正是原实现漏掉的那一种（旧条件要求 steps 非空）。
        """
        def send(self, name, payload):
            if name.startswith("CALIBRATE"):
                return FakeBridge.send(self, name, payload)
            self.calls.append((name, bytes(payload)))
            return False, False, None      # written=False：字节没进串口

    b4 = DeadSerial()
    r4 = sequence.run_sequence(b4, 1, [{"turn": 90}, {"move": [2250, 550]}])
    check(r4["ok"] is False, "串口未连接 -> 整体失败")
    check(r4["failed_step"] == 1, "failed_step=1（不再留 None，可定位到第 1 步）")
    check("未连接" in (r4["error"] or ""), "错误信息点明串口未连接")
    # calls 含入口 CALIBRATE，故为 2：CALIBRATE + 第 1 步 TURN_TO（第 2 步未下发）
    check([c[0].split("(")[0] for c in b4.calls] == ["CALIBRATE", "TURN_TO"],
          "只下发到第 1 步（后续 MOVE_TO 未下发）")

    print("")
    print("== 结果 ==")
    if FAILS:
        print("FAIL: %d 项 -> %s" % (len(FAILS), FAILS))
        return 1
    print("PASS: 标定序列行为符合预期")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

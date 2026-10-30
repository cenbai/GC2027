#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""任务码与全流程步骤（桥侧纯逻辑）。"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from app import planner, protocol
from app.task_code import TaskCode, TaskCodeError

FAILS = []


def check(cond, msg):
    if not cond:
        FAILS.append(msg)


def expect_error(text):
    try:
        TaskCode.parse(text)
    except TaskCodeError:
        return
    FAILS.append("非法任务码未拒绝：%r" % text)


def main():
    t = TaskCode.parse("156+123+516+231")
    check(t.colors == ((1, 5, 6), (5, 1, 6)), "A/C 颜色解析错误")
    check(t.rings == ((1, 2, 3), (2, 3, 1)), "B/D 环号解析错误")
    check(t.raw_picks(0) == [{"slot": 1, "color": 1},
                             {"slot": 2, "color": 5},
                             {"slot": 3, "color": 6}], "第一批原料顺序错误")
    check(t.rough_place(0) == {"ring_order": (1, 2, 3),
                               "ring_for_slot": (1, 2, 3), "level": 0},
          "第一批粗加工映射错误")
    check(t.rough_pick(0) == [{"ring": 1, "slot": 1}, {"ring": 2, "slot": 2},
                              {"ring": 3, "slot": 3}], "第一批回取顺序错误")
    check(t.temp_place(0)["ring_order"] == (1, 2, 3), "第一批暂存环序错误")
    # 第二批颜色 5/1/6 分别叠到第一批 5/1/6 所在的 2/1/3 号环。
    check(t.temp_place(1)["ring_order"] == (2, 1, 3), "第二批同色码垛环序错误")
    check(t.temp_place(1)["level"] == 1, "第二批码垛层数错误")

    for bad in ("156+123+516", "156+123+516+231+0", "157+123+516+231",
                "155+123+516+231", "156+122+516+231", "156+123+512+231",
                "156+123+516+111"):
        expect_error(bad)

    prefix = planner.mission_prefix_steps(1)
    check(prefix == [("GOTO", planner.STATION_QR), ("TASK_CODE",)],
          "二维码前缀错误：%r" % (prefix,))
    steps = planner.mission_steps(1, t)
    ops = [s[0] for s in steps]
    want = ["GOTO", "TASK_CODE", "GOTO", "RAW_BATCH", "GOTO",
            "ROUGH_PLACE", "ROUGH_PICKBACK", "GOTO", "TEMP_PLACE",
            "GOTO", "RAW_BATCH", "GOTO", "ROUGH_PLACE", "ROUGH_PICKBACK",
            "GOTO", "TEMP_PLACE", "GOTO"]
    check(ops == want, "完整任务步骤顺序错误：%r" % ops)
    check(steps[0] == ("GOTO", planner.STATION_QR), "首站不是二维码")
    check(steps[-1] == ("GOTO", planner.STATION_ID_OF_NODE["4,0"]),
          "末站不是出发启停区")

    cm = protocol.pack_chain_map([3, 1, 2], [2, 3, 1])
    check(cm[1] == protocol.CMD_CHAIN_MAP and len(cm) == 8,
          "6B CHAIN_MAP 包长度/命令错误")
    check(protocol.pack_manip_action(9, (6 << 4) | 3)[2:] == bytes([9, 0x63]),
          "原料颜色/槽位参数打包错误")
    check(protocol.pack_manip_action(9, 0x80 | (6 << 4) | 3)[2:] == bytes([9, 0xE3]),
          "批次末件收臂 bit7 打包错误")

    if FAILS:
        print("FAIL test_mission_plan")
        for f in FAILS:
            print(" -", f)
        return 1
    print("PASS test_mission_plan")
    return 0


if __name__ == "__main__":
    sys.exit(main())

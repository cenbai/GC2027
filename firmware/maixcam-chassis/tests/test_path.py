# -*- coding: utf-8 -*-
"""点位序列协议（0x0C-0x0F）与桥 send_path 的本地回归（不需要硬件）。"""
import os
import struct
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from app import bridge as bridge_mod  # noqa: E402
from app import protocol  # noqa: E402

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


if __name__ == "__main__":
    test_pack_layout()
    test_send_path_sequence()
    test_abort_on_point_reject()
    test_empty_and_too_many()
    print("")
    if FAILS:
        print("FAIL: %d 项" % len(FAILS))
        for m in FAILS:
            print("  -", m)
    else:
        print("PASS")
    sys.exit(1 if FAILS else 0)
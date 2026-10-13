# -*- coding: utf-8 -*-
"""三槽->三环连续放置的协议与桥快照回归（无硬件）。

覆盖：0x33 映射打包校验、0x32 进度帧切帧/解析、Bridge 快照与复位清理，
以及"ACK丢失时旧批证据保留、新批首个事件才清零"的时序。

Run: cd firmware/maixcam-chassis && python tests/test_onboard_batch.py
"""
import os, struct, sys, types
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
try:
    import serial  # noqa
except ImportError:
    m = types.ModuleType("serial"); m.Serial = object; m.SerialException = Exception
    sys.modules["serial"] = m
from app import protocol    # noqa: E402
from app.bridge import Bridge  # noqa: E402

FAILS = []
def check(name, cond, detail=""):
    if not cond:
        FAILS.append(name)
    print(("  PASS  " if cond else "  FAIL  ") + name + ("" if cond else "   " + str(detail)))

def progress(slot, ring):
    return protocol.wrap(bytes([0xFE, protocol.RPT_BATCH_PROGRESS, slot, ring] + [0] * 9))

# 1) 映射打包：必须是1/2/3的排列，长度固定三槽。
ok = protocol.pack_onboard_batch([1, 2, 3])
check("pack: 3 slots in fixed order", ok == bytes([protocol.STREAM, 0x33, 1, 2, 3]), ok)
for bad, why in (([1, 2], "长度2"), ([1, 2, 2], "重复环号"), ([0, 2, 3], "环号0"),
                 ([1, 2, 4], "环号4"), (["1", 2, 3], "字符串环号"), (None, "非序列")):
    try:
        protocol.pack_onboard_batch(bad)
        check("pack: reject %s" % why, False, bad)
    except ValueError:
        check("pack: reject %s" % why, True)

# 2) 进度帧能在日志噪声中被切出并解析。
stream = b"[P] step 3/18" + progress(1, 3) + b"[M] tick" + progress(2, 1)
frames, rest, junk = protocol.split_reports_ex(stream)
check("framing: 2 progress frames", len(frames) == 2, len(frames))
check("framing: cmd 0x32", [f[3] for f in frames] == [0x32, 0x32])
r = protocol.parse_report(frames[0])
check("parse: slot/ring", (r["kind"], r["slot"], r["ring"]) == ("batch_progress", 1, 3), r)
check("junk keeps log text", b"[M] tick" in junk)

# 3) 桥快照累积进度；复位清空（旧进度不能当新结果）。
b = Bridge()
b._on_report(progress(1, 3))
b._on_report(progress(2, 1))
snap = b.snapshot()
check("snapshot: two progress events", len(snap["batch_progress"]) == 2, snap["batch_progress"])
check("snapshot: payload", (snap["batch_progress"][0]["slot"], snap["batch_progress"][1]["ring"]) == (1, 1))
check("snapshot: age_s present", isinstance(snap["batch_progress"][0].get("at"), float))
b._on_report(protocol.wrap(struct.pack(">BBBi", 0xFE, protocol.RPT_BOOT, 0, 9)))
check("BOOT clears progress", b.snapshot()["batch_progress"] == [])

# 4) ACK丢失时序：写了0x33但未确认时必须保留旧证据，直到新批首个事件到达。
b = Bridge()
b._on_report(progress(1, 3))
b._on_report(progress(2, 1))
b._batch_pending = True           # 模拟"已写0x33、ACK未回"
check("pending: old evidence kept", len(b.snapshot()["batch_progress"]) == 2)
b._on_report(progress(1, 2))      # 新批第一个事件
snap = b.snapshot()
check("pending: first new event resets old", len(snap["batch_progress"]) == 1, snap["batch_progress"])
check("pending: new payload only", (snap["batch_progress"][0]["slot"], snap["batch_progress"][0]["ring"]) == (1, 2))
check("pending: flag cleared", b._batch_pending is False)

print("")
print("failed: %s" % (", ".join(FAILS) if FAILS else "none"))
sys.exit(1 if FAILS else 0)

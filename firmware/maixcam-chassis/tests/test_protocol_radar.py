# -*- coding: utf-8 -*-
"""Radar obstacle frames (0x2C/0x2D) regression test - no hardware needed.

Covers: split_reports_ex finds the frames among text junk, parse_report field
decoding (signed i16 + cm->mm), and Bridge._on_report -> snapshot() end to end
(including the BOOT frame clearing stale radar results).

Run: cd firmware/maixcam-chassis && python tests/test_protocol_radar.py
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

def obst(idx, x, y, wcm, hcm, n, dist, last=False, conf=True):
    fl = (1 if last else 0) | (2 if conf else 0)
    return protocol.wrap(struct.pack(">BBBhhBBBHB", 0xFE, protocol.RPT_OBST, idx, x, y, wcm, hcm, n, dist, fl))

def radar(rx, ry, blind_mm, pts, rej, ncls, cal=True, last=True):
    fl = (1 if cal else 0) | (2 if last else 0)
    return protocol.wrap(struct.pack(">BBhhBHHBB", 0xFE, protocol.RPT_RADAR,
                                     rx, ry, blind_mm // 10, pts, rej, ncls, fl))

def status(x, y, yaw, moving=False, cal=True):
    fl = (1 if moving else 0) | (2 if cal else 0)
    return protocol.wrap(struct.pack(">BBiihB", 0xFE, protocol.RPT_STATUS, x, y, yaw, fl))

# 按固件真实顺序：先障碍帧（idx 0 起），再统计帧收尾
stream = (b"[RO] pts=992 rej=41" + obst(0, 1849, 1845, 9, 9, 17, 407)
          + b"[M] tick" + obst(1, -30, 120, 255, 12, 8, 900, conf=False)
          + radar(2075, 2175, 450, 310, 308, 1))
frames, rest, junk = protocol.split_reports_ex(stream)
check("framing: 3 frames out of junk", len(frames) == 3, len(frames))
check("framing: cmd order", [f[3] for f in frames] == [0x2C, 0x2C, 0x2D])
check("framing: junk keeps log text", b"[M] tick" in junk)

r = protocol.parse_report(frames[0])
check("obst: field coords", (r["x"], r["y"]) == (1849, 1845), (r["x"], r["y"]))
check("obst: size cm->mm", (r["w"], r["h"]) == (90, 90), (r["w"], r["h"]))
check("obst: n/dist/confirmed", (r["n"], r["dist"], r["confirmed"]) == (17, 407, True))
r2 = protocol.parse_report(frames[1])
check("obst: negative x + capped w", (r2["x"], r2["w"], r2["confirmed"]) == (-30, 2550, False))

s = protocol.parse_report(frames[2])
check("stat: radar pose + blind radius", (s["radar_x"], s["radar_y"], s["blind_mm"]) == (2075, 2175, 450))
check("stat: cloud counters + kept derived", (s["points"], s["rejected"], s["kept"], s["clusters"]) == (310, 308, 2, 1))
check("stat: calibrated flag", s["calibrated"] is True)

b = Bridge()
for f in frames:
    b._on_report(f)
b._on_report(status(2250, 2250, 17999))
snap = b.snapshot()
rad = snap.get("radar")
check("snapshot: radar present", isinstance(rad, dict))
check("snapshot: 2 obstacles", rad and len(rad["obstacles"]) == 2, rad and len(rad["obstacles"]))
check("snapshot: obstacle payload", rad and rad["obstacles"][0]["x"] == 1849 and rad["obstacles"][0]["dist"] == 407)
check("snapshot: stat payload", rad and rad["stat"]["rejected"] == 308 and rad["stat"]["radar_x"] == 2075)
check("snapshot: age_s present", rad and isinstance(rad.get("age_s"), float))
b._on_report(radar(2075, 2175, 450, 310, 308, 0))
check("empty batch clears list", b.snapshot()["radar"]["obstacles"] == [])
b._on_report(protocol.wrap(struct.pack(">BBBi", 0xFE, protocol.RPT_BOOT, 0, 7)))
check("BOOT clears radar", b.snapshot()["radar"] is None)

print("")
print("failed: %s" % (", ".join(FAILS) if FAILS else "none"))
sys.exit(1 if FAILS else 0)
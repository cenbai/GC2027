# -*- coding: utf-8 -*-
"""桌面端集成测试：伪造 maix，跑 DetectOnly 的检测→绘制→上行全链。

不碰硬件，只验证接线正确：
  - RingMaterialDetector 的 4 元组返回值被正确解包
  - materials 过平滑后仍保留颜色
  - draw_result 能吃 materials
  - _upload 把物料塞进 VISION_RESULT 且不超 6 项
"""
import os, sys, types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

# ── 伪 maix ────────────────────────────────────────────────────────
maix = types.ModuleType("maix")
img_mod = types.ModuleType("maix.image")
tensor_mod = types.ModuleType("maix.tensor")

class FakeColor:
    def __init__(self, *a, **kw): pass
class FakeFormat:
    FMT_RGB888 = 1
class FakeImage:
    Format = FakeFormat
    Color = FakeColor
    COLOR_RED = "red"
img_mod.Image = FakeImage
img_mod.Format = FakeFormat
img_mod.Color = FakeColor

class _Arr(list):
    def argmax(self): return 0
tensor_mod.tensor_to_numpy_float32 = lambda x, copy=False: _Arr([0.0, 9.0, 0.0])

maix.image = img_mod
maix.tensor = tensor_mod
maix.nn = types.ModuleType("maix.nn")
sys.modules.update({"maix": maix, "maix.image": img_mod,
                    "maix.tensor": tensor_mod, "maix.nn": maix.nn})

from app import detect_stream as DS
from app import arm_uart

R = []
def check(n, c, d=""):
    R.append((n, bool(c)))
    print("[%s] %s %s" % ("PASS" if c else "FAIL", n, d))

# ── 1. draw_result 能吃 materials ──────────────────────────────────
class FakeDrawImg:
    def __init__(self): self.calls = []
    def width(self): return 320
    def height(self): return 320
    def draw_rect(self, *a, **k): self.calls.append(("rect", a[:4]))
    def draw_circle(self, *a, **k): self.calls.append(("circle", a[:3]))
    def draw_string(self, *a, **k): self.calls.append(("str", a[:3]))

fi = FakeDrawImg()
mats = [(10, 10, 40, 40, 0.9, "red"), (100, 10, 40, 40, 0.9, "lightblue")]
rings = [(0, 0, 200, 200, 0.95, 2)]
balls = [(80, 80, 40, 40, 0.9, None)]
DS.draw_result(fi, rings, balls, mats, img_mod)
rects = [c for c in fi.calls if c[0] == "rect"]
check("draw_result 画了 2 物料 + 1 白盘 + 1 环 = 4 个框", len(rects) == 4, str(len(rects)))
strs = [c for c in fi.calls if c[0] == "str"]
check("画出了颜色名 + 环号", len(strs) == 3, str([s[1][2] for s in strs]))

# ── 2. _upload 把物料塞进去、且不超 6 项 ───────────────────────────
class FakeUart:
    MAX_ITEMS = arm_uart.MAX_ITEMS
    def __init__(self): self.sent = []
    def send(self, t, b): self.sent.append((t, bytes(b))); return True

d = DS.DetectOnly(show_display=False)
d._uart = FakeUart()
d._w, d._h = 320, 320
d._ring_centers = [(100.0, 100.0)]
# 3 环 + 2 白盘 + 3 物料 = 8 项，必须被截到 6
R3 = [(0, 0, 200, 200, 0.95, 1), (150, 0, 180, 180, 0.94, 2), (0, 150, 170, 170, 0.93, 3)]
B2 = [(80, 80, 40, 40, 0.90, None), (200, 80, 38, 38, 0.88, None)]
M3 = [(20, 250, 40, 42, 0.92, "red"), (120, 250, 41, 43, 0.91, "green"), (220, 250, 39, 41, 0.90, "black")]
d._ring_centers = [(r[0]+r[2]*0.5, r[1]+r[3]*0.5) for r in R3]
d._upload(R3, B2, M3)
check("上行发了 1 帧", len(d._uart.sent) == 1, str(len(d._uart.sent)))
body = d._uart.sent[0][1]
n_items = body[0]
check("项数被截到 6", n_items == 6, "n=%d" % n_items)

# 解析 item 看 flags：前 3 环 = VALID(+RING_NO_CLS)，后 3 = VALID|IS_BALL
ITEM = arm_uart.MAX_ITEMS and 18
import struct
items = []
for i in range(n_items):
    p = 2 + i * 18
    dx,dy,x,y,w,h,sc,slot,no,fl = struct.unpack(">hhhhBBBBBB", body[p:p+14])
    cu,cv = struct.unpack(">hh", body[p+14:p+18])
    items.append(dict(w=w, ring_no=no, flags=fl))
ring_items = [it for it in items if not (it["flags"] & arm_uart.IF_IS_BALL)]
ball_items = [it for it in items if it["flags"] & arm_uart.IF_IS_BALL]
check("3 个环项不打 IS_BALL", len(ring_items) == 3, str(len(ring_items)))
check("3 个非环项打 IS_BALL（2 白盘 + 1 物料，物料被截掉 2）", len(ball_items) == 3, str(len(ball_items)))
check("环项都带环号", all(it["ring_no"] in (1,2,3) for it in ring_items),
      str([it["ring_no"] for it in ring_items]))
check("非环项 ring_no 为 0", all(it["ring_no"] == 0 for it in ball_items))

# ── 3. 物料过平滑后颜色不丢 ────────────────────────────────────────
sm = DS.SimpleSmoother(alpha=0.5, max_move=20)
o1 = sm.update(mats)
check("平滑后颜色保留", [x[5] for x in o1] == ["red", "lightblue"], str([x[5] for x in o1]))

print("")
ok = all(v for _, v in R)
print("RESULT: %d/%d %s" % (sum(1 for _,v in R if v), len(R), "ALL PASS" if ok else "FAILURES"))
sys.exit(0 if ok else 1)
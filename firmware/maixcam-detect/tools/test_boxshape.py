# -*- coding: utf-8 -*-
"""框形契约回归：禁止强制正方化 / 长宽比必须保真 / 尺寸 u16 原样上报（不压缩）。

锁死的三条契约（都是实机危害换来的）：
  1. 检测器不得改写长宽比（曾经的 h=min(h,w) 把 89.4% 的碎片垃圾框洗成「合格环」，
     并废掉了 ESP32 唯一的截断防线 ARM_VIS_BOX_ASPECT_MAX=1.15）。
  2. 框必须裁到画面可见范围，框心必然落在画面内（ESP32 对 cu/cv 无边界检查）。
  3. w/h 用 u16 原样上报：超 255 的框不得压缩，中心与尺寸必须自洽。
"""
import os, sys, types, struct

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

m = types.ModuleType("maix"); t = types.ModuleType("maix.tensor")
class _Arr(list):
    def argmax(self): return 0
t.tensor_to_numpy_float32 = lambda x, copy=False: _Arr([0.1, 9.0, 0.2])
m.tensor = t
sys.modules.update({"maix": m, "maix.tensor": t})

from app.ring_detector_v4 import RingDigitDetector
from app.ring_detector_v5 import RingMaterialDetector
from app import arm_uart

R = []
def check(n, c, d=""):
    R.append((n, bool(c))); print("[%s] %s %s" % ("PASS" if c else "FAIL", n, d))

class Obj:
    def __init__(self, cid, x, y, w, h, s=0.9):
        self.class_id, self.x, self.y, self.w, self.h, self.score = cid, x, y, w, h, s
class FakeYolo:
    labels = ["ring", "ball", "num"]
    def __init__(self, objs): self.objs = objs
    def detect(self, img, conf_th=None, iou_th=None): return self.objs
class FakeImg:
    def width(self): return 320
    def height(self): return 320
    def crop(self, x, y, w, h): return ("crop", x, y, w, h)

def run_v4(objs):
    d = RingDigitDetector()
    d._det = FakeYolo(objs)
    d._cls = None; d._digit_labels = ["1", "2", "3"]
    d._read_digit = lambda crop: (1, 1.0)
    rings, balls, _ = d.detect(FakeImg())
    return rings, balls

class FakeV5Yolo:
    labels = ["ring", "ball", "material"]
    def __init__(self, objs): self.objs = objs
    def detect(self, img, conf_th=None, iou_th=None): return self.objs
def run_v5(objs):
    d = RingMaterialDetector(classify_no=False, color_enabled=False)
    d._det = FakeV5Yolo(objs); d._cls = object(); d._digit_labels = ["1","2","3"]
    rings, balls, mats, _ = d.detect(FakeImg())
    return rings, balls, mats

# ── 1. 核心：h>w 的环框不得被压成正方形 ─────────────────────────────
rings, _ = run_v4([Obj(0, 30, 20, 200, 260)])
check("v4 环框 h>w 不被压成正方形", rings[0][3] == 260, "h=%d（应 260）" % rings[0][3])
check("v4 环框长宽比保真", rings[0][2] == 200 and rings[0][3] == 260, "%dx%d" % (rings[0][2], rings[0][3]))

r5, _, _ = run_v5([Obj(0, 30, 20, 200, 260)])
check("v5 环框 h>w 不被压成正方形", r5[0][3] == 260, "h=%d" % r5[0][3])

# ── 2. 垃圾细条必须保持细条（否则 ESP32 形状门拦不住）───────────────
rings, _ = run_v4([Obj(0, 300, 10, 20, 300)])
ar = max(rings[0][2], rings[0][3]) / max(1, min(rings[0][2], rings[0][3]))
check("v4 细长垃圾框保持细长（长宽比 >1.15）", ar > arm_uart.ITEM_WH_LIMIT * 0 + 1.15,
      "%dx%d ar=%.2f" % (rings[0][2], rings[0][3], ar))
r5, _, _ = run_v5([Obj(0, 300, 10, 20, 300)])
ar5 = max(r5[0][2], r5[0][3]) / max(1, min(r5[0][2], r5[0][3]))
check("v5 细长垃圾框保持细长", ar5 > 1.15, "ar=%.2f" % ar5)

# ── 3. 裁到画面可见范围，框心必在画面内 ────────────────────────────
for (x, y, w, h) in [(1, 249, 252, 69), (-20, 100, 200, 200), (250, 250, 200, 200),
                     (100, -30, 180, 220)]:
    rings, _ = run_v4([Obj(0, x, y, w, h)])
    bx, by, bw, bh = rings[0][:4]
    cx, cy = bx + bw * 0.5, by + bh * 0.5
    ok = (bx >= 0 and by >= 0 and bx + bw <= 320 and by + bh <= 320
          and 0 <= cx <= 320 and 0 <= cy <= 320)
    check("v4 裁到画面内 & 框心在画面内 (%d,%d,%d,%d)" % (x, y, w, h), ok,
          "-> (%d,%d,%d,%d) c=(%.1f,%.1f)" % (bx, by, bw, bh, cx, cy))

# ── 4. 协议层尺寸：u16 原样，不压缩 ────────────────────────────────
w, h = arm_uart.fit_wh_u16(323, 200)
check("323x200 原样上报（超 255 不再压缩）", (w, h) == (323, 200), "%dx%d" % (w, h))
w2, h2 = arm_uart.fit_wh_u16(100, 150)
check("小框原样返回", (w2, h2) == (100, 150), "%dx%d" % (w2, h2))
w3, h3 = arm_uart.fit_wh_u16(320, 320)
check("铺满画幅的框仍如实上报", w3 == h3 == 320, "%dx%d" % (w3, h3))

# 端到端：pack_item 20 字节项，w/h 是 u16 原样
it = arm_uart.pack_item(160.0, 150.0, 323, 200, 90, 0, 0, arm_uart.IF_VALID, center_q4=True)
p = struct.unpack(">hhhhHHBBBBhh", it)
check("项长 20B", len(it) == 20, "%dB" % len(it))
check("w/h 原样进帧", (p[4], p[5]) == (323, 200), "%dx%d" % (p[4], p[5]))
cu_q4, cv_q4 = p[10], p[11]
check("pack_item 中心不受尺寸压缩影响", abs(cu_q4 / 16.0 - 160.0) < 0.1 and abs(cv_q4 / 16.0 - 150.0) < 0.1,
      "cu=%.2f cv=%.2f" % (cu_q4 / 16.0, cv_q4 / 16.0))
check("pack_item 尺寸是 u16 原样（不再压到 255）", (p[4], p[5]) == (323, 200), "w=%d h=%d" % (p[4], p[5]))

# ── 5. balls / materials 也不得被正方化 ─────────────────────────────
_, balls = run_v4([Obj(1, 0, 0, 100, 150)])
check("v4 ball 长宽比保真", balls[0][2] == 100 and balls[0][3] == 150, "%dx%d" % (balls[0][2], balls[0][3]))
_, b5, m5 = run_v5([Obj(1, 0, 0, 100, 150), Obj(2, 10, 200, 60, 90)])
check("v5 ball 长宽比保真", b5[0][2] == 100 and b5[0][3] == 150, "%dx%d" % (b5[0][2], b5[0][3]))
check("v5 material 长宽比保真", m5[0][2] == 60 and m5[0][3] == 90, "%dx%d" % (m5[0][2], m5[0][3]))

n = sum(1 for _, ok in R if not ok)
print("\n总计 %d 项，失败 %d 项" % (len(R), n))
sys.exit(1 if n else 0)

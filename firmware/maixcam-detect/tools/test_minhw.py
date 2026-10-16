# -*- coding: utf-8 -*-
"""环框 h=min(h,w) 的主机回归：安全方向 + 只改 rings。"""
import os, sys, types

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))  # = app 所在目录

# 假 maix（_read_digit 里 import tensor）
m = types.ModuleType("maix"); t = types.ModuleType("maix.tensor")
class _Arr(list):
    def argmax(self): return 0
t.tensor_to_numpy_float32 = lambda x, copy=False: _Arr([0.1, 9.0, 0.2])
m.tensor = t
sys.modules.update({"maix": m, "maix.tensor": t})

from app.ring_detector_v4 import RingDigitDetector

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

def run(objs):
    d = RingDigitDetector()
    d._det = FakeYolo(objs)
    d._cls = None; d._digit_labels = ["1", "2", "3"]
    d._read_digit = lambda crop: (1, 1.0)
    rings, balls, _ = d.detect(FakeImg())
    return rings, balls

# 1) 模型把下边界报大（h>w，实测 293>255）
rings, _ = run([Obj(0, 255, 24, 255, 293)])
check("1a h>w 被收敛为 w", rings[0][3] == 255, "h=%d" % rings[0][3])

# 2) 贴底半环：h<w 是真实的，必须**不动**
rings, _ = run([Obj(0, 1, 249, 252, 69)])
check("2a 贴底半环 h 保持不变（不被放大）", rings[0][3] == 69, "h=%d" % rings[0][3])
cx, cy = rings[0][0] + rings[0][2] * 0.5, rings[0][1] + rings[0][3] * 0.5
check("2b 框心仍在画面内", 0 <= cy <= 320, "cv=%.1f" % cy)

# 3) balls 不受影响（h>w 的 ball 原样保留）
_, balls = run([Obj(1, 0, 0, 100, 150)])
check("3a ball 的 h 不被改写", balls[0][3] == 150, "h=%d" % balls[0][3])

# 4) 单调安全：h 只会变小，中心只会往上
for (x, y, w, h) in [(10, 20, 200, 300), (5, 300, 250, 120), (0, 0, 255, 255)]:
    rings, _ = run([Obj(0, x, y, w, h)])
    check("4a min(h,w) 不放大 h / 不下移中心 (%d,%d,%d,%d)" % (x, y, w, h),
          rings[0][3] <= h and (rings[0][1] + rings[0][3] * 0.5) <= (y + h * 0.5) + 1e-9,
          "h %d->%d cv %.1f->%.1f" % (h, rings[0][3], y + h * 0.5, rings[0][1] + rings[0][3] * 0.5))

n = sum(1 for _, ok in R if not ok)
print("\n总计 %d 项，失败 %d 项" % (len(R), n))
sys.exit(1 if n else 0)

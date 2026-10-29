# -*- coding: utf-8 -*-
"""V5-3 检测器主机回归：类别分派 / 物料形状过滤 / 环框 h=min(h,w) / 定色配对。

不需要 maix 硬件：_read_digit 与 sample_lab 都被替身覆盖，只验证纯逻辑。
"""
import os, sys, types

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

# 假 maix（ring_detector_v5 的 _read_digit 里 import tensor）
m = types.ModuleType("maix"); t = types.ModuleType("maix.tensor")
class _Arr(list):
    def argmax(self): return 0
t.tensor_to_numpy_float32 = lambda x, copy=False: _Arr([0.1, 9.0, 0.2])
m.tensor = t
sys.modules.update({"maix": m, "maix.tensor": t})

from app.ring_detector_v5 import RingMaterialDetector

R = []
def check(n, c, d=""):
    R.append((n, bool(c)))
    print("[%s] %s %s" % ("PASS" if c else "FAIL", n, d))

class Obj:
    def __init__(self, cid, x, y, w, h, s=0.9):
        self.class_id, self.x, self.y, self.w, self.h, self.score = cid, x, y, w, h, s

class FakeYolo:
    labels = ["ring", "ball", "material"]
    def __init__(self, objs): self.objs = objs
    def detect(self, img, conf_th=None, iou_th=None): return self.objs

class FakeImg:
    def width(self): return 320
    def height(self): return 320
    def crop(self, x, y, w, h): return ("crop", x, y, w, h)

class FakeAssigner:
    def __init__(self, colors): self.colors = colors
    def assign(self, samples, expected): return list(self.colors)

def run(objs, colors=None, classify_no=True, color_enabled=True):
    d = RingMaterialDetector(classify_no=classify_no, color_enabled=color_enabled)
    d._det = FakeYolo(objs)
    d._cls = object()
    d._digit_labels = ["1", "2", "3"]
    d._read_digit = lambda crop: (2, 0.9)
    if color_enabled:
        d._assigner = FakeAssigner(colors or [])
    # sample_lab 需要 maix.image；用替身绕过
    import app.ring_detector_v5 as mod
    orig = getattr(mod, "sample_lab", None)
    return d, mod

# ── 1. 三类分派 + 框形保真 + ball/物料语义 ──
# 环框不得正方化（契约见 test_boxshape.py）；这里只验长宽比原样透传。
objs = [Obj(0, 10, 20, 200, 240),      # ring：h>w，必须原样保留 200x240
        Obj(1, 100, 100, 90, 88),      # ball：环心白盘
        Obj(2, 200, 200, 40, 42)]      # material：正常尺寸
d = RingMaterialDetector(classify_no=True, color_enabled=False)
d._det = FakeYolo(objs); d._cls = object(); d._digit_labels = ["1", "2", "3"]
d._read_digit = lambda crop: (3, 0.8)
rings, balls, mats, ms = d.detect(FakeImg())
check("ring 数", len(rings) == 1, str(len(rings)))
check("ring 框形保真（h 不被压成 w）", rings[0][2] == 200 and rings[0][3] == 240,
      "%dx%d" % (rings[0][2], rings[0][3]))
check("ring 带环号", rings[0][5] == 3, str(rings[0][5]))
check("ball 数", len(balls) == 1)
check("ball ring_no 为 None", balls[0][5] is None)
check("material 数", len(mats) == 1)
check("material 未定色时为 None", mats[0][5] is None)

# ── 2. 物料形状过滤：贴边细条 / 极端长宽比 / 贴边小碎块被滤掉 ──
objs2 = [Obj(2, 312, 180, 7, 23, 0.395),    # 实测出现的贴边细条
         Obj(2, 100, 100, 40, 8),           # 扁条
         Obj(2, 50, 50, 30, 32)]            # 正常物料
d2 = RingMaterialDetector(classify_no=False, color_enabled=False)
d2._det = FakeYolo(objs2); d2._cls = object(); d2._digit_labels = ["1","2","3"]
_, _, mats2, _ = d2.detect(FakeImg())
check("细条被滤掉，只剩 1 个物料", len(mats2) == 1, str(mats2))

# 2b. 贴边小碎块（实测画面四角渐晕被误判）必须滤掉；大块物料贴着边要保留
objs2b = [Obj(2, 0, 281, 38, 39, 0.781),    # 实测左下角假阳性
          Obj(2, 275, 285, 44, 35, 0.27),   # 实测右下角假阳性
          Obj(2, 0, 40, 120, 119, 0.6)]     # 整块物料被左边缘切掉（面积大，必须保留）
d2b = RingMaterialDetector(classify_no=False, color_enabled=False)
d2b._det = FakeYolo(objs2b); d2b._cls = object(); d2b._digit_labels = ["1","2","3"]
_, _, mats2b, _ = d2b.detect(FakeImg())
kept = [m[:4] for m in mats2b]
check("贴边小碎块被滤掉、被切的整块物料保留", len(mats2b) == 1 and mats2b[0][2] == 120,
      str(kept))

# ── 3. 定色配对结果按物料顺序回填 ──
objs3 = [Obj(2, 10, 10, 40, 40), Obj(2, 100, 10, 40, 40), Obj(2, 200, 10, 40, 40)]
d3 = RingMaterialDetector(classify_no=False, color_enabled=True)
d3._det = FakeYolo(objs3); d3._cls = object(); d3._digit_labels = ["1","2","3"]
d3._assigner = FakeAssigner(["red", "black", "lightblue"])
import app.ring_detector_v5 as mod3
mod3_sample = None
try:
    from app import material_color as mc
    mc.sample_lab = lambda img, box, frac=None, th=None: {"L": 30.0, "A": 20.0, "B": 0.0}
except Exception as e:
    print("warn:", e)
_, _, mats3, _ = d3.detect(FakeImg())
check("定色回填 3 个", [m[5] for m in mats3] == ["red", "black", "lightblue"], str([m[5] for m in mats3]))

# ── 4. classify_no=False 时不调分类器 ──
calls = {"n": 0}
d4 = RingMaterialDetector(classify_no=False, color_enabled=False)
d4._det = FakeYolo([Obj(1, 100, 100, 90, 88)]); d4._cls = object()
d4._digit_labels = ["1","2","3"]
d4._read_digit = lambda crop: calls.__setitem__("n", calls["n"] + 1) or (1, 1.0)
r4, b4, _, _ = d4.detect(FakeImg())
check("classify_no=False 不读环号", calls["n"] == 0 and b4[0][5] is None)

print("")
ok = all(v for _, v in R)
print("RESULT: %d/%d %s" % (sum(1 for _, v in R if v), len(R), "ALL PASS" if ok else "FAILURES"))
sys.exit(0 if ok else 1)

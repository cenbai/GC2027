"""设备端 V4 两级圆环检测：YOLO 检测 ring/ball/num + 分类器读环号。

两级结构：
  1. 检测器（yolov8n, 320x320, 3 类 ring/ball/num）—— 环定位 + 物料 + 数字框
  2. 分类器（yolov8n-cls, 64x64, 3 类 1/2/3）—— 把 num 框裁出来读成环号

输出契约（与 DetectOnly / SimpleSmoother 对接）：
    rings = [(x, y, w, h, score, ring_no), ...]
    balls = [(x, y, w, h, score, None), ...]
    x/y/w/h 是外接框（YOLO 原样输出，不做圆形拟合）；ring_no 为 1/2/3，
    读不出时为 None。圆心由 x+w/2, y+h/2 得到。
    ball 是环心的物料块，无环号，末位恒为 None（只为和 rings 同构，便于共用
    SimpleSmoother）。

设备端实测（LicheeRv Nano / SG2002, MaixPy 4.12.5）：
    detect 13.5ms + classify 4.0ms/裁剪 -> 两级 21.3ms/帧（dual_buff=False）
    板端结果与 PC fp32 一致：坐标差 <=4px、置信度差 <=0.03

三条必须遵守的设备端约定（都是实机踩出来的，勿改）：
  * 分类器 cvimodel 的图尾不能带 Softmax —— MaixPy 约定模型输出原始 logits、
    由它自己做 softmax；带 Softmax 会二次 softmax，把 [0,0,1] 压成
    [0.212,0.212,0.576]，环号全错。故用 export_cls_nosoftmax.py 导出的版本。
  * 不要用 nn.Classifier 跑这个分类器：实测它返回错误的 top-1
    （原始输出 [-7.84,13.5,-6.41] 却报 class 0）。用 nn.NN + forward_image + argmax。
  * nn.YOLOv8(dual_buff=True) 是流水线双缓冲，detect() 返回上一帧结果，
    首次调用必然 0 个目标。这里默认 False（同步）；连续相机循环可开 True
    换 ~25% 帧率，代价是一帧延迟。
"""
import os
import time

_MODEL_DIR = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "models")
DET_MUD = os.path.join(_MODEL_DIR, "v4-2.mud")
CLS_MUD = os.path.join(_MODEL_DIR, "v4-2-cls-ls.mud")

RING, BALL, NUM = "ring", "ball", "num"


def _parse_values(text):
    return [float(v) for v in text.split(",")]


class RingDigitDetector:
    """YOLO 两级检测器。构造阶段不碰硬件/模型，load() 才初始化（Framework 约定）。"""

    def __init__(self, dual_buff=False, conf_th=0.25, iou_th=0.45,
                 assoc_frac=1.3, classify_no=True):
        self.dual_buff = bool(dual_buff)
        # 是否读环号（第二级分类器）。闭环不用环号，关掉省 ~4ms/裁剪。
        self.classify_no = bool(classify_no)
        self.conf_th = float(conf_th)
        self.iou_th = float(iou_th)
        # 数字框落在环框内则直接配对；落在框外时按环心距离兜底，
        # 上限 assoc_frac*ro。注意外接框的内切圆半径就是 ro，所以
        # assoc_frac<=1.0 会让兜底分支永远不生效（框外点必然 >ro），
        # 默认取 1.3 才是有意义的"稍微出框也认"。
        self.assoc_frac = float(assoc_frac)
        self._det = None
        self._cls = None
        self._mean = None
        self._scale = None
        self._digit_labels = None

    # ── 生命周期 ────────────────────────────────────────────────
    def load(self):
        """加载两个模型（幂等）。缺模型文件时抛异常，由调用方决定降级策略。"""
        if self._det is not None and self._cls is not None and self._digit_labels is not None:
            return self
        self._det = self._cls = None # 半加载失败不可用旧det伪装完整模型
        self._digit_labels = None
        from maix import nn
        for path in (DET_MUD, CLS_MUD):
            if not os.path.isfile(path):
                raise FileNotFoundError("模型文件缺失: %s" % path)
        self._det = nn.YOLOv8(model=DET_MUD, dual_buff=self.dual_buff)
        self._cls = nn.NN(CLS_MUD, dual_buff=False)
        extra = self._cls.extra_info()
        self._mean = _parse_values(extra["mean"])
        self._scale = _parse_values(extra["scale"])
        self._digit_labels = self._cls.extra_info_labels()
        return self

    @property
    def labels(self):
        return list(self._det.labels) if self._det is not None else []

    # ── 推理 ────────────────────────────────────────────────────
    def _read_digit(self, crop):
        """裁剪图 -> (环号字符串, 置信度)。用原始 logits 的 argmax。"""
        from maix import tensor
        outs = self._cls.forward_image(crop, self._mean, self._scale,
                                       copy_result=False)
        for key in outs.keys():
            raw = tensor.tensor_to_numpy_float32(outs[key], copy=False).flatten()
            idx = int(raw.argmax())
            value = float(raw[idx])
            label = self._digit_labels[idx]
            try:
                return int(label), value
            except (TypeError, ValueError):
                return label, value
        return None, 0.0

    @staticmethod
    def _clip_box(box, W, H):
        """把框裁到画面可见范围，**不碰长宽比**；保证框心必落在画面内。"""
        x, y, w, h = box
        x0 = int(round(float(x)))
        y0 = int(round(float(y)))
        x1 = int(round(float(x) + float(w)))
        y1 = int(round(float(y) + float(h)))
        if x0 < 0:
            x0 = 0
        if y0 < 0:
            y0 = 0
        if x1 > W:
            x1 = W
        if y1 > H:
            y1 = H
        if x1 <= x0:
            x1 = min(W, x0 + 1)
        if y1 <= y0:
            y1 = min(H, y0 + 1)
        return (x0, y0, x1 - x0, y1 - y0)

    @staticmethod
    def _center(box):
        return box[0] + box[2] * 0.5, box[1] + box[3] * 0.5

    def _associate(self, rings, nums):
        """把 num 框配到环上：优先"落在环框内"，否则按中心距离就近。"""
        for ring in rings:
            rx, ry, rw, rh = ring["box"]
            ro = max(rw, rh) * 0.5
            best = None
            for num in nums:
                nx, ny = self._center(num["box"])
                inside = (rx <= nx <= rx + rw and ry <= ny <= ry + rh)
                dist = ((nx - (rx + rw * 0.5)) ** 2
                        + (ny - (ry + rh * 0.5)) ** 2) ** 0.5
                if not inside and dist > self.assoc_frac * max(ro, 1.0):
                    continue
                rank = (0 if inside else 1, -num["score"], dist)
                if best is None or rank < best[0]:
                    best = (rank, num)
            if best is not None:
                ring["ring_no"] = best[1]["digit"]
                ring["digit_score"] = best[1].get("digit_score", 0.0)
                ring["num_box"] = best[1]["box"]

    def detect(self, img):
        """img: maix.image.Image。返回 (rings, balls, elapsed_ms)。

        rings / balls 元素均为 (x, y, w, h, score, ring_no)，x/y/w/h 为外接框；
        balls 的 ring_no 恒为 None。
        """
        if self._det is None:
            raise RuntimeError("detect() 前必须先 load()")
        t0 = time.monotonic()
        objs = self._det.detect(img, conf_th=self.conf_th, iou_th=self.iou_th)
        names = self._det.labels
        rings, nums, balls = [], [], []
        for o in objs:
            name = names[o.class_id]
            box = (int(o.x), int(o.y), int(o.w), int(o.h))
            if name == NUM:
                nums.append({"box": box, "score": float(o.score)})
            elif name == RING:
                rings.append({"box": box, "score": float(o.score)})
            elif name == BALL:
                balls.append({"box": box, "score": float(o.score)})
        # 先读所有数字，再配对（配对只需一次遍历）。
        # classify_no=False 时整段跳过：第二级分类约 4ms/裁剪，是本循环帧率的主要杀手
        # （实测关掉后 30fps→42.6fps）。此时 ring_no 保持 None —— 闭环只用框心/框宽/
        # score/flags 做换算，ESP32 拿不到环号时按定位顺序兜底。
        if self.classify_no:
            for num in nums:
                x, y, w, h = num["box"]
                x1, y1 = max(0, x), max(0, y)
                w = min(img.width() - x1, w)
                h = min(img.height() - y1, h)
                if w > 4 and h > 4:
                    num["digit"], num["digit_score"] = self._read_digit(
                        img.crop(x1, y1, w, h))
                else:
                    num["digit"], num["digit_score"] = None, 0.0
            self._associate(rings, nums)
        # 只报「画面内可见范围」：裁到图像边界，**不改长宽比**。
        # 历史上这里曾是 h=min(h,w)，用来绕开「w/h 是 u8、画面 320 装不下」的协议缺陷；
        # 代价是长宽比被钳成 1.0，而 ESP32 的 ARM_VIS_BOX_ASPECT_MAX(1.15) 是唯一可靠的
        # 截断/碎片防线（实测垃圾框原本 100% 被拒，钳制后只剩 10.6% 被拒），且框心上移
        # 中位 2.2 px / P90 20.8 px 直接进纵向闭环。u8 现在在协议边界用等比缩放解决
        # （arm_uart.fit_wh_u8，保中心保比例），所以这里必须恢复真实框形。
        W, H = img.width(), img.height()
        out = [self._clip_box(r["box"], W, H) + (r["score"], r.get("ring_no"))
               for r in rings]
        out_balls = [self._clip_box(b["box"], W, H) + (b["score"], None)
                     for b in balls]
        return out, out_balls, (time.monotonic() - t0) * 1000.0


def detect_ring_group_v4(img, detector):
    """薄封装，保持与旧 detect_ring_group_dev 相同的调用形态。"""
    return detector.detect(img)

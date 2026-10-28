# -*- coding: utf-8 -*-
"""设备端 V5-3 检测器：YOLO 单模型 ring/ball/material + 运行时定色。

与 ring_detector_v4.py 的关系
-----------------------------
V4 = 两级（检测器 ring/ball/num + 分类器读环号），3 类里没有物料。
V5-3 = 一个融合模型（ring/ball/material），数字不做视觉融合：
       ball 框就是环心白盘，裁出来送 v4-2-cls-ls 分类器读环号 —— 分类器原样复用。

所以本模块 = v4 的两级结构 + 去掉 num 类 + 新增 material 类与定色。

类别语义（必须记住）
--------------------
    ring      环靶
    ball      环心白盘（**不是物料**；数字 OCR 的裁切源）
    material  物料（不分颜色；颜色由 material_color 运行时判）

输出契约（与 DetectOnly / SimpleSmoother 对接）
    rings     = [(x, y, w, h, score, ring_no), ...]   ring_no 为 1/2/3 或 None
    balls     = [(x, y, w, h, score, None), ...]
    materials = [(x, y, w, h, score, color), ...]    color 为颜色名或 None
    x/y/w/h 为外接框；圆心由 x+w/2, y+h/2 得到。

设备端实测（maixcam-a248 / SG2002，2026-10-28）
    detect 15.6~28.7 ms（均值 19.8）+ 定色 2~4 ms/物料 + 分类 ~5 ms/框
    板端 INT8 vs PC fp32 逐框：IoU 中位 0.970、中心误差中位 0.91 px、类别不一致 0

三条设备端约定（与 v4 相同，实机踩出来的，勿改）
  * 分类器 cvimodel 图尾不能带 Softmax（用 v4-2-cls-ls）
  * 不要用 nn.Classifier 跑分类器（返回错误 top-1）；用 nn.NN + forward_image + argmax
  * nn.YOLOv8(dual_buff=True) 返回上一帧且**持续泄漏内存**，必须 False
"""
import os
import time

_MODEL_DIR = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "models")
DET_MUD = os.path.join(_MODEL_DIR, "v5-4.mud")
CLS_MUD = os.path.join(_MODEL_DIR, "v4-2-cls-ls.mud")

RING, BALL, MATERIAL = "ring", "ball", "material"


def _parse_values(text):
    return [float(v) for v in text.split(",")]


class RingMaterialDetector:
    """V5-3 单模型检测 + 二级读号 + 运行时定色。构造不碰硬件，load() 才初始化。"""

    def __init__(self, dual_buff=False, conf_th=0.25, iou_th=0.45,
                 classify_no=True, color_enabled=True, expected_colors=None,
                 assoc_frac=1.3,
                 digit_roi=(0.90, 0.75), digit_margin=1.12,
                 mat_min_side=10, mat_min_area=260, mat_max_aspect=3.0):
        self.dual_buff = bool(dual_buff)
        self.conf_th = float(conf_th)
        self.iou_th = float(iou_th)
        # ball 中心出环框时的兜底配对上限（× 环外接框半宽），口径同 v4
        self.assoc_frac = float(assoc_frac)
        # ⚠ 读环号的裁切区（ball 框的宽/高比例，再乘 digit_margin），这是本模块最关键的一个
        #   参数，不能想当然裁 ball 整框。
        #
        #   为什么：v4-2-cls 这个分类器**是这样训出来的**（temp/dataset/ring/make_v4cls_fix.py）：
        #   拿 v4-2 检测器的 `num` 框（数字框）按 margin=1.12/1.30/1.60 裁，数字几乎占满画面。
        #   而 V5 系列（v5-3 / v5-4）没有 `num` 类，推理时手里只有 `ball` 框（环心白盘）。
        #   直接拿 ball 整框去喂，
        #   数字只占画面的 66% x 47%，与训练分布差太远 —— 实测 546 个真值样本上只有 **87.5%**，
        #   这正是「板端分类器效果不行」的真因（不是模型不行）。
        #
        #   用标注真值统计出 num 框 / ball 框的几何关系（546 对）：
        #       宽比 中位 0.662 (P10 0.547 / P90 0.776)
        #       高比 中位 0.473 (P10 0.321 / P90 0.654)
        #       中心偏移 中位 ~0（|dx| P90 0.073 bw，|dy| P90 0.176 bh）
        #   按这个关系反算数字区再裁，准确率 87.5% → **99.8%**。
        #   最终比例用二维扫描 + split-half 定（前 60% 帧调参、后 40% 帧验证）：
        #       调参集 rw=0.90 rh=0.75 margin=1.12 → 293/294 = 99.66%
        #       验证集（未参与调参）            → **252/252 = 100.00%**
        #       对照：ball 整框 × 1.12          → 204/252 = 80.95%
        #   样本量小时（ball 框只有 20px 宽），裁出来的区块也小，但分类器吃 64x64 输入会自动放大。
        self.digit_roi = (float(digit_roi[0]), float(digit_roi[1]))
        self.digit_margin = float(digit_margin)
        # 物料框形状过滤。实测（手机实拍 415 帧）V5 系列会产出 7x23 这类贴边细条
        # （score 0.395），它既不是完整物料、也读不出颜色；不滤掉会挤占
        # VISION_RESULT 的 6 项名额。真物料在 320 画幅里最小约 18x20 px。
        self.mat_min_side = int(mat_min_side)
        self.mat_min_area = int(mat_min_area)
        self.mat_max_aspect = float(mat_max_aspect)
        # 是否读环号（第二级分类器）。闭环不用环号时关掉省 ~5ms/框。
        self.classify_no = bool(classify_no)
        # 是否定色。定色只服务日志/上屏，闭环不消费；关掉省 2~4ms/物料。
        self.color_enabled = bool(color_enabled)
        # 任务码给出的本批颜色名（如 ['red','black','lightblue']）。
        # None/空 = 单物料独立判色（不看期望集），用于没有任务码时的日志。
        self.expected_colors = list(expected_colors or ())
        self._det = None
        self._cls = None
        self._cls_mean = None
        self._cls_scale = None
        self._digit_labels = None
        self._assigner = None

    # ── 生命周期 ────────────────────────────────────────────────
    def load(self):
        """加载两个模型（幂等）。缺文件抛异常，由调用方决定降级策略。"""
        if self._det is not None and self._cls is not None:
            return self
        self._det = self._cls = None      # 半加载失败不可用旧模型伪装完整
        self._digit_labels = None
        from maix import nn
        for path in (DET_MUD, CLS_MUD):
            if not os.path.isfile(path):
                raise FileNotFoundError("模型文件缺失: %s" % path)
        self._det = nn.YOLOv8(model=DET_MUD, dual_buff=self.dual_buff)
        self._cls = nn.NN(CLS_MUD, dual_buff=False)
        extra = self._cls.extra_info()
        self._cls_mean = _parse_values(extra["mean"])
        self._cls_scale = _parse_values(extra["scale"])
        self._digit_labels = self._cls.extra_info_labels()
        if self.color_enabled and self._assigner is None:
            from .material_color import ColorAssigner
            self._assigner = ColorAssigner()
        return self

    @property
    def labels(self):
        return list(self._det.labels) if self._det is not None else []

    def warmup(self, img):
        """首次 forward 有一次性 ~7.5s 的 shared memory 分配，上线必须预热。"""
        if self._det is None or self._cls is None:
            return
        self._det.detect(img, conf_th=self.conf_th, iou_th=self.iou_th)
        self._det.detect(img, conf_th=self.conf_th, iou_th=self.iou_th)
        sub = img.crop(0, 0, min(64, img.width()), min(64, img.height()))
        self._read_digit(sub)

    # ── 二级：读环号 ─────────────────────────────────────────────
    def _read_digit(self, crop):
        """裁剪图 -> (环号, 置信度)。用原始 logits 的 argmax（图尾无 Softmax）。"""
        from maix import tensor
        outs = self._cls.forward_image(crop, self._cls_mean, self._cls_scale,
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

    def _read_digit_in_box(self, img, box, margin=None):
        """把 ball 框裁成「数字区」再送分类器。

        ⚠ 这里必须裁数字区，不能裁 ball 整框 —— 见下方 digit_roi 的论证。
        """
        x, y, w, h = box
        W, H = img.width(), img.height()
        if margin is None:
            margin = self.digit_margin
        rw = self.digit_roi[0] * float(margin)
        rh = self.digit_roi[1] * float(margin)
        cx = x + w * 0.5
        cy = y + h * 0.5
        cw = w * rw
        ch = h * rh
        x0 = int(round(cx - cw * 0.5))
        y0 = int(round(cy - ch * 0.5))
        x1 = int(round(cx + cw * 0.5))
        y1 = int(round(cy + ch * 0.5))
        x0 = max(0, min(x0, W - 1))
        y0 = max(0, min(y0, H - 1))
        x1 = max(x0 + 1, min(x1, W))
        y1 = max(y0 + 1, min(y1, H))
        if x1 - x0 < 4 or y1 - y0 < 4:
            return None, 0.0
        return self._read_digit(img.crop(x0, y0, x1 - x0, y1 - y0))

    @staticmethod
    def _center(box):
        return box[0] + box[2] * 0.5, box[1] + box[3] * 0.5

    def _associate(self, rings, balls):
        """把 ball 读出的环号配到环上：优先「ball 中心落在环框内」，否则按中心距离兜底。

        与 ring_detector_v4._associate 同一口径（v4 配的是 num 框，这里配 ball 框）。
        assoc_frac 默认 1.3：外接框的内切圆半径就是半宽，<=1.0 会让兜底分支永不生效。
        """
        for ring in rings:
            rx, ry, rw, rh = ring["box"]
            ro = max(rw, rh) * 0.5
            rc = self._center(ring["box"])
            best = None
            for ball in balls:
                bc = self._center(ball["box"])
                inside = (rx <= bc[0] <= rx + rw and ry <= bc[1] <= ry + rh)
                dist = ((bc[0] - rc[0]) ** 2 + (bc[1] - rc[1]) ** 2) ** 0.5
                if not inside and dist > self.assoc_frac * max(ro, 1.0):
                    continue
                rank = (0 if inside else 1, -ball["score"], dist)
                if best is None or rank < best[0]:
                    best = (rank, ball)
            if best is not None:
                ring["ring_no"] = best[1].get("ring_no")
                ring["digit_score"] = best[1].get("digit_score", 0.0)

    def _mat_ok(self, box):
        """物料框形状过滤：贴边细条 / 极端长宽比不算物料。"""
        w, h = box[2], box[3]
        if min(w, h) < self.mat_min_side:
            return False
        if w * h < self.mat_min_area:
            return False
        if h <= 0:
            return False
        ar = w / float(h)
        return (1.0 / self.mat_max_aspect) <= ar <= self.mat_max_aspect

    # ── 主入口 ──────────────────────────────────────────────────
    def detect(self, img):
        """img: maix.image.Image。返回 (rings, balls, materials, elapsed_ms)。"""
        if self._det is None or self._cls is None:
            raise RuntimeError("detect() 前必须先 load()")
        t0 = time.monotonic()
        objs = self._det.detect(img, conf_th=self.conf_th, iou_th=self.iou_th)
        names = self._det.labels

        rings, balls, mats = [], [], []
        for o in objs:
            name = names[o.class_id]
            box = (int(o.x), int(o.y), int(o.w), int(o.h))
            item = {"box": box, "score": float(o.score)}
            if name == RING:
                rings.append(item)
            elif name == BALL:
                balls.append(item)
            elif name == MATERIAL:
                if self._mat_ok(box):
                    mats.append(item)

        # 环号：每个 ball 框裁图分类（ball 就是环心白盘，与 v4 的 num 框等价），
        # 再把读出的数字配回所在的那个环。
        if self.classify_no:
            for ball in balls:
                ball["ring_no"], ball["digit_score"] = self._read_digit_in_box(
                    img, ball["box"])
            self._associate(rings, balls)
        else:
            for ball in balls:
                ball["ring_no"] = None

        # 定色：每个 material 框读 LAB 中心区均值，再按任务码颜色集配对。
        samples = []
        if self.color_enabled and self._assigner is not None and mats:
            from .material_color import sample_lab
            samples = [sample_lab(img, m["box"]) for m in mats]
            colors = self._assigner.assign(samples, self.expected_colors)
        else:
            colors = [None] * len(mats)

        # 环框 h = min(h, w)：模型对下边界估计偏大，偏大的 h 经 u8 钳位会污染
        # ESP32 侧纵向判据（详见 ring_detector_v4.py 同一段的完整论证）。
        out_rings = [(r["box"][0], r["box"][1], r["box"][2],
                      min(r["box"][3], r["box"][2]), r["score"], r.get("ring_no"))
                     for r in rings]
        out_balls = [(b["box"][0], b["box"][1], b["box"][2], b["box"][3],
                      b["score"], None) for b in balls]
        out_mats = [(m["box"][0], m["box"][1], m["box"][2], m["box"][3],
                     m["score"], c) for m, c in zip(mats, colors)]
        return out_rings, out_balls, out_mats, (time.monotonic() - t0) * 1000.0
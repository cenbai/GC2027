# -*- coding: utf-8 -*-
"""V5-3 配套定色：板端原生 LAB 判据（get_statistics，无需 numpy）。

为什么要 LAB 而不是 HSV
------------------------
板端 img.get_statistics(roi=[x,y,w,h]) 直接给出 ROI 的 LAB 均值，2~4ms/框；
而 numpy 版 HSV 采样实测 27ms/框（整帧 to_bytes + numpy 逐像素算 HSV 要 80ms 总），
在 320x320 每帧 5 个物料的节拍下不可接受。

标定与可移植性
--------------
PC 用 cv2.cvtColor(BGR2LAB) 同 ROI（中心 60%）算的均值与板端 get_statistics 逐框对比
（32 个框、8 帧实拍）：
    L 偏差 mean -0.71 sd 0.40 max 1.53
    A 偏差 mean -0.55 sd 0.48 max 1.47
    B 偏差 mean -0.16 sd 0.65 max 1.74
故 PC 整定的阈值可直接搬到板端，不必板端重标。

注意：必须用**同样的中心 60% ROI** 对比。用整框对比会得到 L 差 -5.19、B 差 +2.84
的假差异（边缘背景混入），据此改阈值会出错。

判据（LAB 色相角 + 色度 + 明度）
-------------------------------
    angle  = atan2(B, A) mod 360        # 色相角，对光照强度不敏感
    chroma = hypot(A, B)                # 色度，判"是不是黑"
    原型角：red 5  yellow 92  green 145  bluefam 292（度）
    black   : chroma < 13 且 L < 20
    bluefam : L >= 36 浅蓝，否则深蓝
    蓝/浅蓝同现时用同帧相对 L 排序（不依赖绝对阈值）

为什么这样能抗色差
------------------
场上物料可能有色差（命题 PDF 第 5 页明示），但**色系归属**在色差下不变；
而任务码已经给出本批 3 个颜色名、转盘恰好是这 3 种，于是定色 = 排列配对问题，
不是 6 分类问题。配对时只有"这 3 个物料分别对应哪 3 个已知颜色"的组合歧义，
离群颜色会被配对代价自然排除。

实测（手机实拍 277 帧 / 1158 个物料，真值 = 色块分割口径）
    单物料独立判色 93.78%（red 100% yellow 99.6% green 99.4% black 100%
                          blue 81.8% lightblue 92.0%）
    赛题场景（帧内恰好 3 个物料、3 色互不相同）88/88 帧 = 100%
        其中蓝 + 浅蓝同现 10/10 = 100%

阈值必须可现场调
----------------
命题明示现场物料有色差，这些阈值不能烧死。全部集中在 DEFAULT_TH 里，
ColorAssigner 可传入覆盖值，便于通过桥 /params 现场微调。
"""
import math

# ── 默认阈值（LAB 物理标度：L 0~100，A/B -128~127）──
DEFAULT_TH = {
    "proto_red": 5.0,       # 红色系原型（LAB 色相角，度）
    "proto_yellow": 92.0,
    "proto_green": 145.0,
    "proto_blue": 292.0,    # 蓝族原型（深蓝与浅蓝色相角几乎相同）
    "ch_black": 13.0,       # 色度低于此视为黑候选
    "l_black": 20.0,        # 黑还需暗于此
    "l_blue_split": 36.0,   # 蓝族内 L 分界：>= 浅蓝，< 深蓝
    "roi_frac": 0.6,        # 定色采样区 = 框中心 60%
    "tol_hue": 60.0,        # 色相角归一化尺度（度）
}

COLOR_NAMES = ("red", "yellow", "blue", "green", "black", "lightblue")
CN_NAMES = {"red": "红", "yellow": "黄", "blue": "蓝", "green": "绿",
            "black": "黑", "lightblue": "浅蓝"}


def lab_angle(a, b):
    """LAB 色相角，0~360 度。"""
    return math.degrees(math.atan2(b, a)) % 360.0


def lab_chroma(a, b):
    return math.hypot(a, b)


def angle_dist(x, y):
    d = abs(x - y) % 360.0
    return min(d, 360.0 - d)


def sample_lab(img, box, frac=None, th=None):
    """从 maix.image.Image 的一个框读 LAB 均值。

    box: (x, y, w, h)。返回 {"L","A","B"}，读不到时返回 None。
    全部走板端原生 get_statistics，单框 2~4ms。
    """
    t = th or DEFAULT_TH
    frac = float(t["roi_frac"]) if frac is None else float(frac)
    x, y, w, h = int(box[0]), int(box[1]), int(box[2]), int(box[3])
    if w < 2 or h < 2:
        return None
    dx = int(round(w * (1.0 - frac) / 2.0))
    dy = int(round(h * (1.0 - frac) / 2.0))
    rw = int(round(w * frac))
    rh = int(round(h * frac))
    if rw < 2 or rh < 2:
        dx = dy = 0
        rw, rh = w, h
    W, H = img.width(), img.height()
    rx = min(max(0, x + dx), max(0, W - 1))
    ry = min(max(0, y + dy), max(0, H - 1))
    rw = max(1, min(rw, W - rx))
    rh = max(1, min(rh, H - ry))
    try:
        st = img.get_statistics(roi=[rx, ry, rw, rh])
        return {"L": float(st.l_mean()), "A": float(st.a_mean()), "B": float(st.b_mean())}
    except Exception:
        return None


def color_cost(sample, color, th=None):
    """物料 sample 看起来像 color 的代价（>=0，越小越像）。"""
    if sample is None:
        return 9.0
    t = th or DEFAULT_TH
    L = sample["L"]
    a = lab_angle(sample["A"], sample["B"])
    ch = lab_chroma(sample["A"], sample["B"])
    ch_black = float(t["ch_black"])
    l_black = float(t["l_black"])
    scale = float(t["tol_hue"])
    if color == "black":
        # 越暗越像黑；色度高（是彩色）则惩罚
        return (L / 25.0) + max(0.0, ch - ch_black) / 25.0
    # 太暗又有色度 = 可能是黑，给彩色判据加一点代价
    black_pen = max(0.0, (l_black - L) / l_black) * 1.2 if ch < ch_black else 0.0
    if color == "red":
        return (angle_dist(a, float(t["proto_red"])) / scale
                + max(0.0, 12.0 - ch) / 12.0 + black_pen)
    if color == "yellow":
        return (angle_dist(a, float(t["proto_yellow"])) / scale
                + max(0.0, 20.0 - ch) / 20.0 + black_pen)
    if color == "green":
        return (angle_dist(a, float(t["proto_green"])) / scale
                + max(0.0, 18.0 - ch) / 18.0 + black_pen)
    if color in ("blue", "lightblue"):
        c = angle_dist(a, float(t["proto_blue"])) / scale
        c += max(0.0, 18.0 - ch) / 18.0
        split = float(t["l_blue_split"])
        if color == "lightblue":
            c += max(0.0, split - L) / 30.0
        else:
            c += max(0.0, L - split) / 30.0
        return c + black_pen
    return 9.0


def color_of(sample, th=None):
    """无期望颜色集时，单物料独立判色。"""
    if sample is None:
        return None
    return min(COLOR_NAMES, key=lambda c: color_cost(sample, c, th))


def is_bluefam(sample, th=None):
    """是否属于蓝族（深蓝 + 浅蓝）。"""
    if sample is None:
        return False
    t = th or DEFAULT_TH
    return (lab_chroma(sample["A"], sample["B"]) >= float(t["ch_black"]) and
            angle_dist(lab_angle(sample["A"], sample["B"]),
                       float(t["proto_blue"])) < float(t["tol_hue"]))


class ColorAssigner:
    """把检出的物料配对到任务码给定的颜色名集合。

    assign(samples, expected) -> colors
        samples : [{"L","A","B"} or None, ...]（None = 读色失败的物料）
        expected: 本批颜色名列表，如 ["red","black","lightblue"]；可为空
        colors  : 与 samples 等长，未确定的为 None

    th: 覆盖 DEFAULT_TH 的阈值（现场调参用；只给要改的项即可）
    """

    def __init__(self, th=None):
        self.th = dict(DEFAULT_TH)
        if th:
            self.th.update(th)

    def set_thresholds(self, th):
        """现场调参入口：只更新给出的键。返回更新后的完整阈值表。"""
        if th:
            self.th.update(th)
        return dict(self.th)

    def assign(self, samples, expected):
        n = len(samples)
        expected = list(expected or ())
        m = len(expected)
        if n == 0:
            return []
        if m == 0:
            return [color_of(s, self.th) for s in samples]

        valid = [i for i, s in enumerate(samples) if s is not None]
        if not valid:
            return [None] * n

        # 蓝与浅蓝同现：用同帧相对 L 强制配对（不依赖绝对阈值）
        forced = {}
        if ("blue" in expected) and ("lightblue" in expected):
            cand = [i for i in valid if is_bluefam(samples[i], self.th)]
            if len(cand) >= 2:
                cand.sort(key=lambda i: samples[i]["L"])
                forced[cand[0]] = "blue"        # L 小 = 深蓝
                forced[cand[-1]] = "lightblue"  # L 大 = 浅蓝

        import itertools
        best_cost = None
        best_perm = None
        best_cols = None
        # k = 同帧可见料数与 palette 的较小者。注意**颜色也要一起枚举**：
        # 旧实现只把 valid 的排列去配 expected[:k]，于是"只看到 1 颗"时它必然被命名成
        # palette[0]（逻辑后果：只看到 1 颗时它必然是 palette[0]，另外两种颜色永远等不到
        # 另外两种）。观测构型下视野只装得下 1~2 颗，这条偏置等于把按色抓取废掉。
        # 现在同时对"用哪 k 个 palette 颜色"做枚举，等价于"每颗各自配最像的调色板颜色"，
        # 且 k>1 时仍保证颜色互不相同。
        k = min(len(valid), m)
        for cols in itertools.permutations(expected, k):
            for perm in itertools.permutations(valid, k):
                c = 0.0
                for j, idx in enumerate(perm):
                    col = cols[j]
                    f = forced.get(idx)
                    if f is not None and f != col:
                        c += 4.0
                    c += color_cost(samples[idx], col, self.th)
                if best_cost is None or c < best_cost:
                    best_cost = c
                    best_perm = perm
                    best_cols = cols
        if best_perm is None:
            return [None] * n
        out = [None] * n
        for j, idx in enumerate(best_perm):
            out[idx] = best_cols[j]
        return out


# ── 自测（PC 上用 dict 直接跑，不需要硬件）──────────────────────
if __name__ == "__main__":
    ag = ColorAssigner()
    print("A", ag.assign([
        {"L": 27.9, "A": 28.5, "B": 2.1},
        {"L": 12.5, "A": 3.0, "B": -6.9},
        {"L": 44.9, "A": 10.6, "B": -33.2}],
        ["red", "black", "lightblue"]))
    print("B", ag.assign([
        {"L": 21.3, "A": 11.5, "B": -32.8},
        {"L": 44.9, "A": 10.6, "B": -33.2},
        {"L": 65.7, "A": -1.8, "B": 55.7}],
        ["blue", "lightblue", "yellow"]))
    print("C", ag.assign([
        {"L": 30.0, "A": 26.0, "B": 12.0},
        {"L": 48.0, "A": -26.0, "B": 30.0},
        {"L": 12.0, "A": 3.0, "B": -6.0}],
        ["red", "green", "black"]))
    print("D", ag.assign([{"L": 65.7, "A": -1.8, "B": 55.7}], []))
    print("E", ag.assign([
        {"L": 27.9, "A": 28.5, "B": 2.1},
        {"L": 12.5, "A": 3.0, "B": -6.9},
        {"L": 44.9, "A": 10.6, "B": -33.2}],
        ["red", "black", "lightblue"]))

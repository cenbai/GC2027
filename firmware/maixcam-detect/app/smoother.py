"""极简防抖：与上一帧就近配对后对框做 EMA 平滑。

设计取舍（2026-09 实机结论）：原先的 JitterFilter 做了 track 生命周期 +
3 帧确认 + 冲突抑制 + 环号多帧投票，实机效果与响应都不如不滤——
  * 3 帧确认让新目标延迟出现；
  * 冲突抑制会压掉真实目标（虚检与真目标在它眼里长得一样）；
  * 环号投票让环号切换滞后。
这里只保留最低限度的抖动抑制：

  - 新目标**立即输出**（无确认帧）
  - 模型报什么就输出什么（不抑制、不保活）
  - 与上一帧输出配对成功的目标做 EMA 位置平滑，配对不上就用原始值
  - 环号直接取当前帧读数，不做多帧投票

代价是虚检会立刻闪现（不再被确认帧挡住）——这是刻意的取舍：宁可闪，
也不要延迟和漏检。
"""


class SimpleSmoother:
    def __init__(self, alpha=0.5, max_move=20):
        # alpha 为本次观测的权重：越小越平滑、滞后越大；0.5 约 1 帧收敛
        self.alpha = float(alpha)
        self.max_move = float(max_move)   # 中心位移超过此值视为新目标，不参与平滑
        self.prev = []                    # 上一帧输出 [(x, y, w, h)]

    @staticmethod
    def _center(box):
        return box[0] + box[2] * 0.5, box[1] + box[3] * 0.5

    def update(self, boxes):
        """boxes: [(x, y, w, h, score, ring_no)] -> 同构列表（score/ring_no 原样透传）。"""
        used = set()
        out = []
        a = self.alpha
        for (x, y, w, h, s, num) in boxes:
            cx, cy = self._center((x, y, w, h))
            best = None
            for i, p in enumerate(self.prev):
                if i in used:
                    continue
                pcx, pcy = self._center(p)
                d = ((cx - pcx) ** 2 + (cy - pcy) ** 2) ** 0.5
                if d <= self.max_move and (best is None or d < best[0]):
                    best = (d, i, p)
            if best is not None:
                used.add(best[1])
                p = best[2]
                x = int(round(a * x + (1.0 - a) * p[0]))
                y = int(round(a * y + (1.0 - a) * p[1]))
                w = int(round(a * w + (1.0 - a) * p[2]))
                h = int(round(a * h + (1.0 - a) * p[3]))
            out.append((x, y, w, h, s, num))
        self.prev = [(o[0], o[1], o[2], o[3]) for o in out]
        return out

    def reset(self):
        self.prev = []

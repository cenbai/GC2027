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
        self.prev = []                    # 浮点EMA状态，不回灌整数输出防止取整粘滞

    @staticmethod
    def _center(box):
        return box[0] + box[2] * 0.5, box[1] + box[3] * 0.5

    def update(self, boxes):
        """boxes: [(x, y, w, h, score, ring_no)] -> 同构列表（score/ring_no 原样透传）。"""
        used = set()
        out = []
        next_state = []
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
                x = a * x + (1.0 - a) * p[0]
                y = a * y + (1.0 - a) * p[1]
                w = a * w + (1.0 - a) * p[2]
                h = a * h + (1.0 - a) * p[3]
            next_state.append((float(x), float(y), float(w), float(h)))
            # 环心单独量化，重建框起点；避免x和w分别round后中心额外抖/偏半像素。
            ow, oh = int(round(w)), int(round(h))
            ocx, ocy = int(round(x + w * 0.5)), int(round(y + h * 0.5))
            out.append((ocx - ow // 2, ocy - oh // 2, ow, oh, s, num))
        self.prev = next_state
        return out

    def centers(self):
        """与当前输出一一对应的浮点环心；仅输出精度提高，不增加延时。"""
        return [(x + w * 0.5, y + h * 0.5) for x, y, w, h in self.prev]

    def reset(self):
        self.prev = []

"""输出滤波：突变剔除 + 3 帧中值平滑（不锁定，实时跟随）。

大环时检测圆心有 2-4px 噪声抖动（JPEG 块伪影），但真值（众数）
多数帧精确。策略：
  - 与历史 track 匹配（位移/半径容差内）的环：输出最近 3 帧的
    中位数——偏帧被中值滤掉，静止时框纹丝不动
  - 缩放/移动（连续变化）：中值跟随，延迟约 1 帧
  - 突变帧（虚检/检测跳变）：不匹配则保持上一帧输出
  - 新环连续 3 帧出现才输出；环连续失配 3 帧判定消失

环号（ring_no）单独走多数投票：它是离散量，中值无意义；单帧读错
不该翻转已确认的环号，故取最近 N 帧的众数，读不出（None）不计票。
"""
import numpy as np


class JitterFilter:
    def __init__(self, max_move=15, max_r_change=12, history=3,
                 confirm_frames=3, num_history=5):
        # 阈值收紧：缩放帧间半径变化 3-4px、平移帧间位移 <15px，
        # 突变帧更难混入匹配（连续 2 帧污染中值是漏网主因）
        self.max_move = max_move
        self.max_r_change = max_r_change
        self.confirm_frames = confirm_frames  # 新环确认帧数（连续 2 帧虚检也拦不住）
        self.history = history
        self.num_history = num_history        # 环号投票窗口
        self.tracks = []   # [cx, cy, ro, ri, age, miss, hist, num_hist]
        self.prev = []     # 上帧输出 [(cx, cy, ro, ri, num)]
        self.prev_miss = 0

    @staticmethod
    def _median_of(hist, idx):
        return int(round(np.median([h[idx] for h in hist])))

    def _vote(self, num_hist):
        """最近 N 帧环号取众数；读不出的帧（None）不计票。"""
        counts = {}
        for n in num_hist:
            if n is not None:
                counts[n] = counts.get(n, 0) + 1
        if not counts:
            return None
        return max(counts.items(), key=lambda kv: (kv[1], -kv[0]))[0]

    @staticmethod
    def _normalize(rings):
        """接受 5 元组(旧) 或 6 元组(带环号)，统一成 6 元组。"""
        out = []
        for r in rings:
            if len(r) >= 6:
                out.append((r[0], r[1], r[2], r[3], r[4], r[5]))
            else:
                out.append((r[0], r[1], r[2], r[3], r[4], None))
        return out

    def update(self, rings):
        """rings: [(cx,cy,ro,ri,score,ring_no)]。返回过滤后的环列表。"""
        rings = self._normalize(rings)
        out = []
        new_tracks = []
        for i, (x, y, ro, ri, s, num) in enumerate(rings):
            best = None
            for t in self.tracks:
                if (np.hypot(x - t[0], y - t[1]) <= self.max_move
                        and abs(ro - t[2]) <= self.max_r_change):
                    d = np.hypot(x - t[0], y - t[1])
                    if best is None or d < best[0]:
                        best = (d, t)
            if best is not None:
                t = best[1]
                t[0], t[1], t[2], t[3] = x, y, ro, ri
                t[4] += 1
                t[5] = 0
                t[6].append((x, y, ro, ri))
                if len(t[6]) > self.history:
                    t[6].pop(0)
                t[7].append(num)
                if len(t[7]) > self.num_history:
                    t[7].pop(0)
                new_tracks.append(t)
                if t[4] >= self.confirm_frames:
                    # 输出 = 最近 3 帧中位数（滤掉偏帧）+ 环号众数
                    h = t[6]
                    out.append((self._median_of(h, 0), self._median_of(h, 1),
                                self._median_of(h, 2), self._median_of(h, 3),
                                s, self._vote(t[7])))
            else:
                new_tracks.append([x, y, ro, ri, 1, 0, [(x, y, ro, ri)], [num]])
        # 2. 未匹配旧 track：失配计时，保留 2 帧防挤掉
        for t in self.tracks:
            if t not in new_tracks:
                t[5] += 1
                if t[5] <= 2:
                    new_tracks.append(t)
        self.tracks = new_tracks
        # 2.5 输出冲突检查：与已输出环位置接近但半径差大（同一环的
        # 突变候选）-> 抑制，避免虚检闪现第二个框
        final_out = []
        for (x, y, ro, ri, s, num) in out:
            conflict = False
            for (ox, oy, oro, ori, _onum) in self.prev:
                if (np.hypot(x - ox, y - oy) < 50
                        and abs(ro - oro) > 15):
                    conflict = True  # 与现有输出冲突：突变候选，抑制
                    break
            if not conflict:
                final_out.append((x, y, ro, ri, s, num))
        out = final_out
        # 3. 突变/无输出帧：保持上一帧；连续失配 >3 帧清空
        prev_saved = self.prev
        if not out and prev_saved:
            self.prev_miss += 1
            if self.prev_miss <= 3:
                out = [(px, py, pro, pri, 0, pnum)
                       for (px, py, pro, pri, pnum) in prev_saved]
                self.prev = prev_saved
            else:
                self.prev = []
                self.prev_miss = 0
        else:
            self.prev_miss = 0
            self.prev = [(x, y, ro, ri, num) for (x, y, ro, ri, s, num) in out]
        return out

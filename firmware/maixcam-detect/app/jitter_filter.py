"""输出滤波：突变剔除 + 3 帧中值平滑（不锁定，实时跟随）。

大环时检测框有 2-4px 噪声抖动（JPEG 块伪影），但真值（众数）多数帧精确。
策略：
  - 与历史 track 匹配（中心位移 / 框宽变化容差内）的环：输出最近 3 帧的
    中位数——偏帧被中值滤掉，静止时框纹丝不动
  - 缩放/移动（连续变化）：中值跟随，延迟约 1 帧
  - 突变帧（虚检/检测跳变）：不匹配则保持上一帧输出
  - 新环连续 3 帧出现才输出；环连续失配 3 帧判定消失

匹配用框中心位移（框随环缩放时中心基本不动，比用左上角稳），输出的几何量
直接取外接框中值。

环号（ring_no）单独走多数投票：它是离散量，中值无意义；单帧读错不该翻转
已确认的环号，故取最近 N 帧的众数，读不出（None）不计票。
"""
import numpy as np


class JitterFilter:
    def __init__(self, max_move=15, max_size_change=12, history=3,
                 confirm_frames=3, num_history=5):
        # 阈值收紧：缩放帧间框宽变化 3-4px、平移帧间中心位移 <15px，
        # 突变帧更难混入匹配（连续 2 帧污染中值是漏网主因）
        self.max_move = max_move
        self.max_size_change = max_size_change
        self.confirm_frames = confirm_frames  # 新环确认帧数（连续 2 帧虚检也拦不住）
        self.history = history
        self.num_history = num_history        # 环号投票窗口
        self.tracks = []   # [x, y, w, h, age, miss, hist, num_hist]
        self.prev = []     # 上帧输出 [(x, y, w, h, num)]
        self.prev_miss = 0

    @staticmethod
    def _median_of(hist, idx):
        return int(round(np.median([h[idx] for h in hist])))

    @staticmethod
    def _center(box):
        return box[0] + box[2] * 0.5, box[1] + box[3] * 0.5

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
        """rings: [(x,y,w,h,score,ring_no)]。返回过滤后的环列表。"""
        rings = self._normalize(rings)
        out = []
        new_tracks = []
        for i, (x, y, w, h, s, num) in enumerate(rings):
            cx, cy = self._center((x, y, w, h))
            best = None
            for t in self.tracks:
                tcx, tcy = self._center(t)
                if (np.hypot(cx - tcx, cy - tcy) <= self.max_move
                        and abs(w - t[2]) <= self.max_size_change):
                    d = np.hypot(cx - tcx, cy - tcy)
                    if best is None or d < best[0]:
                        best = (d, t)
            if best is not None:
                t = best[1]
                t[0], t[1], t[2], t[3] = x, y, w, h
                t[4] += 1
                t[5] = 0
                t[6].append((x, y, w, h))
                if len(t[6]) > self.history:
                    t[6].pop(0)
                t[7].append(num)
                if len(t[7]) > self.num_history:
                    t[7].pop(0)
                new_tracks.append(t)
                if t[4] >= self.confirm_frames:
                    # 输出 = 最近 3 帧中位数（滤掉偏帧）+ 环号众数
                    hist = t[6]
                    out.append((self._median_of(hist, 0), self._median_of(hist, 1),
                                self._median_of(hist, 2), self._median_of(hist, 3),
                                s, self._vote(t[7])))
            else:
                new_tracks.append([x, y, w, h, 1, 0, [(x, y, w, h)], [num]])
        # 2. 未匹配旧 track：失配计时，保留 2 帧防挤掉
        for t in self.tracks:
            if t not in new_tracks:
                t[5] += 1
                if t[5] <= 2:
                    new_tracks.append(t)
        self.tracks = new_tracks
        # 2.5 输出冲突检查：与已输出环中心接近但框宽差大（同一环的
        # 突变候选）-> 抑制，避免虚检闪现第二个框
        final_out = []
        for (x, y, w, h, s, num) in out:
            cx, cy = self._center((x, y, w, h))
            conflict = False
            for (ox, oy, ow, oh, _onum) in self.prev:
                ocx, ocy = self._center((ox, oy, ow, oh))
                if (np.hypot(cx - ocx, cy - ocy) < 50
                        and abs(w - ow) > 15):
                    conflict = True  # 与现有输出冲突：突变候选，抑制
                    break
            if not conflict:
                final_out.append((x, y, w, h, s, num))
        out = final_out
        # 3. 突变/无输出帧：保持上一帧；连续失配 >3 帧清空
        prev_saved = self.prev
        if not out and prev_saved:
            self.prev_miss += 1
            if self.prev_miss <= 3:
                out = [(px, py, pw, ph, 0, pnum)
                       for (px, py, pw, ph, pnum) in prev_saved]
                self.prev = prev_saved
            else:
                self.prev = []
                self.prev_miss = 0
        else:
            self.prev_miss = 0
            self.prev = [(x, y, w, h, num) for (x, y, w, h, s, num) in out]
        return out

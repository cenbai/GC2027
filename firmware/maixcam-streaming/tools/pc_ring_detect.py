#!/usr/bin/env python3
"""PC 端黑环检测：连 .35 图传拉流，实时检测黑环外圆/内圆并画框。

连 MaixCAM 图传 (ws://<ip>:8080, subprotocol mxt1-pull)，拉 JPEG 帧：
  - 时钟同步（MXT1:PING/PONG，NTP 风格多轮取中位偏移）
  - 黑环检测（设备端纯推流，检测在 PC 端做）
  - 端到端延迟 = (PC收帧时刻+offset) - 帧内 capture_monotonic_ms
  - tkinter 窗口实时显示；按 q 或关窗退出

检测场景（用户定义）：白色圆心 + 黑白相间圆环（看作一个整体） +
白色背景。据此简化为整体环带法：

  1. HoughCircles 粗定位圆心（参数对齐参考脚本
     zongchengxu20250724chusai.py 的 run_sehuanyuanxin2：
     GaussianBlur(3,3,0), dp=1, minDist=30, param1=50, param2=30）；
     虚线环的候选圆心散布大，聚类取平均抵消偏差
  2. 环形平均径向剖面（一次向量化 bincount，~0.3ms）
  3. 白心亮度作参照（画面内归一化，适配光照变化），滞后扫描找暗带，
     内部亮隙（虚线断口等，几 px）合并
  4. 内圆 = 白心外第一段暗带起点，外圆 = 第一段暗带末端
     —— 环带是整体，就是白心外的第一段暗；背景（即使画面里有暗区）
        在环带外侧，是第二段暗带，天然排除

实时输出每帧检测结果（相机升降缩放时半径实时跟随；检测本身是
确定性计算 + 中位数定界，静止画面下框自然稳定，无需锁定）。

用法:
  python pc_ring_detect.py                    # 窗口显示 + 检测
  python pc_ring_detect.py --seconds 0        # 一直跑，直到关窗
  python pc_ring_detect.py --no-show          # 纯统计，不弹窗
"""
import argparse
import asyncio
import statistics
import struct
import threading
import time

import cv2
import numpy as np
import websockets
from PIL import Image, ImageTk

_tk_viewer = None  # 窗口模式下由 __main__ 初始化

FRAME_MAGIC = b"MXT1"
FRAME_REQUEST = "MXT1:NEXT"
CLOCK_PING_PREFIX = "MXT1:PING:"
CLOCK_PONG_PREFIX = "MXT1:PONG:"
PULL_SUBPROTOCOL = "mxt1-pull"
_HEADER = struct.Struct(">4sI")


def unpack_frame(packet):
    magic, jpeg_len = _HEADER.unpack_from(packet, 0)
    if magic != FRAME_MAGIC:
        raise ValueError("bad magic")
    jpeg_end = _HEADER.size + jpeg_len
    jpeg = packet[_HEADER.size:jpeg_end]
    import json
    metadata = json.loads(packet[jpeg_end:].decode("utf-8"))
    return jpeg, metadata


# ── 黑环检测：整体环带法 ──────────────────────────────────
# 场景（用户定义）：白色圆心 + 黑白相间圆环（看作一个整体） + 白色背景。
# 环带整体 = 白心外第一段暗带：内圆 = 第一段暗带起点，外圆 = 第一段
# 暗带末端。背景（即使画面里有暗区）在环带外侧，是第二段暗带，天然
# 排除——"取第一段"就是全部定界逻辑。
#
# 圆心定位：虚线环的 Hough 候选圆心可偏 15-20px，直接做环形平均会
# 让暗带边界模糊。用 20 桶方向剖面（每桶 18° 扇形平均，信噪比足够）
# 做傅里叶一阶分量迭代修正——r_in(θ) 的 cos/sin 波动幅度相位 = 偏移。
# （8 方向 1D 线信噪比不足，实测修正被虚线断口噪声污染，需 20 桶）

NBUCKET = 20            # 方向桶数（圆心修正用）
RMAX = 140              # 剖面最大半径（环带外缘可达 100+，140 保视野）
CORE_MIN = 60           # 白心亮度下限（画面太暗/无白心则非目标场景）
ENTER_RATIO = 0.82      # 进入暗带：灰 < core*此比例
EXIT_RATIO = 0.94       # 退出暗带：灰 >= core*此比例
MERGE_GAP = 10          # 环带内部亮隙合并阈值（背景间隙 30px+，合不进来）
CLUSTER_PX = 28         # 候选圆心聚类距离（同一环候选可散布 30px+）
MIN_DIRS = 14           # 圆心修正所需有效方向数
ITER = 2                # 圆心修正迭代次数
MIN_R_INNER = 7         # 内圆半径下限（支持相机升降时小环）
MIN_R_OUTER = 12        # 外圆半径下限（支持相机升降时小环）
MAX_BAND_THICK = 80     # 环带厚度上限（圆心落在整片暗区时为假阳性）
DEDUP_PX = 30           # 多候选去重距离（半修正候选圆心可偏 20px+）


def _cluster_centers(pts, d=CLUSTER_PX):
    """贪心聚类：距离 d 内的点归入一簇，返回簇中心 [(x, y, 票数)]。"""
    clusters = []
    for (x, y) in pts:
        best = None
        for c in clusters:
            if np.hypot(x - c[0], y - c[1]) < d:
                if best is None or c[2] > best[2]:
                    best = c
        if best is None:
            clusters.append([x, y, 1])
        else:
            n = best[2]
            best[0] = (best[0] * n + x) / (n + 1)
            best[1] = (best[1] * n + y) / (n + 1)
            best[2] = n + 1
    return [(int(c[0]), int(c[1]), c[2]) for c in clusters]


def _radial_profile(gray, cx, cy, rmax=RMAX):
    """环形平均灰度剖面 prof[r] = 半径 r..r+1 的圆环平均灰度。

    向量化 bincount，~0.3ms/次。ROI 子图内计算（环带附近）。
    """
    h, w = gray.shape
    half = rmax + 10
    x0, y0 = max(0, cx - half), max(0, cy - half)
    x1, y1 = min(w, cx + half + 1), min(h, cy + half + 1)
    sub = gray[y0:y1, x0:x1].astype(np.float64)
    sh, sw = sub.shape
    yy, xx = np.mgrid[0:sh, 0:sw]
    d = np.sqrt((xx - (cx - x0)) ** 2 + (yy - (cy - y0)) ** 2)
    r_idx = d.astype(np.int32)
    m = r_idx < rmax
    s = np.bincount(r_idx[m], weights=sub[m], minlength=rmax)
    n = np.bincount(r_idx[m], minlength=rmax)
    prof = np.full(rmax, np.nan)
    ok = n > 0
    prof[ok] = s[ok] / n[ok]
    return prof


def _find_band_groups(prof, core):
    """滞后扫描找暗带段，内部亮隙合并。返回 [(start, end, depth)]。

    进入暗带：灰 < core*ENTER_RATIO；退出：连续 >MERGE_GAP 个像素
    灰 >= core*EXIT_RATIO。环带内部的亮隙（虚线断口、层间空隙）只有
    几 px，被合并进同一段；环带与背景的间隙 30px+，自然断开成两段
    —— 所以"白心外第一段暗带"就是环带整体。
    """
    if not np.isfinite(core) or core < CORE_MIN:
        return []
    enter = core * ENTER_RATIO
    exit_ = core * EXIT_RATIO
    n = len(prof)
    groups = []
    i = 15  # 白心（前 15px）之后开始找暗带
    while i < n:
        if np.isnan(prof[i]) or prof[i] >= enter:
            i += 1
            continue
        start = i
        gap = 0
        j = i
        while j < n:
            vj = prof[j]
            if np.isnan(vj) or vj < enter:
                gap = 0
            elif vj >= exit_:
                gap += 1
                if gap > MERGE_GAP:
                    break
            # enter~exit 之间的过渡值算段内
            j += 1
        end = j - gap - 1  # 最后一个段内位置
        if end < start:
            end = start
        groups.append((start, end, float(np.nanmin(prof[start:end + 1]))))
        i = j
    return groups


def dir_profiles(gray, cx, cy, rmax=RMAX):
    """20 方向桶剖面 prof[θ][r]（桶内像素按半径平均灰度）。"""
    h, w = gray.shape
    half = rmax + 10
    x0, y0 = max(0, cx - half), max(0, cy - half)
    x1, y1 = min(w, cx + half + 1), min(h, cy + half + 1)
    sub = gray[y0:y1, x0:x1].astype(np.float64)
    sh, sw = sub.shape
    yy, xx = np.mgrid[0:sh, 0:sw]
    d = np.sqrt((xx - (cx - x0)) ** 2 + (yy - (cy - y0)) ** 2)
    r_idx = d.astype(np.int32)
    m = r_idx < rmax
    ang = (np.arctan2(yy - (cy - y0), xx - (cx - x0)) + np.pi) / (2 * np.pi)
    th_idx = (ang * NBUCKET).astype(np.int32) % NBUCKET
    key = th_idx[m] * rmax + r_idx[m]
    bsum = np.bincount(key, weights=sub[m], minlength=NBUCKET * rmax)
    bcnt = np.bincount(key, minlength=NBUCKET * rmax)
    prof = np.full((NBUCKET, rmax), np.nan)
    ok = bcnt > 0
    prof.flat[ok] = bsum[ok] / bcnt[ok]
    return prof


def _band_in_dir(profile, dark_thr, start_r=15):
    """单方向剖面找暗带段 [(start, end)]。无暗带返回 []。"""
    bands = []
    in_band = False
    start = 0
    n = len(profile)
    for r in range(start_r, n):
        v = profile[r]
        if np.isnan(v):
            continue
        if not in_band:
            if v < dark_thr:
                in_band = True
                start = r
        else:
            if v >= dark_thr:
                if r - start >= 2:
                    bands.append((start, r - 1))
                in_band = False
    if in_band and n - start >= 2:
        bands.append((start, n - 1))
    return bands


def _refine_center(gray, cx, cy):
    """20 桶方向剖面傅里叶一阶分量迭代修正圆心。

    r_in(θ)（各方向第一暗带起点）若随角度呈 cos/sin 波动，则幅度和
    相位直接给出圆心偏移：dx = -2·mean(Δr·cosθ)。迭代至收敛。
    返回 (cx, cy, 有效方向数)。
    """
    nv = 0
    for _ in range(ITER):
        prof = dir_profiles(gray, cx, cy)
        core = np.nanmedian(np.nanmedian(prof[:, 2:8], axis=1))
        if not np.isfinite(core) or core < CORE_MIN:
            return cx, cy, 0
        dark_thr = core * ENTER_RATIO
        r_ins, th_ok = [], []
        for k in range(NBUCKET):
            bands = _band_in_dir(prof[k], dark_thr)
            if bands:
                r_ins.append(bands[0][0])
                th_ok.append(k)
        nv = len(th_ok)
        if nv < MIN_DIRS:
            return cx, cy, nv
        th = np.array(th_ok) * (2 * np.pi / NBUCKET)
        r_in = np.array(r_ins, dtype=float)
        # MAD 剔除离群方向（虚线断口/小环暗带边缘模糊时部分方向第一
        # 暗带检测会跳到环带外，实测污染修正量 8px+，必须剔除）
        med = np.median(r_in)
        mad = np.median(np.abs(r_in - med))
        keep = np.abs(r_in - med) <= max(3 * mad, 6)
        if keep.sum() < 8:
            break
        th, r_in = th[keep], r_in[keep]
        dr = r_in - med
        dx = -2.0 * np.mean(dr * np.cos(th))
        dy = -2.0 * np.mean(dr * np.sin(th))
        mag = np.hypot(dx, dy)
        if not (np.isfinite(dx) and np.isfinite(dy)) or mag < 0.5:
            break
        cx = int(round(cx + dx))
        cy = int(round(cy + dy))
    return cx, cy, nv


def detect_ring_group(img_bgr, min_r=10, max_r=50, param2=30):
    """检测一个或多个黑环组。返回 [(cx, cy, r_outer, r_inner, score)]。

    流程：Hough 粗定位 -> 候选聚类 -> 20 桶傅里叶修正圆心 ->
    环形平均剖面 -> 内圆 = 白心外第一段暗带起点，外圆 = 第一段末端。
    """
    t0 = time.perf_counter()
    gray = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2GRAY)
    blur = cv2.GaussianBlur(gray, (3, 3), 0)
    circles = cv2.HoughCircles(blur, cv2.HOUGH_GRADIENT, dp=1, minDist=30,
                               param1=50, param2=param2,
                               minRadius=min_r, maxRadius=max_r)
    if circles is None:
        return [], (time.perf_counter() - t0) * 1e3

    centers = _cluster_centers(
        [(int(c[0]), int(c[1])) for c in np.round(circles[0])])
    h, w = gray.shape
    results = []
    for (cx, cy, votes) in centers:
        if not (0 < cx < w and 0 < cy < h):
            continue
        cx, cy, nv = _refine_center(gray, cx, cy)
        if nv < MIN_DIRS:
            continue
        prof = _radial_profile(gray, cx, cy)
        core = np.nanmedian(prof[2:8])
        bands = _find_band_groups(prof, core)
        if not bands:
            continue
        # 环带整体 = 白心外第一段暗带
        r_inner = bands[0][0]
        r_outer = bands[0][1] + 1
        if (r_inner < MIN_R_INNER or r_outer < MIN_R_OUTER
                or r_outer >= RMAX - 5 or r_outer - r_inner > MAX_BAND_THICK):
            continue
        score = 255 - bands[0][2]  # 暗带深度
        results.append((cx, cy, r_outer, r_inner, score))
    results.sort(key=lambda t: -t[4])
    dedup = []
    for r1 in results:
        if all(np.hypot(r1[0] - r2[0], r1[1] - r2[1]) >= DEDUP_PX for r2 in dedup):
            dedup.append(r1)
    return dedup, (time.perf_counter() - t0) * 1e3



class JitterFilter:
    """突变剔除 + 3 帧中值平滑（不锁定，实时跟随）。

    大环时检测圆心有 2-4px 噪声抖动（JPEG 块伪影），但真值（众数）
    多数帧精确。策略：
      - 与历史 track 匹配（位移/半径容差内）的环：输出最近 3 帧的
        中位数——偏帧被中值滤掉，静止时框纹丝不动
      - 缩放/移动（连续变化）：中值跟随，延迟约 1 帧
      - 突变帧（虚检/检测跳变）：不匹配则保持上一帧输出
      - 新环连续 2 帧出现才输出；环连续失配 3 帧判定消失
    """

    def __init__(self, max_move=15, max_r_change=12, history=3,
                 confirm_frames=3):
        # 阈值收紧：缩放帧间半径变化 3-4px、平移帧间位移 <15px，
        # 突变帧更难混入匹配（连续 2 帧污染中值是漏网主因）
        self.max_move = max_move
        self.max_r_change = max_r_change
        self.confirm_frames = confirm_frames  # 新环确认帧数（连续 2 帧虚检也拦不住）
        self.history = history
        self.tracks = []   # [cx, cy, ro, ri, age, miss, hist]
        self.prev = []     # 上帧输出 [(cx, cy, ro, ri)]
        self.prev_miss = 0

    @staticmethod
    def _median_of(hist, idx):
        return int(round(np.median([h[idx] for h in hist])))

    def update(self, rings):
        """rings: [(cx,cy,ro,ri,score)]。返回过滤后的环列表。"""
        out = []
        new_tracks = []
        used = set()
        # 1. 与历史 track 匹配（连续环）
        for i, (x, y, ro, ri, s) in enumerate(rings):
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
                new_tracks.append(t)
                used.add(i)
                if t[4] >= self.confirm_frames:
                    # 输出 = 最近 3 帧中位数（滤掉偏帧）
                    h = t[6]
                    out.append((self._median_of(h, 0), self._median_of(h, 1),
                                self._median_of(h, 2), self._median_of(h, 3), s))
            else:
                new_tracks.append([x, y, ro, ri, 1, 0, [(x, y, ro, ri)]])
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
        for (x, y, ro, ri, s) in out:
            conflict = False
            for (ox, oy, oro, ori) in self.prev:
                if (np.hypot(x - ox, y - oy) < 50
                        and abs(ro - oro) > 15):
                    conflict = True  # 与现有输出冲突：突变候选，抑制
                    break
            if not conflict:
                final_out.append((x, y, ro, ri, s))
        out = final_out
        # 3. 突变/无输出帧：保持上一帧；连续失配 >3 帧清空
        prev_saved = self.prev
        if not out and prev_saved:
            self.prev_miss += 1
            if self.prev_miss <= 3:
                out = [(px, py, pro, pri, 0) for (px, py, pro, pri) in prev_saved]
                self.prev = prev_saved
            else:
                self.prev = []
                self.prev_miss = 0
        else:
            self.prev_miss = 0
            self.prev = [(x, y, ro, ri) for (x, y, ro, ri, s) in out]
        return out


class TkViewer:
    """tkinter 实时显示（OpenCV 5.0 在 Windows 无 imshow）。

    架构：主线程跑 tkinter mainloop + after() 轮询帧队列；
    拉流线程只往队列塞 (img, rings, latency, fps)。
    push() 非阻塞，不会卡住拉流。
    """

    def __init__(self):
        self._enabled = False
        self._queue = None
        self._root = None
        self._closed = False

    def start(self):
        import queue
        import tkinter as tk
        self._queue = queue.Queue(maxsize=2)  # latest-wins，最多积 2 帧
        self._root = tk.Tk()
        self._root.title("MXT1 黑环检测")
        self._root.geometry("660x700")
        self._label = tk.Label(self._root)
        self._label.pack()
        self._info = tk.Label(self._root, text="等待画面...", font=("Consolas", 11))
        self._info.pack()
        self._root.bind("<q>", lambda e: self._close())
        self._root.protocol("WM_DELETE_WINDOW", self._close)
        self._root.after(30, self._poll)
        self._enabled = True

    def _close(self):
        self._closed = True
        if self._root is not None:
            self._root.destroy()

    def push(self, img, rings, latency, fps, status=""):
        """拉流线程调用；塞不进就丢旧帧（latest-wins）。

        rings 元素为 (cx, cy, r_outer, r_inner, score)，仅已锁定确认的
        环（画绿色实线外圆+内圆）；未确认不画框，只显示状态文字。
        """
        if not self._enabled:
            return True
        try:
            # 画框在拉流线程做，主线程只负责显示
            vis = img.copy()
            for cx, cy, ro, ri, s in rings:
                cv2.circle(vis, (cx, cy), ro, (0, 255, 0), 2)
                cv2.circle(vis, (cx, cy), ri, (0, 255, 0), 1)
                cv2.circle(vis, (cx, cy), 2, (0, 0, 255), -1)
            cv2.putText(vis, f"e2e {latency:.0f}ms fps {fps} {status}",
                        (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
            rgb = cv2.cvtColor(vis, cv2.COLOR_BGR2RGB)
            pil = Image.fromarray(rgb)
            pil = pil.resize((pil.width * 2, pil.height * 2), Image.NEAREST)
            photo = ImageTk.PhotoImage(pil)
            try:
                self._queue.put_nowait((photo, latency, fps, len(rings)))
            except Exception:
                # 队列满：丢最旧一帧再放
                try:
                    self._queue.get_nowait()
                except Exception:
                    pass
                try:
                    self._queue.put_nowait((photo, latency, fps, len(rings)))
                except Exception:
                    pass
        except Exception as exc:
            print(f"[viewer] 绘制错误: {exc!r}", flush=True)
        return not self._closed

    def _poll(self):
        """tkinter 主线程：每 30ms 取一帧显示。"""
        if self._closed or self._root is None:
            return
        try:
            photo, latency, fps, n = self._queue.get_nowait()
            self._photo = photo  # 保持引用防 GC
            self._label.config(image=photo)
            self._info.config(
                text=f"延迟 {latency:.0f}ms | {fps} fps | 锁定 {n} 个环 | 按 q 退出")
        except Exception:
            pass
        if not self._closed:
            self._root.after(30, self._poll)

    def run_forever(self):
        """阻塞：直到用户关窗或 stop() 被调用。"""
        if self._root is not None:
            self._root.mainloop()

    def stop(self):
        self._closed = True
        if self._root is not None:
            try:
                self._root.after(0, self._root.destroy)
            except Exception:
                pass


async def clock_sync(ws, rounds=20):
    """多轮 PING/PONG 估计设备时钟相对 PC 单调时钟的偏移（ms）。"""
    offsets, rtts = [], []
    for i in range(rounds):
        t0 = time.monotonic() * 1e3
        await ws.send(f"{CLOCK_PING_PREFIX}sync{i}")
        msg = await ws.recv()
        t1 = time.monotonic() * 1e3
        if not msg.startswith(CLOCK_PONG_PREFIX):
            continue
        parts = msg.split(":")
        if len(parts) != 5 or parts[1] != "PONG":
            continue
        ping_id, recv_ms, send_ms = parts[2], float(parts[3]), float(parts[4])
        rtts.append(t1 - t0)
        offsets.append((recv_ms + send_ms) / 2 - (t0 + t1) / 2)
    offset = statistics.median(offsets) if offsets else 0.0
    rtt = statistics.median(rtts) if rtts else 0.0
    return offset, rtt


async def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="192.168.43.35")
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--seconds", type=float, default=15.0,
                    help="采集时长；0 = 一直跑到按 q")
    ap.add_argument("--no-detect", action="store_true", help="PC 端不做检测")
    ap.add_argument("--no-show", action="store_true", help="不弹窗口")
    args = ap.parse_args()

    uri = f"ws://{args.host}:{args.port}/"

    async with websockets.connect(uri, subprotocols=[PULL_SUBPROTOCOL],
                                  ping_interval=None, max_size=None,
                                  compression=None) as ws:
        offset, rtt = await clock_sync(ws)
        print(f"[sync] offset={offset:.1f}ms rtt={rtt:.1f}ms")

        t_end = time.monotonic() + args.seconds if args.seconds else None
        latencies, detect_ms, fps_window = [], [], []
        n_frames, n_detected = 0, 0
        t0 = time.monotonic()
        jitter = JitterFilter()

        # pull window=2 pipeline：预发 2 个 NEXT，每收一帧补一个。
        # 实测比 window=1（一问一答）延迟低 ~5ms。
        PULL_WINDOW = 2
        for _ in range(PULL_WINDOW):
            await ws.send(FRAME_REQUEST)

        while t_end is None or time.monotonic() < t_end:
            recv_started = time.monotonic() * 1e3
            packet = await ws.recv()
            recv_done = time.monotonic() * 1e3
            jpeg, meta = unpack_frame(packet)
            latency = (recv_done + offset) - meta["capture_monotonic_ms"]
            latencies.append(latency)
            n_frames += 1
            await ws.send(FRAME_REQUEST)  # 补一个，维持窗口

            img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
            rings, status = [], ""
            if not args.no_detect:
                all_rings, d_ms = detect_ring_group(img)
                detect_ms.append(d_ms)
                n_detected += bool(all_rings)
                rings = jitter.update(all_rings)  # 突变剔除
                status = f"检出{len(rings)}环" if rings else "无环"
            fps_window.append(recv_started)

            if not args.no_show and not _tk_viewer.push(
                    img, rings, latency,
                    len([t for t in fps_window if recv_started - t < 1000]),
                    status):
                break

        elapsed = time.monotonic() - t0
        fps = n_frames / elapsed
        lat = sorted(latencies)
        print(f"\n=== {args.seconds or 'manual'}s 统计 ===")
        print(f"帧数={n_frames}  平均帧率={fps:.1f}fps")
        print(f"端到端延迟(采集→PC收帧) 中位={statistics.median(lat):.0f}ms "
              f"p50={lat[len(lat)//2]:.0f}ms p90={lat[int(len(lat)*0.9)]:.0f}ms "
              f"max={max(lat):.0f}ms")
        if detect_ms:
            print(f"PC检测耗时 平均={statistics.mean(detect_ms):.1f}ms "
                  f"最大={max(detect_ms):.1f}ms  检测到圆帧数={n_detected}/{n_frames}")


def _run_asyncio(args):
    """后台线程：跑拉帧+检测，往 viewer 塞帧。"""
    try:
        asyncio.run(main())
    except Exception as exc:
        print(f"[stream] 异常退出: {exc!r}", flush=True)
    finally:
        if not args.no_show:
            _tk_viewer.stop()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="192.168.43.35")
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--seconds", type=float, default=15.0,
                    help="采集时长；0 = 一直跑到按 q")
    ap.add_argument("--no-detect", action="store_true", help="PC 端不做检测")
    ap.add_argument("--no-show", action="store_true", help="不弹窗口")
    args = ap.parse_args()

    _tk_viewer = TkViewer()  # 模块级变量，main/_run_asyncio 都能读
    if args.no_show:
        # 纯统计模式：直接跑 asyncio
        asyncio.run(main())
    else:
        # 窗口模式：主线程 tkinter，asyncio 在后台线程
        import tkinter as tk
        _tk_viewer.start()
        threading.Thread(target=_run_asyncio, args=(args,), daemon=True).start()
        _tk_viewer.run_forever()  # 主线程阻塞在 mainloop，关窗后返回
        _tk_viewer.stop()
        print("窗口已关闭")

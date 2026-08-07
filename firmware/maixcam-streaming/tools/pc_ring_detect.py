#!/usr/bin/env python3
"""PC 端黑环检测：连 .35 图传拉流，实时检测黑环外圆/内圆并画框。

连 MaixCAM 图传 (ws://<ip>:8080, subprotocol mxt1-pull)，拉 JPEG 帧：
  - 时钟同步（MXT1:PING/PONG，NTP 风格多轮取中位偏移）
  - 黑环检测（设备端纯推流，检测在 PC 端做）
  - 端到端延迟 = (PC收帧时刻+offset) - 帧内 capture_monotonic_ms
  - tkinter 窗口实时显示；按 q 或关窗退出

黑环结构：大黑虚线圆环 套 黑实线圆环 套 黑虚线圆环（同心三层），
中间相当于白色实心圆。需求：画出外圆（最外黑带外缘）和内圆（最内
黑带内缘）。

算法（对齐参考脚本 zongchengxu20250724chusai.py 的方法论）：
  1. 召回：HoughCircles 粗定位圆心（参数同 run_sehuanyuanxin2：
     GaussianBlur(3,3,0), dp=1, minDist=30, param1=50, param2=30），
     同一环候选圆心聚簇取平均
  2. 定界：径向灰度剖面找暗带（白心基准滞后扫描，自适应光照），
     外圆 = 最外暗带末端、内圆 = 最内暗带起点
  3. 确认（参考脚本 position_history/稳定窗口逻辑）：位置抖动
     <5px 连续 5 帧才确认，确认时锁定 = 15 帧窗口算术平均坐标，
     之后输出恒为锁定值（零漂移）；位置突变 >12px 解锁重测。
     未确认不画框——参考脚本就是这样：不稳定的帧不输出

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


# ── 黑环检测：方向剖面 + 傅里叶圆心修正 + 中位数定界 ──────
# 环结构（用户确认）：大黑虚线圆环 套 黑实线圆环 套 黑虚线圆环，
# 中间相当于白色实心圆。需求：画出外圆（最外黑带外缘）和内圆（最内
# 黑带内缘/白心边缘）。
#
# 演化过程（实机验证驱动）：
#  v1/v2 HoughCircles 直接出框 -> 虚线环投出分散圆心，框乱飘
#  v3   环形平均剖面定界 -> 斜视+暗背景下环带与背景灰度重叠，失效
#  v6   暗桶全周判据 -> 外虚线环带圆周覆盖 ~50% 时判不出
#  v12  20 方向桶剖面 + 傅里叶迭代修正圆心 + 中位数定界（本版）：
#   1. HoughCircles 粗定位（参数对齐参考脚本 run_sehuanyuanxin2：
#      GaussianBlur(3,3,0), dp=1, minDist=30, param1=50, param2=30）
#   2. 20 方向桶剖面（每方向 18° 扇形按半径平均灰度）
#   3. 傅里叶一阶分量迭代修正圆心（r_in(θ) 的 cos/sin 分量 = 偏移）
#   4. 每方向独立检测暗带，内圆 = median(暗带起点)，外圆 =
#      median(暗带末端)（中位数对虚线断口/暗背景离群鲁棒）

NBUCKET = 20            # 方向桶数
RMAX = 140              # 剖面最大半径（320 画面内环外缘可达 100+，140 保视野）
CORE_RATIO = 0.95       # 暗带灰度 < core*此比例（core=白心亮度，画面内归一化）
MIN_DIRS = 14           # 有效方向数下限
MIN_R_OUTER = 15        # 外圆半径下限
MAX_BAND_THICK = 80     # 环带厚度上限
MIN_R_INNER = 10        # 内圆半径下限
ITER = 2                # 圆心修正迭代次数
DEDUP_PX = 20           # 多候选去重距离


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


def _core_brightness(prof):
    """白心亮度：20 方向剖面中心区（r=2..14）的中位数。"""
    return float(np.nanmedian(np.nanmedian(prof[:, 2:15], axis=1)))


def _refine_center(gray, cx, cy):
    """傅里叶一阶分量迭代修正圆心。

    r_in(θ)（各方向第一暗带起点）若随角度呈 cos/sin 波动，则幅度和
    相位直接给出圆心偏移：dx = -2·mean(Δr·cosθ)。迭代至收敛。
    返回 (cx, cy, 有效方向数, 最后一次方向剖面)。
    """
    prof = None
    for _ in range(ITER):
        prof = dir_profiles(gray, cx, cy)
        core = _core_brightness(prof)
        if not np.isfinite(core) or core < 60:
            return cx, cy, 0, None
        dark_thr = core * CORE_RATIO
        r_ins, th_ok = [], []
        for k in range(NBUCKET):
            bands = _band_in_dir(prof[k], dark_thr)
            if bands:
                r_ins.append(bands[0][0])
                th_ok.append(k)
        if len(th_ok) < MIN_DIRS:
            return cx, cy, len(th_ok), prof
        th = np.array(th_ok) * (2 * np.pi / NBUCKET)
        r_in = np.array(r_ins, dtype=float)
        med = np.median(r_in)
        dr = r_in - med
        dx = -2.0 * np.mean(dr * np.cos(th))
        dy = -2.0 * np.mean(dr * np.sin(th))
        mag = np.hypot(dx, dy)
        if not (np.isfinite(dx) and np.isfinite(dy)) or mag < 0.5:
            break
        cx = int(round(cx + dx))
        cy = int(round(cy + dy))
    return cx, cy, NBUCKET, prof


def detect_ring_group(img_bgr, min_r=10, max_r=50, param2=30):
    """检测一个或多个黑环组。返回 [(cx, cy, r_outer, r_inner, score)]。

    流程：Hough 粗定位 -> 傅里叶修正圆心 -> 方向剖面暗带 ->
    内圆 = median(暗带起点)、外圆 = median(暗带末端)。
    """
    t0 = time.perf_counter()
    gray = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2GRAY)
    blur = cv2.GaussianBlur(gray, (3, 3), 0)
    circles = cv2.HoughCircles(blur, cv2.HOUGH_GRADIENT, dp=1, minDist=30,
                               param1=50, param2=param2,
                               minRadius=min_r, maxRadius=max_r)
    if circles is None:
        return [], (time.perf_counter() - t0) * 1e3

    results = []
    for c in np.round(circles[0]).astype(int):
        cx, cy = int(c[0]), int(c[1])
        cx, cy, nv, prof = _refine_center(gray, cx, cy)
        if prof is None or nv < MIN_DIRS:
            continue
        core = _core_brightness(prof)
        if not np.isfinite(core) or core < 60:
            continue
        dark_thr = core * CORE_RATIO
        r_ins, r_outs = [], []
        for k in range(NBUCKET):
            bands = _band_in_dir(prof[k], dark_thr)
            if not bands:
                continue
            r_ins.append(bands[0][0])
            r_outs.append(bands[-1][1] + 1)
        if len(r_ins) < MIN_DIRS or not r_outs:
            continue
        r_inner = int(np.median(r_ins))
        r_outer = int(np.median(r_outs))
        # 外圆顶到剖面边缘（环带延伸到画面外）不可信
        if (r_inner < MIN_R_INNER or r_outer < MIN_R_OUTER
                or r_outer >= RMAX - 5 or r_outer - r_inner > MAX_BAND_THICK):
            continue
        score = (r_outer - r_inner) * len(r_ins)
        results.append((cx, cy, r_outer, r_inner, score))
    results.sort(key=lambda t: -t[4])
    # 多候选去重：同一环的多个候选圆心（已修正）距离 <DEDUP_PX 只留 score 高的
    dedup = []
    for r1 in results:
        if all(np.hypot(r1[0] - r2[0], r1[1] - r2[1]) >= DEDUP_PX for r2 in dedup):
            dedup.append(r1)
    return dedup, (time.perf_counter() - t0) * 1e3


class RingTracker:
    """参考脚本式确认器：稳定窗口平均确认，确认后锁定输出。

    对齐 zongchengxu20250724chusai.py 的 run_sehuanyuanxin2 方法论：
      - 每帧检测允许位置跳（召回优先，不追求单帧稳）
      - 位置抖动 < MAX_PIXEL_MOVE 连续 STABLE_THRESHOLD 帧才确认
      - 确认时锁定 = positions 窗口的算术平均（参考脚本
        confirmed_position），之后输出恒为锁定坐标
      - 位置突变 > unlock_px 或失配超时 → 解锁不输出（框消失）
      - 再次稳定 → 重新确认锁定

    比赛语义：移动中不输出，停下 ~0.3s 后输出纹丝不动的平均坐标。
    MAX_PIXEL_MOVE 按分辨率缩放：参考脚本 10px@640x480 → 5px@320x320。
    """

    STABLE_THRESHOLD = 5    # 位置稳定所需连续帧数（参考脚本 3-30 视场景）
    MAX_PIXEL_MOVE = 5      # 位置抖动阈值（10px@640x480 按 0.5 缩放）
    WINDOW = 15             # 位置平均窗口（参考脚本 FRAME_WINDOW_SIZE=15）
    TIMEOUT_FRAMES = 30     # 失配多少帧后丢弃 track
    UNLOCK_PX = 12          # 锁定后位置突变解锁阈值

    def __init__(self, stable=STABLE_THRESHOLD, max_move=MAX_PIXEL_MOVE,
                 window=WINDOW, timeout=TIMEOUT_FRAMES, unlock_px=UNLOCK_PX):
        self.stable = stable
        self.max_move = max_move
        self.window = window
        self.timeout = timeout
        self.unlock_px = unlock_px
        self.tracks = []

    @staticmethod
    def _new_track(x, y, ro, ri):
        return {
            "positions": [(x, y, ro, ri)],
            "stable": 1,
            "miss": 0,
            "locked": False,
            "lock": None,  # (cx, cy, ro, ri) 锁定坐标
        }

    def update(self, rings):
        """rings: [(cx,cy,ro,ri,score)] 本帧检出。返回锁定确认环列表。"""
        confirmed = []
        new_tracks = []
        for (x, y, ro, ri, s) in rings:
            best = None
            for t in self.tracks:
                if t["locked"]:
                    lx, ly, _, _ = t["lock"]
                    d = np.hypot(x - lx, y - ly)
                    if d < self.unlock_px and (best is None or d < best[0]):
                        best = (d, t)
                    continue
                if not t["positions"]:
                    continue
                lx, ly, _, _ = t["positions"][-1]
                d = np.hypot(x - lx, y - ly)
                if d <= max(self.max_move * 2, 12) and (best is None or d < best[0]):
                    best = (d, t)
            if best is not None:
                t = best[1]
                t["miss"] = 0
                if t["locked"]:
                    # 锁定：输出锁定坐标，不更新
                    confirmed.append(t["lock"] + (s,))
                    new_tracks.append(t)
                    continue
                lx, ly, lro, lri = t["positions"][-1]
                d = np.hypot(x - lx, y - ly)
                if d < self.max_move:
                    t["stable"] += 1
                else:
                    # 位置突变：参考脚本重置 first_center
                    t["stable"] = 0
                    t["positions"] = [(x, y, ro, ri)]
                t["positions"].append((x, y, ro, ri))
                if len(t["positions"]) > self.window:
                    t["positions"].pop(0)
                if t["stable"] >= self.stable:
                    # 确认：锁定 = 窗口平均（参考脚本 confirmed_position）
                    ps = np.array(t["positions"])
                    t["locked"] = True
                    t["lock"] = (int(round(ps[:, 0].mean())),
                                 int(round(ps[:, 1].mean())),
                                 int(round(ps[:, 2].mean())),
                                 int(round(ps[:, 3].mean())))
                new_tracks.append(t)
                if t["locked"]:
                    confirmed.append(t["lock"] + (s,))
            else:
                new_tracks.append(self._new_track(x, y, ro, ri))
        # 未匹配的旧 track：失配计时，超时丢弃；锁定态短暂失配仍输出
        for t in self.tracks:
            if t not in new_tracks:
                t["miss"] += 1
                if t["miss"] <= self.timeout:
                    new_tracks.append(t)
                    if t["locked"]:
                        confirmed.append(t["lock"] + (t["lock"][0],))
        self.tracks = new_tracks
        return confirmed


class TkViewer:
    """tkinter 实时显示（OpenCV 5.0 在 Windows 无 imshow）。

    架构：主线程跑 tkinter mainloop + after() 轮询帧队列；
    asyncio 拉帧线程只往队列塞 (img, rings, latency, fps)。
    push() 非阻塞，不会卡住拉帧。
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
        """asyncio 线程调用；塞不进就丢旧帧（latest-wins）。

        rings 元素为 (cx, cy, r_outer, r_inner, score)，仅已锁定确认的
        环（画绿色实线外圆+内圆）；未确认不画框，只显示状态文字。
        """
        if not self._enabled:
            return True
        try:
            # 画框在 asyncio 线程做，主线程只负责显示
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


def _detect_loop(args, shared, stop_event):
    """独立检测线程：取最新帧检测并画框。

    拉流线程只负责收帧（画面 19fps 流畅），检测 90ms/帧不拖累帧率；
    框更新率由检测速度决定（锁定后框本就不动，不影响观感）。
    """
    tracker = RingTracker()
    detect_ms, n_detected, n_frames = [], 0, 0
    last_seq = -1
    t_last = time.monotonic()
    try:
        while not stop_event.is_set():
            with shared["lock"]:
                seq = shared["seq"]
                if seq == last_seq or shared["img"] is None:
                    img = None
                else:
                    img = shared["img"].copy()
                    last_seq = seq
                    latency = shared["latency"]
            if img is None:
                time.sleep(0.005)
                continue

            all_rings, d_ms = detect_ring_group(img)
            detect_ms.append(d_ms)
            n_frames += 1
            n_detected += bool(all_rings)
            rings = tracker.update(all_rings)
            status = f"锁定{len(rings)}环" if rings else (
                "检测中..." if all_rings else "无环")

            now = time.monotonic()
            fps = 1.0 / max(now - t_last, 1e-3)
            t_last = now
            if not args.no_show and not _tk_viewer.push(
                    img, rings, latency, fps, status):
                break
    finally:
        stop_event.set()
        if detect_ms:
            print(f"PC检测耗时 平均={statistics.mean(detect_ms):.1f}ms "
                  f"最大={max(detect_ms):.1f}ms  检测到圆帧数={n_detected}/{n_frames}")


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

        # 异步检测：拉流线程与检测线程通过 shared 交换最新帧
        stop_event = threading.Event()
        shared = {"lock": threading.Lock(), "seq": -1,
                  "img": None, "latency": 0.0}
        if not args.no_detect:
            threading.Thread(target=_detect_loop,
                             args=(args, shared, stop_event),
                             daemon=True).start()

        t_end = time.monotonic() + args.seconds if args.seconds else None
        latencies, fps_window = [], []
        n_frames = 0
        t0 = time.monotonic()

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
            with shared["lock"]:
                shared["seq"] = meta["sequence"]
                shared["img"] = img
                shared["latency"] = latency
            fps_window.append(recv_started)

            if args.no_detect and not args.no_show:
                # 无检测模式：直接显示原图
                if not _tk_viewer.push(
                        img, [], latency,
                        len([t for t in fps_window if recv_started - t < 1000]),
                        "无检测"):
                    break

        stop_event.set()
        elapsed = time.monotonic() - t0
        fps = n_frames / elapsed
        lat = sorted(latencies)
        print(f"\n=== {args.seconds or 'manual'}s 统计 ===")
        print(f"帧数={n_frames}  平均帧率={fps:.1f}fps")
        print(f"端到端延迟(采集→PC收帧) 中位={statistics.median(lat):.0f}ms "
              f"p50={lat[len(lat)//2]:.0f}ms p90={lat[int(len(lat)*0.9)]:.0f}ms "
              f"max={max(lat):.0f}ms")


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

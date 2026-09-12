"""【已废弃 · deprecated】黑环检测管线：整体环带法（无状态纯函数）。

环定位与环号检测现由 YOLO 模型承担（检测 ring/num + 专用分类 1/2/3）。
本文件仅作算法留档，不再维护。

场景（用户定义）：白色圆心 + 黑白相间圆环（看作一个整体） + 白色背景。
环带整体 = 白心外第一段暗带：内圆 = 第一段暗带起点，外圆 = 第一段
暗带末端。背景（即使画面里有暗区）在环带外侧，是第二段暗带，天然
排除——"取第一段"就是全部定界逻辑。

圆心定位：虚线环的 Hough 候选圆心可偏 15-20px，直接做环形平均会
让暗带边界模糊。用 20 桶方向剖面（每桶 18° 扇形平均，信噪比足够）
做傅里叶一阶分量迭代修正——r_in(θ) 的 cos/sin 波动幅度相位 = 偏移。
（8 方向 1D 线信噪比不足，实测修正被虚线断口噪声污染，需 20 桶）

流程：Hough 粗定位 -> 候选聚类 -> 20 桶傅里叶修正圆心 ->
环形平均剖面 -> 第一暗带段定界。
"""
import time

import cv2
import numpy as np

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


def _roi_sub(gray, cx, cy, rmax):
    """取以 (cx,cy) 为中心、半径 rmax+10 的 ROI 子图（带中心偏移）。"""
    h, w = gray.shape
    half = rmax + 10
    x0, y0 = max(0, cx - half), max(0, cy - half)
    x1, y1 = min(w, cx + half + 1), min(h, cy + half + 1)
    sub = gray[y0:y1, x0:x1].astype(np.float64)
    return sub, cx - x0, cy - y0


def _radial_profile(gray, cx, cy, rmax=RMAX):
    """环形平均灰度剖面 prof[r] = 半径 r..r+1 的圆环平均灰度。

    向量化 bincount，~0.3ms/次。
    """
    sub, ox, oy = _roi_sub(gray, cx, cy, rmax)
    sh, sw = sub.shape
    yy, xx = np.mgrid[0:sh, 0:sw]
    d = np.sqrt((xx - ox) ** 2 + (yy - oy) ** 2)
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
    sub, ox, oy = _roi_sub(gray, cx, cy, rmax)
    sh, sw = sub.shape
    yy, xx = np.mgrid[0:sh, 0:sw]
    d = np.sqrt((xx - ox) ** 2 + (yy - oy) ** 2)
    r_idx = d.astype(np.int32)
    m = r_idx < rmax
    ang = (np.arctan2(yy - oy, xx - ox) + np.pi) / (2 * np.pi)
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
    """检测一个或多个黑环组。返回 (rings, 耗时ms)。

    rings 元素为 (cx, cy, r_outer, r_inner, score)，按 score 降序。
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

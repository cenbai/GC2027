"""设备端黑环检测：整体环带法（160x160 降采样，无圆心修正）。

场景：白色圆心 + 黑白相间圆环（整体） + 白色背景。
环带整体 = 白心外第一段暗带：内圆 = 第一段暗带起点，外圆 = 第一段
暗带末端。背景暗区是第二段暗带，天然排除。

设备端性能约束（A53 单核 + numpy）：
  - 320x320 全尺寸检测 926ms/帧（20 桶傅里叶修正 + 环形剖面太重）
  - 降采样 160x160 后 ~150ms/帧（Hough 30 + 环形剖面 34 x 簇数）
  - 省略圆心修正：环大时白心半径 30-60px > Hough 候选圆心偏差
    （7-20px），环形平均剖面在白心内做，定界基本正确
    （实测外圆误差 <=3px、圆心 3-11px，比赛对准场景可接受）

检测输入为 RGB numpy 数组（maix.image.to_bytes() 直转，零拷贝）。
"""
import time

import cv2
import numpy as np

# 160x160 检测空间参数（320 参数按 0.5 缩放）
RMAX = 70                # 剖面最大半径（160 图）
CORE_MIN = 60
ENTER_RATIO = 0.82
EXIT_RATIO = 0.94
MERGE_GAP = 5            # 环带内部亮隙合并（160 图按比例缩小）
CLUSTER_PX = 14          # 候选圆心聚类距离
MIN_R_INNER = 4
MIN_R_OUTER = 6
MAX_BAND_THICK = 40
DEDUP_PX = 15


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
    """环形平均灰度剖面 prof[r] = 半径 r..r+1 的圆环平均灰度。"""
    half = rmax + 10
    x0, y0 = max(0, cx - half), max(0, cy - half)
    x1, y1 = min(gray.shape[1], cx + half + 1), min(gray.shape[0], cy + half + 1)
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


def _first_band(prof, core):
    """白心外第一段暗带（内部亮隙合并）。返回 (start, end) 或 None。"""
    if not np.isfinite(core) or core < CORE_MIN:
        return None
    enter = core * ENTER_RATIO
    exit_ = core * EXIT_RATIO
    n = len(prof)
    i = 8  # 白心（前 8px）之后开始找暗带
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
            j += 1
        end = j - gap - 1
        if end < start:
            end = start
        return start, end
    return None


def _screen_cluster(gray, cx, cy, rmax=35):
    """快速预筛：小半径剖面检查白心 + 第一暗带，滤掉虚检簇。

    完整径向剖面（rmax=70）~34ms/簇，虚检簇也全额计算。先在小 ROI
    （rmax=35，~5ms）判有没有环，通过才做完整剖面定界。
    真环内圆（160 图）一般 <35，此范围足够覆盖。
    """
    prof = _radial_profile(gray, cx, cy, rmax=rmax)
    core = np.nanmedian(prof[2:8])
    if _first_band(prof, core) is None:
        return False
    return True


def detect_ring_group_dev(img_rgb, out_scale=2.0):
    """检测一个或多个黑环组。返回 (rings, 耗时ms)。

    img_rgb: 320x320 RGB numpy（maix.image.to_bytes() 直转）。
    rings 元素为 (cx, cy, r_outer, r_inner, score)，已放大回 320 坐标。
    """
    t0 = time.perf_counter()
    h, w = img_rgb.shape[:2]
    small = cv2.resize(img_rgb, (int(w * 0.5), int(h * 0.5)),
                       interpolation=cv2.INTER_AREA)
    gray = cv2.cvtColor(small, cv2.COLOR_RGB2GRAY)
    blur = cv2.GaussianBlur(gray, (3, 3), 0)
    circles = cv2.HoughCircles(blur, cv2.HOUGH_GRADIENT, 1, 15,
                               param1=50, param2=30,
                               minRadius=5, maxRadius=35)
    if circles is None:
        return [], (time.perf_counter() - t0) * 1e3

    centers = _cluster_centers(
        [(int(c[0]), int(c[1])) for c in np.round(circles[0])])
    results = []
    for (cx, cy, votes) in centers:
        if not (0 < cx < gray.shape[1] and 0 < cy < gray.shape[0]):
            continue
        if not _screen_cluster(gray, cx, cy):
            continue  # 虚检簇：小剖面无白心/暗带，跳过完整计算
        prof = _radial_profile(gray, cx, cy)
        core = np.nanmedian(prof[2:8])
        band = _first_band(prof, core)
        if band is None:
            continue
        r_inner, r_outer = band[0], band[1] + 1
        # 环带厚度占比（环带整体厚度/外圆）：真环 ~0.5（白心合理大小），
        # 虚检暗块 ~0.7+（如漂移虚检 104/28 占比 0.73）。>0.65 判虚检。
        band_ratio = (r_outer - r_inner) / r_outer
        if (r_inner < MIN_R_INNER or r_outer < MIN_R_OUTER
                or r_outer >= RMAX - 5 or r_outer - r_inner > MAX_BAND_THICK
                or band_ratio > 0.65):
            continue
        score = 255 - float(np.nanmin(prof[band[0]:band[1] + 1]))
        results.append((int(round(cx * out_scale)), int(round(cy * out_scale)),
                        int(round(r_outer * out_scale)),
                        int(round(r_inner * out_scale)), score))
    results.sort(key=lambda t: -t[4])
    dedup = []
    for r1 in results:
        if all(np.hypot(r1[0] - r2[0], r1[1] - r2[1]) >= DEDUP_PX * out_scale
               for r2 in dedup):
            dedup.append(r1)
    return dedup, (time.perf_counter() - t0) * 1e3

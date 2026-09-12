"""【已废弃 · deprecated】设备端黑环检测：整体环带法（160x160 降采样，无圆心修正）。

环定位与环号检测现由 YOLO 模型承担（检测 ring/num + 专用分类 1/2/3）。
本文件仅作算法留档，不再维护；主流程不再调用它。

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
import ctypes
import os
import time

import cv2
import numpy as np

# ── C 加速库（ring_profile_deprecated.so，Zig 交叉编译 riscv64） ──
# numpy 版 _radial_profile/dir_profiles 在 A53 上因多次数组分配极慢
# （dir_profiles ~150ms），C 版一次遍历 ROI 累加（预估 ~2ms）。
# .so 缺失或加载失败时自动退回 numpy 版。
_LIB = None
try:
    _so = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                       'ring_profile_deprecated.so')
    _LIB = ctypes.CDLL(_so)
    _LIB.radial_profile.restype = None
    _LIB.radial_profile.argtypes = [ctypes.c_void_p] * 6 + [ctypes.c_void_p] * 2
    _LIB.dir_profiles.restype = None
    _LIB.dir_profiles.argtypes = [ctypes.c_void_p] * 7 + [ctypes.c_void_p] * 2
except Exception:
    _LIB = None  # fallback numpy


def _radial_profile_c(gray, cx, cy, rmax):
    h, w = gray.shape
    prof = np.zeros(rmax, np.float64)
    counts = np.zeros(rmax, np.int32)
    _LIB.radial_profile(
        gray.ctypes.data_as(ctypes.c_void_p), h, w, cx, cy, rmax,
        prof.ctypes.data_as(ctypes.c_void_p),
        counts.ctypes.data_as(ctypes.c_void_p))
    prof[counts == 0] = np.nan
    return prof


def _dir_profiles_c(gray, cx, cy, rmax, nb):
    h, w = gray.shape
    prof = np.zeros(nb * rmax, np.float64)
    counts = np.zeros(nb * rmax, np.int32)
    _LIB.dir_profiles(
        gray.ctypes.data_as(ctypes.c_void_p), h, w, cx, cy, rmax, nb,
        prof.ctypes.data_as(ctypes.c_void_p),
        counts.ctypes.data_as(ctypes.c_void_p))
    prof[counts == 0] = np.nan
    return prof.reshape(nb, rmax)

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
    if _LIB is not None:
        return _radial_profile_c(gray, cx, cy, rmax)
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


def dir_profiles(gray, cx, cy, rmax=RMAX, nb=20):
    """20 桶方向剖面 prof[θ][r]（桶内像素按半径平均灰度）。

    设备端 160 图单次 numpy ~150ms；C 版（ring_profile_deprecated.so）~2ms。
    """
    if _LIB is not None:
        return _dir_profiles_c(gray, cx, cy, rmax, nb)
    half = rmax + 10
    x0, y0 = max(0, cx - half), max(0, cy - half)
    x1, y1 = min(gray.shape[1], cx + half + 1), min(gray.shape[0], cy + half + 1)
    sub = gray[y0:y1, x0:x1].astype(np.float64)
    sh, sw = sub.shape
    yy, xx = np.mgrid[0:sh, 0:sw]
    d = np.sqrt((xx - (cx - x0)) ** 2 + (yy - (cy - y0)) ** 2)
    r_idx = d.astype(np.int32)
    m = r_idx < rmax
    ang = (np.arctan2(yy - (cy - y0), xx - (cx - x0)) + np.pi) / (2 * np.pi)
    th_idx = (ang * nb).astype(np.int32) % nb
    key = th_idx[m] * rmax + r_idx[m]
    bsum = np.bincount(key, weights=sub[m], minlength=nb * rmax)
    bcnt = np.bincount(key, minlength=nb * rmax)
    prof = np.full((nb, rmax), np.nan)
    ok = bcnt > 0
    prof.flat[ok] = bsum[ok] / bcnt[ok]
    return prof


def _band_in_dir(profile, dark_thr, start_r=8):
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


REFINE_RMAX = 50  # 修正剖面半径：只需第一暗带起点（内圆，一般 <40px），
              # ROI 120x120 vs 全量 160x160，arctan2 像素数 0.56x


def _refine_center(gray, cx, cy):
    """20 桶傅里叶一阶分量修正圆心（1 次迭代 + MAD 剔除）。

    设备端省略修正时圆心偏 3-11px（虚线环 Hough 候选偏差），精度
    不如桌面版。1 次迭代的全量偏移估计即可修正大部分偏差（第二次
    迭代只是微调 <0.5px）。MAD 剔除离群方向（虚线断口/模糊）。
    返回 (cx, cy, 有效方向数)。
    """
    prof = dir_profiles(gray, cx, cy, rmax=REFINE_RMAX)
    core = np.nanmedian(np.nanmedian(prof[:, 2:8], axis=1))
    if not np.isfinite(core) or core < CORE_MIN:
        return cx, cy, 0
    dark_thr = core * ENTER_RATIO
    r_ins, th_ok = [], []
    for k in range(20):
        bands = _band_in_dir(prof[k], dark_thr)
        if bands:
            r_ins.append(bands[0][0])
            th_ok.append(k)
    nv = len(th_ok)
    if nv < 14:
        return cx, cy, nv
    th = np.array(th_ok) * (2 * np.pi / 20)
    r_in = np.array(r_ins, dtype=float)
    med = np.median(r_in)
    mad = np.median(np.abs(r_in - med))
    keep = np.abs(r_in - med) <= max(3 * mad, 6)
    if keep.sum() < 10:
        return cx, cy, nv
    th, r_in = th[keep], r_in[keep]
    dr = r_in - med
    dx = -2.0 * np.mean(dr * np.cos(th))
    dy = -2.0 * np.mean(dr * np.sin(th))
    if np.isfinite(dx) and np.isfinite(dy):
        cx = int(round(cx + dx))
        cy = int(round(cy + dy))
    return cx, cy, nv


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


def detect_ring_group_dev(img_rgb, out_scale=2.0, refine_cache=None):
    """refine_cache: dict，簇网格位置 -> 修正后圆心。环静止时圆心不变，
    修正一次可复用多帧（设备端 20 桶修正 ~150ms/次太贵）；画面移动时
    簇位置变化自动重新修正。"""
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
        key = (cx // 8, cy // 8)  # 8px 网格缓存键（簇位置微动仍命中）
        if refine_cache is not None and key in refine_cache:
            rx, ry = refine_cache[key]
        else:
            rx, ry, nv = _refine_center(gray, cx, cy)  # 20 桶傅里叶修正
            if nv < 14:
                continue
            if refine_cache is not None:
                if len(refine_cache) >= 16:
                    refine_cache.clear()
                refine_cache[key] = (rx, ry)
        prof = _radial_profile(gray, rx, ry)  # 完整剖面定界
        core = np.nanmedian(prof[2:8])
        band = _first_band(prof, core)
        if band is None:
            continue
        cx, cy = rx, ry  # 输出修正后圆心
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

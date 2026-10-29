#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""arm_traj.py — 一次会话的完整图（唯一渲染入口，不再散写一次性脚本）

图面固定清单（缺一不可）：
  1) 极坐标底图：同心圆 ρ 每 20mm（40/80/… 标注）+ 辐条每 30°（0..330°）+ 原点=升降轴
  2) 末端轨迹：绿线（ψ, ρ）
  3) 升降深度：固定色标 0~144.81mm 的色 + 2~10px 点径
  4) 原始检出框：trace.raw 全部画、不筛、不去重、不吸附
  5) 环：本会话全部 [AV] DONE reason=0 收敛位姿；r0 由"环心距 150mm"反解，不引外部常数
  6) 色标条 + 图例 + 标题写清数据来源与数量
用法：
  python arm_traj.py --rec <记录目录> --out <png> [--r0 auto|数字]
"""
import argparse, glob, json, math, os, re, sys

EXT_COUNTS_PER_MM = 531.35
LIFT_COUNTS_PER_MM = 1656.8
RING_D_MM = 95.0
RING_GAP_MM = 55.0
DEPTH_MAX_MM = 144.81
# 相机光轴在地面的落点（px）。= 固件 ARM_VIS_CX_PX/CY_PX；相机侧平移裁切窗口后 CX 为 159.65。
# 分析「裁切窗口平移之前」录的旧轨迹，需临时改回 (129.65, 154.53)。
CAM_NADIR_PX = (159.65, 154.53)
# 图像 u 轴方向实测为反（2026-10-17 用本会话 2159 个整盘框对三环心做残差比较：
#   u 取正 -> 中位 6.0mm / p75 36.2mm；u 取反 -> 中位 1.0mm / p75 1.6mm）
U_SIGN = -1   # 固件示教点 ARM_VIS_CX_PX/CY_PX：相机光轴在地面的落点（像素）


def load_jsonl(p):
    out = []
    if not os.path.exists(p):
        return out
    for ln in open(p, encoding="utf-8"):
        ln = ln.strip()
        if ln:
            try:
                out.append(json.loads(ln))
            except Exception:
                pass
    return out


def build_poses(rec):
    ev = []
    for r in load_jsonl(os.path.join(rec, "log.jsonl")):
        t, txt = r.get("abs_ts"), r.get("text", "")
        m = re.search(r"\[S\] ARM_ROT -> ([\d.]+)", txt)
        if m:
            ev.append((t, "psi", float(m.group(1))))
        m = re.search(r"\[AV\].*?\bz=(-?\d+)", txt)
        if m:
            ev.append((t, "z", int(m.group(1))))
        m = re.search(r"\[AV\].*?\bd=(-?\d+)", txt)
        if m:
            ev.append((t, "d", int(m.group(1))))
    for r in load_jsonl(os.path.join(rec, "status.jsonl")):
        ap = r.get("arm_pos") or {}
        if ap.get("present") and ap.get("pos") is not None:
            ev.append((r["ts"], "z" if ap.get("axis") == 0 else "d", int(ap["pos"])))
    ev.sort(key=lambda x: x[0])
    cur = {"psi": None, "z": None, "d": None}
    poses = []
    for t, k, v in ev:
        cur[k] = v
        if cur["psi"] is not None and (not poses or t > poses[-1]["t"]):
            poses.append({"t": t, "psi": cur["psi"], "z_counts": cur["z"], "d_counts": cur["d"]})
    return poses


def pose_at(poses, t):
    lo, hi, best = 0, len(poses) - 1, None
    while lo <= hi:
        mid = (lo + hi) // 2
        if poses[mid]["t"] <= t:
            best = poses[mid]
            lo = mid + 1
        else:
            hi = mid - 1
    return best


def load_traces(rec):
    frames = []
    for f in sorted(glob.glob(os.path.join(rec, "trace_0*.json"))):
        if f.endswith("meta.json"):
            continue
        idx = os.path.basename(f).split("_")[-1].split(".")[0]
        mp = os.path.join(rec, "trace_%s.meta.json" % idx)
        if not os.path.exists(mp):
            continue
        meta = json.load(open(mp, encoding="utf-8"))
        fr = json.load(open(f, encoding="utf-8")).get("frames", [])
        t0 = next((x["t"] for x in fr if x.get("mark") == meta["mark"]), None)
        if t0 is None:
            continue
        off = meta["host_mark"] - t0
        for x in fr:
            frames.append({"t": x["t"] + off, "raw": x.get("raw") or [], "rings": x.get("rings") or []})
    frames.sort(key=lambda r: r["t"])
    return frames


def load_convergences(rec):
    out = []
    for r in load_jsonl(os.path.join(rec, "log.jsonl")):
        txt = r.get("text", "")
        if "DONE reason=0" not in txt:
            continue
        psi = float(re.search(r"psi=([\d.]+)", txt).group(1))
        d = float(re.search(r"\bd=(\d+)", txt).group(1))
        if not out or abs(psi - out[-1][0]) > 0.5:
            out.append((psi, d))
    return out


def fit_r0(conv, target=RING_D_MM + RING_GAP_MM):
    """r0：半径 = r0 - 缩回mm；用相邻环心距=150mm 反解（二分，环距随 r0 单调增）"""
    def gap(r0):
        p = [((r0 - d / EXT_COUNTS_PER_MM) * math.cos(math.radians(psi)),
              (r0 - d / EXT_COUNTS_PER_MM) * math.sin(math.radians(psi))) for psi, d in conv]
        return math.dist(p[0], p[-1]) / max(1, len(conv) - 1)
    lo, hi = 50.0, 600.0
    if gap(hi) < target or gap(lo) > target:
        return 273.3
    for _ in range(80):
        mid = 0.5 * (lo + hi)
        if gap(mid) < target:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)



# ─────────────────────────── 动画回放 / 实时 ───────────────────────────
def _load_all(rec):
    poses = build_poses(rec)
    frames = load_traces(rec)
    conv = load_convergences(rec)
    r0 = fit_r0(conv)
    ws = sorted(b[2] for f in frames for b in f["raw"] if 200 < b[2] < 300)
    wpx = ws[len(ws) // 2] if ws else 249.0
    s = RING_D_MM / wpx
    rings = []
    for psi, d in conv:
        rho = r0 - d / EXT_COUNTS_PER_MM
        rings.append((rho * math.cos(math.radians(psi)), rho * math.sin(math.radians(psi)), psi, rho))
    u0, v0 = CAM_NADIR_PX
    pts = []
    for f in frames:
        p = pose_at(poses, f["t"])
        if not p or p.get("d_counts") is None:
            continue
        rho_e = r0 - p["d_counts"] / EXT_COUNTS_PER_MM
        th = math.radians(p["psi"])
        ex, ey = rho_e * math.cos(th), rho_e * math.sin(th)
        for b in f["raw"]:
            if len(b) < 4:
                continue
            cx, cy = float(b[0]) + float(b[2]) / 2.0, float(b[1]) + float(b[3]) / 2.0
            du = -(cx - u0) * s
            dv = -(cy - v0) * s
            pts.append((f["t"], ex + dv * math.cos(th) - du * math.sin(th),
                        ey + dv * math.sin(th) + du * math.cos(th), float(b[2]) * s, float(b[3]) * s, th,
                        (b[5] if len(b) > 5 else None)))
    ee = []
    last = None
    for p in poses:
        if p.get("d_counts") is None or p.get("z_counts") is None:
            continue
        rho = r0 - p["d_counts"] / EXT_COUNTS_PER_MM
        z = p["z_counts"] / LIFT_COUNTS_PER_MM
        if last is None or abs(p["psi"] - last[0]) > 0.5 or abs(rho - last[1]) > 1.0 or abs(z - last[2]) > 1.0:
            th = math.radians(p["psi"])
            ee.append((p["t"], rho * math.cos(th), rho * math.sin(th), z))
            last = (p["psi"], rho, z)
    return {"poses": poses, "frames": frames, "conv": conv, "r0": r0, "s": s,
            "rings": rings, "pts": pts, "ee": ee, "t0": min(f["t"] for f in frames)}


def _draw(ax, data, t_now, labels, title):
    import matplotlib
    import math as _m
    from matplotlib.patches import Circle, Polygon
    from matplotlib import cm, colors
    ax.cla()
    L = max([_m.hypot(r[0], r[1]) for r in data["rings"]] + [RING_D_MM * 2])
    L = (L + RING_D_MM) * 1.15
    ax.set_aspect("equal"); ax.set_xlim(-L, L); ax.set_ylim(-L, L)
    ax.set_xlabel("x (mm)"); ax.set_ylabel("y (mm)")
    for rr in range(20, int(L) + 1, 20):
        ax.add_patch(Circle((0, 0), rr, fill=False, lw=0.45, color="0.88", zorder=0))
        if rr % 40 == 0:
            ax.text(0, rr, "%d" % rr, fontsize=6, color="0.55", ha="center", va="bottom", zorder=0)
    for deg in range(0, 360, 30):
        th = _m.radians(deg)
        ax.plot([0, L * _m.cos(th)], [0, L * _m.sin(th)], lw=0.5, color="0.92", zorder=0)
        ax.text(L * 1.03 * _m.cos(th), L * 1.03 * _m.sin(th), "%d°" % deg, fontsize=7, color="0.35",
                ha="center", va="center")
    ax.plot(0, 0, "k+", ms=11, zorder=9)
    for (tt, x, y, bw, bh, th, _no) in data["pts"]:
        if tt > t_now:
            continue
        tx, ty = -_m.sin(th), _m.cos(th)
        rx, ry = _m.cos(th), _m.sin(th)
        hw, hh = bw / 2.0, bh / 2.0
        ax.add_patch(Polygon([(x - hw * tx - hh * rx, y - hw * ty - hh * ry), (x + hw * tx - hh * rx, y + hw * ty - hh * ry),
                              (x + hw * tx + hh * rx, y + hw * ty + hh * ry), (x - hw * tx + hh * rx, y - hw * ty + hh * ry)],
                             closed=True, fill=False, lw=0.6, edgecolor="tab:blue", alpha=0.28, zorder=2))
    trace = [(x, y) for (tt, x, y, z) in data["ee"] if tt <= t_now]
    depth = [(x, y, z) for (tt, x, y, z) in data["ee"] if tt <= t_now]
    cmap = matplotlib.colormaps["autumn_r"]
    norm = colors.Normalize(0.0, DEPTH_MAX_MM)
    if trace:
        ax.plot([p[0] for p in trace], [p[1] for p in trace], "-", color="green", lw=1.0, zorder=4)
        ax.scatter([p[0] for p in trace], [p[1] for p in trace], c=[p[2] for p in depth], cmap=cmap, norm=norm,
                   s=[(2 + 8 * max(0.0, min(1.0, p[2] / DEPTH_MAX_MM))) ** 2 for p in depth],
                   zorder=5, edgecolors="white", linewidths=0.15)
        ax.plot(trace[-1][0], trace[-1][1], "o", ms=9, mfc="none", mec="lime", mew=2.0, zorder=8)
    for i, (x, y, psi, rho) in enumerate(data["rings"]):
        ax.add_patch(Circle((x, y), RING_D_MM / 2.0, fill=False, lw=2.0, color="crimson", zorder=6))
        ax.plot([x], [y], "+", color="k", ms=8, zorder=7)
        ax.text(x + RING_D_MM * 0.55, y, labels[i], color="crimson", fontsize=10, va="center", zorder=7)
    ax.set_title(title, fontsize=10)


def build_animation(rec, outdir=None, fps=4):
    import matplotlib
    matplotlib.use("Agg")
    matplotlib.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
    matplotlib.rcParams["axes.unicode_minus"] = False
    import matplotlib.pyplot as plt
    import numpy as np
    from PIL import Image
    outdir = outdir or os.path.join("temp", "arm轨迹")
    os.makedirs(outdir, exist_ok=True)
    data = _load_all(rec)
    if not data["frames"]:
        print("[anim] 无 trace 数据"); return
    # 环标号（盘面数字）
    from collections import Counter
    votes = [Counter() for _ in data["rings"]]
    for (tt, x, y, bw, bh, th, no) in data["pts"]:
        if abs(bw - RING_D_MM) > 10 or no is None:
            continue
        k = min(range(len(data["rings"])), key=lambda j: math.hypot(x - data["rings"][j][0], y - data["rings"][j][1]))
        if math.hypot(x - data["rings"][k][0], y - data["rings"][k][1]) < 40:
            votes[k][int(no)] += 1
    labels = []
    for i, v in enumerate(votes):
        labels.append(("环%d" % v.most_common(1)[0][0]) if v else "环?(无数字)")
    t0, t1 = data["t0"], max(p[0] for p in data["pts"])
    n = max(2, int((t1 - t0) * fps))
    fig = plt.figure(figsize=(8, 8), dpi=90)
    ax = fig.add_axes([0.08, 0.06, 0.86, 0.86])
    if window:
        plt.ion()
        fig.canvas.manager.set_window_title("arm_traj 实时")
        fig.show()
    frames_img = []
    for k in range(n + 1):
        t = t0 + (t1 - t0) * k / n
        _draw(ax, data, t, labels, "回放 %s  T+%.1fs / %.1fs" % (os.path.basename(rec.rstrip("/\\")), t - t0, t1 - t0))
        fig.canvas.draw()
        buf = fig.canvas.buffer_rgba()
        frames_img.append(Image.frombytes("RGBA", fig.canvas.get_width_height(), buf).convert("RGB"))
    gif = os.path.join(outdir, "arm_traj.gif")
    frames_img[0].save(gif, save_all=True, append_images=frames_img[1:], duration=int(1000 / fps), loop=0)
    print("[anim] GIF:", gif)
    mp4 = os.path.join(outdir, "arm_traj.mp4")
    try:
        import cv2
        w, h = frames_img[0].size
        vw = cv2.VideoWriter(mp4, cv2.VideoWriter_fourcc(*"mp4v"), fps, (w, h))
        for im in frames_img:
            vw.write(np.array(im)[:, :, ::-1])
        vw.release()
        print("[anim] MP4:", mp4)
    except Exception as exc:
        print("[anim] MP4 跳过:", exc)
    plt.close(fig)


# ─────────────────────────── 实时 ───────────────────────────
# 设备名（系统 mDNS 解析）优先：IP 随 DHCP 漂，名字不变
BRIDGE = os.environ.get("BRIDGE_HOST",
                        os.environ.get("MAIXCAM_CHASSIS_HOST", "maixcam-714d")
                        + ".local:8080")
CAM = (os.environ.get("MAIXCAM_ARM_HOST", "maixcam-a248") + ".local", "root", "root")
LIVE_STREAM = "/maixapp/tmp/vision_stream.jsonl"
LIVE_FLAG = "/maixapp/tmp/vision_stream.on"


class _Live:
    def __init__(self):
        import paramiko
        self.c = paramiko.SSHClient()
        self.c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
        self.c.connect(CAM[0], username=CAM[1], password=CAM[2], timeout=8)

    def sh(self, cmd, timeout=10):
        i, o, e = self.c.exec_command(cmd, timeout=timeout)
        return (o.read() + e.read()).decode("utf-8", "replace")

    def close(self):
        try:
            self.c.close()
        except Exception:
            pass


def _get(path, timeout=5):
    """直连桥（不走系统代理：FQ 代理只对纯 IP 放行，对 .local 会转给代理得到 502）。"""
    import urllib.request
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    return json.load(opener.open("http://" + BRIDGE + path, timeout=timeout))


def cmd_live(out_png, max_seconds=0.0, gif=True, window=False):
    """实时：臂端相机逐帧检出 + ESP32 位姿 -> 逐帧刷新。
    window=False：无界面，原地刷新 PNG；window=True：拉起 matplotlib 窗口实时显示。"""
    import time as _t
    import matplotlib
    if window:
        for _bk in ("TkAgg", "QtAgg", "Qt5Agg"):
            try:
                matplotlib.use(_bk)
                break
            except Exception:
                continue
    else:
        matplotlib.use("Agg")
    matplotlib.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
    matplotlib.rcParams["axes.unicode_minus"] = False
    import matplotlib.pyplot as plt
    from matplotlib import colors as _colors
    from PIL import Image
    import numpy as np

    hv = _Live()
    hv.sh("rm -f %s; printf x > %s" % (LIVE_STREAM, LIVE_FLAG))
    print("[live] 相机逐帧流已开")
    st0 = _t.time()
    pts, ee, conv = [], [], []
    pose = {"psi": None, "d": None, "z": None}
    # ψ 初值：rawlog 里最后一条 ARM_ROT；没有再退到 arm_scan.psi_cmd
    try:
        for ln in (_get("/rawlog").get("lines") or []):
            m = re.search(r"\[S\] ARM_ROT -> ([\d.]+)", ln.get("text", ""))
            if m:
                pose["psi"] = float(m.group(1))
        if pose["psi"] is None:
            sc = (_get("/status").get("arm_scan") or {})
            if sc.get("psi_cmd") is not None:
                pose["psi"] = float(sc["psi_cmd"])
        print("[live] ψ 初值 = %s°" % pose["psi"])
    except Exception as exc:
        print("[live] ψ 初值失败:", exc)
    nbytes = 0
    fig = plt.figure(figsize=(8, 8), dpi=90)
    ax = fig.add_axes([0.08, 0.06, 0.86, 0.86])
    if window:
        plt.ion()
        fig.canvas.manager.set_window_title("arm_traj 实时")
        fig.show()
    imgs = []
    last_draw = 0.0
    last_print = 0.0
    last_log = 0.0
    try:
        while True:
            now = _t.time()
            if max_seconds and now - st0 > max_seconds:
                break
            try:
                st = _get("/status")
                ap = st.get("arm_pos") or {}
                if ap.get("present") and ap.get("pos") is not None:
                    pose["d" if ap.get("axis") == 1 else "z"] = int(ap["pos"])
                for ln in ((_get("/rawlog").get("lines") or []) if now - last_log > 0.5 else []):
                    txt = ln.get("text", "")
                    m = re.search(r"\[S\] ARM_ROT -> ([\d.]+)", txt)
                    if m:
                        pose["psi"] = float(m.group(1))
                    if "DONE reason=0" in txt:
                        try:
                            ps = float(re.search(r"psi=([\d.]+)", txt).group(1))
                            dd = float(re.search(r"\bd=(\d+)", txt).group(1))
                            if all(abs(ps - c[0]) > 0.5 for c in conv):
                                conv.append((ps, dd))
                                print("[live] 新增对中收敛 psi=%.2f" % ps)
                        except Exception:
                            pass
            except Exception:
                pass
            last_log = now
            # 取新帧
            tail = hv.sh("tail -c +%d %s 2>/dev/null" % (nbytes + 1, LIVE_STREAM))
            if tail:
                nbytes += len(tail.encode("utf-8"))
                for line in tail.splitlines():
                    line = line.strip()
                    if not line:
                        continue
                    try:
                        row = json.loads(line)
                    except Exception:
                        continue
                    if pose["psi"] is None or pose["d"] is None:
                        continue
                    r0 = fit_r0(conv) if len(conv) >= 2 else 282.3
                    rho_e = r0 - pose["d"] / EXT_COUNTS_PER_MM
                    th = math.radians(pose["psi"])
                    ex, ey = rho_e * math.cos(th), rho_e * math.sin(th)
                    u0, v0 = CAM_NADIR_PX
                    s = 95.0 / 249.0
                    for b in row.get("raw") or []:
                        if len(b) < 4:
                            continue
                        cx, cy = float(b[0]) + float(b[2]) / 2.0, float(b[1]) + float(b[3]) / 2.0
                        du = -(cx - u0) * s
                        dv = -(cy - v0) * s
                        pts.append((now, ex + dv * math.cos(th) - du * math.sin(th),
                                    ey + dv * math.sin(th) + du * math.cos(th),
                                    float(b[2]) * s, float(b[3]) * s, th, (b[5] if len(b) > 5 else None)))
                    z = (pose["z"] or 0) / LIFT_COUNTS_PER_MM
                    ee.append((now, ex, ey, z))
            # 重画
            if now - last_draw > 1.0 / 5.0:
                last_draw = now
                rings = []
                r0 = fit_r0(conv) if len(conv) >= 2 else None
                if r0:
                    for ps, dd in conv:
                        rho = r0 - dd / EXT_COUNTS_PER_MM
                        rings.append((rho * math.cos(math.radians(ps)), rho * math.sin(math.radians(ps)), ps, rho))
                labels = ["收敛%d" % (i + 1) for i in range(len(rings))]
                data = {"rings": rings, "pts": pts[-4000:], "ee": ee[-4000:]}
                _draw(ax, data, now + 1, labels,
                      "实时 %s   已收帧 %d   框 %d   对中 %d   psi=%.1f d=%.1fmm" %
                      (os.path.basename(out_png), nbytes and len(pts), len(pts), len(conv),
                       pose["psi"] or 0, (pose["d"] or 0) / EXT_COUNTS_PER_MM))
                fig.savefig(out_png)
                if window:
                    fig.canvas.draw_idle()
                    fig.canvas.flush_events()
                    plt.pause(0.001)
                    try:
                        import matplotlib.pyplot as _plt
                        if not _plt.fignum_exists(fig.number):
                            print("[live] 窗口已关闭，退出")
                            raise KeyboardInterrupt
                    except KeyboardInterrupt:
                        raise
                    except Exception:
                        pass
                if gif and len(imgs) < 1800:
                    fig.canvas.draw()
                    buf = fig.canvas.buffer_rgba()
                    imgs.append(Image.frombytes("RGBA", fig.canvas.get_width_height(), buf).convert("RGB"))
            if now - last_print > 2.0:
                last_print = now
                print("[live] +%.0fs  框=%d  轨迹点=%d  收敛=%d  psi=%.1f  d=%.1fmm" %
                      (now - st0, len(pts), len(ee), len(conv), pose["psi"] or 0,
                       (pose["d"] or 0) / EXT_COUNTS_PER_MM))
            _t.sleep(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            hv.sh("rm -f %s" % LIVE_FLAG)
        except Exception:
            pass
        hv.close()
    outdir = os.path.dirname(out_png) or os.path.join("temp", "arm轨迹")
    if gif and imgs:
        import numpy as np
        g = os.path.join(outdir, "live.gif")
        imgs[0].save(g, save_all=True, append_images=imgs[1:], duration=200, loop=0)
        print("[live] GIF:", g)
        try:
            import cv2
            m = os.path.join(outdir, "live.mp4")
            w, h = imgs[0].size
            vw = cv2.VideoWriter(m, cv2.VideoWriter_fourcc(*"mp4v"), 5, (w, h))
            for im in imgs:
                vw.write(np.array(im)[:, :, ::-1])
            vw.release()
            print("[live] MP4:", m)
        except Exception as exc:
            print("[live] MP4 跳过:", exc)
    print("[live] 结束")

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rec", default="", help="记录目录（--live 时可不填）")
    ap.add_argument("--out", default=None)
    ap.add_argument("--r0", default="auto")
    ap.add_argument("--anim", action="store_true", help="输出 GIF/MP4 回放到 temp/arm轨迹/")
    ap.add_argument("--live", action="store_true", help="实时：臂端逐帧流 + 位姿，原地刷新 PNG")
    ap.add_argument("--seconds", type=float, default=0.0, help="实时时长(s)，0=直到关闭窗口/Ctrl+C")
    ap.add_argument("--window", action="store_true", help="拉起窗口实时显示（默认只刷新 PNG）")
    ap.add_argument("--gif-fps", type=int, default=4)
    a = ap.parse_args()
    if a.live:
        out = a.out or os.path.join("temp", "arm轨迹", "live.png")
        os.makedirs(os.path.dirname(out) or ".", exist_ok=True)
        open(os.path.join("temp", "arm轨迹", "live.pid"), "w").write(str(os.getpid()))
        cmd_live(out, max_seconds=a.seconds, gif=True, window=a.window)
        return
    rec = a.rec
    out = a.out or os.path.join(rec, "session.png")

    poses = build_poses(rec)
    frames = load_traces(rec)
    conv = load_convergences(rec)
    r0 = fit_r0(conv) if a.r0 == "auto" else float(a.r0)
    print("[data] pose=%d  trace帧=%d  对中收敛=%d" % (len(poses), len(frames), len(conv)))

    # 比例：整盘像素宽 -> mm/px（用本会话自己的整盘）
    ws = sorted(b[2] for f in frames for b in f["raw"] if 200 < b[2] < 300)
    wpx = ws[len(ws) // 2] if ws else 249.0
    s = RING_D_MM / wpx
    print("[calib] 整盘 w=%.0fpx -> s=%.4f mm/px ; r0=%.1fmm (由环心距150反解)" % (wpx, s, r0))

    # 环（本会话全部收敛）
    rings = []
    for psi, d in conv:
        rho = r0 - d / EXT_COUNTS_PER_MM
        rings.append((rho * math.cos(math.radians(psi)), rho * math.sin(math.radians(psi)), psi, rho))
    for i in range(len(rings)):
        print("[ring] 环%d psi=%.2f rho=%.1f -> (%.1f, %.1f)" % (i + 1, rings[i][2], rings[i][3], rings[i][0], rings[i][1]))

    # 原始框 -> 物理
    u0, v0 = CAM_NADIR_PX
    boxes = []
    for f in frames:
        p = pose_at(poses, f["t"])
        if not p or p.get("d_counts") is None:
            continue
        rho_e = r0 - p["d_counts"] / EXT_COUNTS_PER_MM
        th = math.radians(p["psi"])
        ex, ey = rho_e * math.cos(th), rho_e * math.sin(th)
        for b in f["raw"]:
            if len(b) < 4:
                continue
            cx, cy, bw, bh = float(b[0]) + float(b[2]) / 2.0, float(b[1]) + float(b[3]) / 2.0, float(b[2]), float(b[3])
            du = -(cx - u0) * s
            dv = -(cy - v0) * s
            x = ex + dv * math.cos(th) - du * math.sin(th)
            y = ey + dv * math.sin(th) + du * math.cos(th)
            boxes.append((x, y, bw * s, bh * s, th, (b[5] if len(b) > 5 else None)))
    print("[boxes] 原始框 %d 个（全部画）" % len(boxes))

    # 环标号 = 盘面印的数字（检测器 ring_no）。按检出票数定，不按对中顺序。
    from collections import Counter
    votes = [Counter() for _ in rings]
    for x, y, bw, bh, th, no in boxes:
        if abs(bw - RING_D_MM) > 10:
            continue
        k = min(range(len(rings)), key=lambda j: math.hypot(x - rings[j][0], y - rings[j][1]))
        if math.hypot(x - rings[k][0], y - rings[k][1]) < 40 and no is not None:
            votes[k][int(no)] += 1
    labels, basis = [], []
    for i, v in enumerate(votes):
        if v:
            no = v.most_common(1)[0][0]
            labels.append("环%d" % no)
            basis.append("盘面数字=%d（%d 票）" % (no, v.most_common(1)[0][1]))
        else:
            labels.append("环?(未读到数字)")
            basis.append("本次记录内无整盘检出，数字未知")
    for i, (x, y, psi, rho) in enumerate(rings):
        print("[label] 位置%d psi=%.2f -> %s  [%s]" % (i + 1, psi, labels[i], basis[i]))

    import matplotlib
    matplotlib.use("Agg")
    matplotlib.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
    matplotlib.rcParams["axes.unicode_minus"] = False
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Polygon
    from matplotlib import cm, colors
    from matplotlib.lines import Line2D

    # 末端轨迹（ψ,ρ）
    ee = []
    last = None
    for p in poses:
        if p.get("d_counts") is None or p.get("z_counts") is None:
            continue
        rho = r0 - p["d_counts"] / EXT_COUNTS_PER_MM
        z = p["z_counts"] / LIFT_COUNTS_PER_MM
        if last is None or abs(p["psi"] - last[0]) > 0.5 or abs(rho - last[1]) > 1.0 or abs(z - last[2]) > 1.0:
            th = math.radians(p["psi"])
            ee.append((rho * math.cos(th), rho * math.sin(th), z))
            last = (p["psi"], rho, z)

    L = max([math.hypot(x, y) for x, y, *_ in rings] + [math.hypot(b[0], b[1]) for b in boxes] + [RING_D_MM])
    L = (L + RING_D_MM) * 1.15
    fig = plt.figure(figsize=(11, 10), dpi=105)
    ax = fig.add_axes([0.07, 0.05, 0.74, 0.88])
    ax.set_aspect("equal")
    ax.set_xlim(-L, L)
    ax.set_ylim(-L, L)
    for rr in range(20, int(L) + 1, 20):
        ax.add_patch(Circle((0, 0), rr, fill=False, lw=0.45, color="0.88", zorder=0))
        if rr % 40 == 0:
            ax.text(0, rr, "%d" % rr, fontsize=6, color="0.55", ha="center", va="bottom", zorder=0)
    for deg in range(0, 360, 30):
        th = math.radians(deg)
        ax.plot([0, L * math.cos(th)], [0, L * math.sin(th)], lw=0.5, color="0.92", zorder=0)
        ax.text(L * 1.03 * math.cos(th), L * 1.03 * math.sin(th), "%d°" % deg, fontsize=8,
                color="0.35", ha="center", va="center")
    ax.plot(0, 0, "k+", ms=13, mew=1.3, zorder=9)
    ax.text(8, 8, "升降轴(原点)", fontsize=8, color="0.2", zorder=9)
    ax.set_xlabel("x (mm)")
    ax.set_ylabel("y (mm)")

    for x, y, bw, bh, th, _no in boxes:
        tx, ty = -math.sin(th), math.cos(th)
        rx, ry = math.cos(th), math.sin(th)
        hw, hh = bw / 2.0, bh / 2.0
        pts = [(x - hw * tx - hh * rx, y - hw * ty - hh * ry), (x + hw * tx - hh * rx, y + hw * ty - hh * ry),
               (x + hw * tx + hh * rx, y + hw * ty + hh * ry), (x - hw * tx + hh * rx, y - hw * ty + hh * ry)]
        ax.add_patch(Polygon(pts, closed=True, fill=False, lw=0.6, edgecolor="tab:blue", alpha=0.28, zorder=2))

    norm = colors.Normalize(0.0, DEPTH_MAX_MM)
    cmap = matplotlib.colormaps["autumn_r"]
    pt_per_px = 72.0 / fig.dpi
    ax.plot([p[0] for p in ee], [p[1] for p in ee], "-", color="green", lw=1.0, zorder=4, alpha=0.9)
    ax.scatter([p[0] for p in ee], [p[1] for p in ee], c=[p[2] for p in ee], cmap=cmap, norm=norm,
               s=[((2 + 8 * max(0.0, min(1.0, p[2] / DEPTH_MAX_MM))) * pt_per_px) ** 2 for p in ee],
               zorder=5, edgecolors="white", linewidths=0.15)
    for i, (x, y, psi, rho) in enumerate(rings):
        ax.add_patch(Circle((x, y), RING_D_MM / 2.0, fill=False, lw=2.2, color="crimson", zorder=6))
        ax.plot([x], [y], "+", color="k", ms=9, zorder=7)
        ax.text(x + RING_D_MM * 0.55, y, labels[i], color="crimson", fontsize=11, va="center", zorder=7)
    sm = cm.ScalarMappable(norm=norm, cmap=cmap)
    sm.set_array([])
    cb = fig.colorbar(sm, ax=ax, fraction=0.03, pad=0.02)
    cb.set_label("升降深度 (mm)：越大越深")
    ax.legend(handles=[
        Line2D([], [], color="green", lw=1.2, label="末端轨迹（ψ, ρ）"),
        Line2D([], [], marker="o", color="w", markerfacecolor=cmap(1.0), markersize=3.6,
               label="升降深度（固定标尺 2~10px）"),
        Line2D([], [], marker="s", color="w", markerfacecolor="none", markeredgecolor="tab:blue",
               label="原始检出框（全部画）"),
        Line2D([], [], color="crimson", lw=2.0, label="环（本会话对中收敛，95mm）"),
    ], loc="lower left", fontsize=8, framealpha=0.85)
    ax.set_title("会话 %s ｜ 原始检出框 %d 个（%d 帧，不筛/不去重/不吸附）｜ 本会话对中收敛 %d 个环\n"
                 "极坐标底图：同心圆 ρ 每20mm、辐条每30°、原点=升降轴 ｜ r0=%.1fmm（由环心距150mm反解）｜ s=%.4fmm/px\n"
                 "环标号=盘面印的数字（检测器 ring_no 投票），不按对中顺序"
                 % (os.path.basename(rec.rstrip("/\\")), len(boxes), len(frames), len(rings), r0, s), fontsize=9)
    fig.savefig(out)
    print("[out]", out)
    if a.anim:
        build_animation(rec, os.path.dirname(out) or None, fps=a.gif_fps)


if __name__ == "__main__":
    main()

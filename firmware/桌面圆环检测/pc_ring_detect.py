#!/usr/bin/env python3
"""桌面圆环检测：连 MaixCAM 图传拉流，实时检测黑环外圆/内圆并画框。

检测场景：白色圆心 + 黑白相间圆环（看作一个整体） + 白色背景。
算法（ring_detector_deprecated.py，已废弃留档）：
  1. HoughCircles 粗定位圆心（参数对齐参考脚本
     zongchengxu20250724chusai.py 的 run_sehuanyuanxin2：
     GaussianBlur(3,3,0), dp=1, minDist=30, param1=50, param2=30）
  2. 候选聚类 + 20 桶傅里叶一阶迭代修正圆心（虚线环候选圆心可偏
     15-20px，实测必须修正）
  3. 环形平均剖面，白心亮度作参照（画面内归一化），滞后扫描找暗带，
     内部亮隙（虚线断口等）合并
  4. 内圆 = 白心外第一段暗带起点，外圆 = 第一段暗带末端
     —— 环带是整体，就是白心外的第一段暗；背景（即使画面里有暗区）
        在环带外侧，是第二段暗带，天然排除

输出经 jitter_filter.JitterFilter 滤波：3 帧中值（静止纹丝不动、
缩放 1 帧跟随）+ 突变剔除（虚检保持上一帧）+ 3 帧确认新环。

用法:
  python pc_ring_detect.py                    # 窗口显示 + 检测
  python pc_ring_detect.py --seconds 0        # 一直跑，直到关窗
  python pc_ring_detect.py --no-show          # 纯统计，不弹窗
"""
import argparse
import asyncio
import os
import statistics
import threading
import time

import cv2
import numpy as np
import websockets

from mxt1_protocol import (FRAME_REQUEST, PULL_SUBPROTOCOL, clock_sync,
                           unpack_frame)
from ring_detector_deprecated import detect_ring_group
from jitter_filter import JitterFilter
from tk_viewer import TkViewer

_tk_viewer = None  # 窗口模式下由 __main__ 初始化

# 图传相机地址：环境变量优先，默认走设备名（系统 mDNS 解析），IP 漂了也不用改。
# 连的是图传 app，不是底盘/臂端那两块相机。
DEFAULT_HOST = (os.environ.get("MAIXCAM_STREAM_HOST", "maixcam-stream") + ".local")


async def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default=DEFAULT_HOST)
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
                rings = jitter.update(all_rings)  # 突变剔除 + 中值滤波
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
    ap.add_argument("--host", default=DEFAULT_HOST)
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

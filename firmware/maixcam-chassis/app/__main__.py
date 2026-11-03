# -*- coding: utf-8 -*-
"""底盘调试桥 —— 顶层组装与主循环。

启动：桥（串口线程）→ 屏幕面板 → HTTP 线程 → 主循环（刷界面 + 判退出）。
退出：屏幕退出按钮 / launcher 退出请求（app.need_exit）/ SIGTERM / Ctrl+C。
清理：关界面 → 停 HTTP → 关串口，保证下次启动还能重新打开串口。
"""

import os
import signal
import threading
import time

from . import params
from . import qr_scan
from . import routine as routine_mod
from .bridge import Bridge
from .flash import FlashManager
from .httpd import make_server
from .ui import Panel


def main():
    print("[app] %s v%s 启动（HTTP %s:%d，串口 %s @%d）" % (
        params.APP_NAME, params.APP_VERSION, params.HTTP_BIND, params.HTTP_PORT,
        " ".join(params.SERIAL_GLOBS), params.SERIAL_BAUD), flush=True)

    bridge = Bridge()
    bridge.start()

    flash = FlashManager(bridge)

    # 序列执行器只建一次：屏幕面板（一键启动）与 HTTP（POST /run）共用同一个实例 ——
    # 面板按钮走的就是赛时唯一执行链；「是否已有序列在跑」的判据对两条入口完全一致。
    routine = routine_mod.Routine()
    # ⚠ 顺序有讲究（2026-11-03 实机定案）：**先开相机并常驻，再初始化显示**。
    #   原因：SG2002 的 VI/ISP/VPSS/VO 是同一条 mmf 管线、共用 VB 池；
    #   "先显示、后开相机"时，扫码那一刻的 ISP/VI 初始化会把 VO 顶掉（屏幕黑，
    #   而 display.show() 仍返回 ERR_NONE，检测不到）。相机常驻后不再反复开关，
    #   也就不会再有第二次重配。开不起来不阻塞启动（界面照常跑，扫码时再试）。
    try:
        qr_scan.open_camera()
        print("[app] 二维码相机已常驻（先于显示初始化）", flush=True)
    except Exception as exc:
        print("[app] 二维码相机预开失败（界面照常启动，扫码时重试）：%r" % (exc,),
              flush=True)
    panel = Panel(bridge, flash, routine)
    panel.setup()

    srv = None
    try:
        srv = make_server(bridge, panel, flash, routine)
    except Exception as exc:
        # 8080 被占（例如同机上另一个服务在跑）时不要把整个 app 拖死，界面照常显示并说明原因
        print("[app] HTTP 监听失败（%d 被占用？）：%r" % (params.HTTP_PORT, exc), flush=True)
        bridge.log("HTTP 端口 %d 监听失败：%r" % (params.HTTP_PORT, exc))
    if srv is not None:
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        print("[app] HTTP 已监听 %s:%d" % (params.HTTP_BIND, params.HTTP_PORT), flush=True)

    exiting = {"flag": False}

    def _shutdown():
        """一次性清理：关界面 → 停 HTTP → 关串口（保证下次启动还能重新打开端口）。"""
        panel.teardown()
        if srv is not None:
            try:
                srv.shutdown()
                srv.server_close()
            except Exception:
                pass
        qr_scan.close_camera()
        bridge.stop()
        print("[app] 已退出", flush=True)

    def _on_signal(signum, _frame):
        # 必须有兜底：主循环若卡住（曾因锁死），只置标志会让进程带着串口赖着不走，
        # 变成"两个桥抢一个 /dev/ttyACM0"的鬼故事。信号处理器直接硬退出。
        print("[app] 收到信号 %d，退出" % signum, flush=True)
        try:
            _shutdown()
        finally:
            os._exit(0)

    for sig in (signal.SIGTERM, signal.SIGINT):
        try:
            signal.signal(sig, _on_signal)
        except Exception:
            pass

    # 主循环节拍 = 触控采样率（UI_LOOP_S）：按钮要一碰就应，不能等 1/UI_FPS=0.5s 才读一次触控。
    # 重绘频率仍由面板自己按页节流：启动页 START_MIN_PERIOD_MS / 调试页 UI_MIN_PERIOD_MS。
    period = params.UI_LOOP_S
    try:
        while not exiting["flag"] and not panel.need_exit():
            t0 = time.time()
            panel.step()
            rest = period - (time.time() - t0)
            if rest > 0:
                time.sleep(rest)
    except KeyboardInterrupt:
        print("[app] Ctrl+C，退出中", flush=True)
    finally:
        _shutdown()


if __name__ == "__main__":
    main()

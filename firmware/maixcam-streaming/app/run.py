"""Top-level app for pure JPEG streaming (no on-device detection)."""

import time as _time

from fw import Runtime
from . import params
from .cam_ws_stream import CamWsStream


def _have_maix():
    try:
        import maix      # noqa: F401
        return True
    except ImportError:
        return False


def build_runtime():
    """构建纯图传 Runtime：只挂 CamWsStream。"""
    on_maix = _have_maix()
    rt = Runtime()

    if on_maix:
        rt.add(CamWsStream(
            width=params.STREAM_WIDTH, height=params.STREAM_HEIGHT,
            port=params.WS_STREAM_PORT,
            jpeg_quality=params.WS_JPEG_QUALITY,
            show_display=getattr(params, 'SHOW_DISPLAY', True),
            wifi_power_save=getattr(params, 'WIFI_POWER_SAVE', None),
            defer_frame_packing=getattr(
                params, 'DEFER_FRAME_PACKING', False)),
            rate_hz=params.STREAM_FPS)
    return rt


def main():
    on_maix = _have_maix()
    if on_maix:
        print("[app] Maix detected, WS/JPEG streaming (PC 端检测)", flush=True)
        mode = "real"
    else:
        print("[app] desktop mode (no streaming)", flush=True)
        mode = "desktop"

    rt = build_runtime()
    print("[app] %s + CamWsStream(target~30fps, scheduler<=%dHz)" % (
        mode, params.STREAM_FPS), flush=True)

    # 主循环：等待退出信号（实机: app.need_exit / SIGTERM / 桌面: Ctrl+C）
    # SIGTERM 处理关键：deploy.py 的 stop_app 发 SIGTERM。若不捕获，Python 默认
    # 直接终止进程，不执行 finally 的 rt.stop() -> 组件 teardown 不跑 -> 相机/venc
    # 等硬件资源不释放 -> 下个进程 mmf/venc 初始化失败。捕获后走正常 teardown。
    import signal
    exiting = {"flag": False}
    def _on_sigterm(signum, frame):
        print("[app] 收到 SIGTERM，优雅关闭", flush=True)
        exiting["flag"] = True
    signal.signal(signal.SIGTERM, _on_sigterm)

    rt.start()
    try:
        if on_maix:
            from maix import app as maix_app
        while True:
            _time.sleep(0.5)
            if exiting["flag"]:
                break
            if on_maix and maix_app.need_exit():
                print("[app] 退出按钮点击，优雅关闭", flush=True)
                break
    except KeyboardInterrupt:
        print("[app] Ctrl+C，退出中", flush=True)
    finally:
        rt.stop()


if __name__ == "__main__":
    main()

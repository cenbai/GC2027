"""圆环检测 app 的顶层组装：只挂 DetectOnly 一个组件。

DetectOnly 自己开相机 -> V4 两级检测（YOLO ring/ball/num + 分类读环号）
-> 画框上屏。不推流、不发 UART；检测结果由后续需求再接出去。
"""

import time as _time

from fw import Runtime
from . import params
from .detect_stream import DetectOnly


def _have_maix():
    try:
        import maix      # noqa: F401
        return True
    except ImportError:
        return False


def build_runtime():
    """构建 Runtime：设备上挂 DetectOnly；桌面无 maix 时返回空 Runtime。"""
    on_maix = _have_maix()
    rt = Runtime()

    if on_maix:
        rt.add(DetectOnly(
            width=params.CAM_WIDTH, height=params.CAM_HEIGHT,
            show_display=params.SHOW_DISPLAY),
            rate_hz=params.STREAM_FPS)
    return rt


def main():
    on_maix = _have_maix()
    if on_maix:
        print("[app] Maix detected, V4 两级环检测", flush=True)
        mode = "real"
    else:
        print("[app] desktop mode (无 maix，空转)", flush=True)
        mode = "desktop"

    rt = build_runtime()
    print("[app] %s + DetectOnly(设备端 V4 检测, 无推流, scheduler<=%dHz)" % (
        mode, params.STREAM_FPS), flush=True)

    # 主循环：等待退出信号（实机: app.need_exit / SIGTERM / 桌面: Ctrl+C）
    # SIGTERM 处理关键：deploy.py 的 stop_app 发 SIGTERM。若不捕获，Python 默认
    # 直接终止进程，不执行 finally 的 rt.stop() -> 组件 teardown 不跑 -> 相机
    # 等硬件资源不释放 -> 下个进程 mmf/camera 初始化失败。捕获后走正常 teardown。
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

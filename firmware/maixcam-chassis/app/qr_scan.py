# -*- coding: utf-8 -*-
"""底盘相机二维码识别：只在二维码站、任务码尚未取得时使用。

约束（命题第 6/7 页）：
- 二维码板 A4、场内垂直安装、位置随机；二维码 80x80mm；
- 机器人必须自行移动到板前读取，不能用手工输入替代赛时扫码。
本模块只取图中二维码 payload，随后交给 TaskCode.parse 校验；识别/校验失败继续
取下一帧，不设累计时间或次数失败门。相机打开失败会持续尝试，只有显式 stop
或应用退出才结束。
"""
import time

from .task_code import TaskCode, TaskCodeError


# 常驻相机：VI 与 VO 在 mmf 里互相影响 —— 实机 2026-11-03 实测，**先开显示、后开相机**时，
# 扫码一开始的 48 行 ISP/VI 初始化就把 VO 顶掉，屏幕变黑而 show() 仍返回 ERR_NONE。
# 所以改成：进程启动时先开相机（warmup），显示后初始化；扫码复用同一个相机，不再开关。
_CAM = {"cam": None}


def open_camera(width=640, height=480):
    """打开（或复用）常驻相机。必须在 display 初始化**之前**调用一次。"""
    if _CAM["cam"] is not None:
        return _CAM["cam"]
    from maix import camera
    _CAM["cam"] = camera.Camera(width, height)
    return _CAM["cam"]


def close_camera():
    cam = _CAM.get("cam")
    _CAM["cam"] = None
    if cam is not None:
        try:
            cam.close()
        except Exception:
            pass


class QRScanStopped(Exception):
    pass


class QRUnavailable(Exception):
    pass


def _payload_text(value):
    if isinstance(value, bytes):
        try:
            value = value.decode("utf-8")
        except Exception:
            value = value.decode("latin-1", errors="replace")
    return str(value).replace("\x00", "").strip()


def scan_task_code(on_status=None, stop=None):
    """阻塞扫描直到得到一个合法任务码。

    on_status(text)：给桥屏幕/事件日志显示当前扫码状态；
    stop()：返回 True 时退出（STOP/应用退出）；识别失败不返回，继续扫。
    返回 TaskCode（已通过 TaskCode.parse）。
    """
    try:
        from maix import camera
    except Exception as exc:
        raise QRUnavailable("MaixPy 没有 camera 模块：%r" % (exc,))

    last_status = ""
    last_note = 0.0

    def note(text):
        nonlocal last_status, last_note
        now = time.monotonic()
        if text != last_status or now - last_note >= 2.0:
            last_status, last_note = text, now
            if on_status:
                try:
                    on_status(text)
                except Exception:
                    pass

    try:
        while True:
            if stop and stop():
                raise QRScanStopped("二维码扫描被 STOP/退出中止")
            try:
                cam = open_camera()          # 常驻相机：不再每次扫码开关（开关会顶掉显示）
                img = cam.read()
            except Exception as exc:
                note("二维码取帧失败，重开相机：%r" % (exc,))
                close_camera()
                time.sleep(0.5)
                continue
            try:
                codes = img.find_qrcodes()
            except Exception as exc:
                note("find_qrcodes 不可用：%r" % (exc,))
                time.sleep(0.5)
                continue
            for qr in codes or ():
                try:
                    text = _payload_text(qr.payload())
                except Exception:
                    continue
                if not text:
                    continue
                try:
                    task = TaskCode.parse(text)
                except TaskCodeError as exc:
                    note("二维码内容非法：%s（%s）" % (text, exc))
                    continue
                note("二维码已识别：%s" % task.text)
                return task
            note("等待二维码")
            time.sleep(0.01)
    finally:
        # 故意不关相机：常驻到进程结束。关掉再开会重新走一遍 ISP/VI 初始化，
        # 那一步正是把 VO 顶黑的动作（2026-11-03 实机）。
        pass

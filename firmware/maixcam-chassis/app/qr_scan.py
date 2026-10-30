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

    cam = None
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
            if cam is None:
                try:
                    cam = camera.Camera(640, 480)
                    note("二维码相机已打开，等待二维码")
                except Exception as exc:
                    note("二维码相机不可用，重试：%r" % (exc,))
                    time.sleep(1.0)
                    continue
            try:
                img = cam.read()
            except Exception as exc:
                note("二维码取帧失败，重开相机：%r" % (exc,))
                try:
                    cam.close()
                except Exception:
                    pass
                cam = None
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
        if cam is not None:
            try:
                cam.close()
            except Exception:
                pass

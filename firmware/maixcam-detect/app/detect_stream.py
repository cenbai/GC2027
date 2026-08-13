"""设备端纯检测：相机读帧 -> 黑环检测 -> 画框 -> 屏幕显示（无推流）。

maix.image.to_bytes() 直接返回 RGB888 原始像素（零拷贝转 numpy），
检测在 160x160 降采样空间跑（设备端 A53 全尺寸 numpy 太慢），
结果放大回相机分辨率后用 image.draw_circle 画框。
"""
import time

import numpy as np

from fw import Component
from . import params
from .jitter_filter import JitterFilter
from .ring_detector import detect_ring_group_dev


class DetectOnly(Component):
    """纯检测组件：不需要 WS 推流，检测结果画框后直接屏幕显示。"""

    def __init__(self, width=320, height=320, show_display=True):
        self._w = int(width)
        self._h = int(height)
        self._show_display = bool(show_display)
        self._cam = None
        self._disp = None
        self._im = None
        self._detect_ms = 0.0
        self._detect_n = 0
        self._last_log = 0.0
        self._jitter = JitterFilter()
        self._refine_cache = {}  # 圆心修正缓存（静止复用，移动重算）
        self._touch_ts = None
        self._touch_was_pressed = False
        self._disp_w = self._disp_h = 0

    # 退出按钮区域（图像坐标系 320x320，左上角）
    BTN_X, BTN_Y, BTN_W, BTN_H = 5, 5, 70, 30

    def setup(self, bus):
        from maix import camera, display, image, touchscreen
        self._im = image
        self._cam = camera.Camera(self._w, self._h, image.Format.FMT_RGB888)
        if self._show_display:
            self._disp = display.Display()
            self._disp_w = self._disp.width()
            self._disp_h = self._disp.height()
        else:
            self._disp_w = self._disp_h = 0
        try:
            self._touch_ts = touchscreen.TouchScreen()
            print(f"[detect] touchscreen OK (disp {self._disp_w}x{self._disp_h})",
                  flush=True)
        except Exception as exc:
            print(f"[detect] touchscreen 初始化失败: {exc!r}", flush=True)
            self._touch_ts = None
        self._touch_was_pressed = False
        self._touch_debug = False

    def step(self, bus):
        if self._cam is None:
            return
        img = self._cam.read()
        if img is None:
            return
        t0 = time.monotonic()
        try:
            raw = np.frombuffer(img.to_bytes(), np.uint8).reshape(
                img.height(), img.width(), 3)
            rings, ms = detect_ring_group_dev(raw, refine_cache=self._refine_cache)
            rings = self._jitter.update(rings)  # 3 帧中值 + 突变剔除
            self._detect_ms = ms
            self._detect_n = len(rings)
            # draw_circle 的 color 需要 maix.image.Color + FMT_RGB888
            # （Color 默认 FMT_GRAYSCALE，只取 ch1，实测 (0,255,0) 画成全黑）
            green = self._im.Color(0, 255, 0, format=self._im.Format.FMT_RGB888)
            red = self._im.Color(255, 0, 0, format=self._im.Format.FMT_RGB888)
            for (cx, cy, ro, ri, score) in rings:
                img.draw_circle(cx, cy, ro, green, 2)   # 外圆
                img.draw_circle(cx, cy, ri, green, 1)   # 内圆
                img.draw_circle(cx, cy, 2, red, -1)     # 圆心
        except Exception as exc:
            print(f"[detect] 检测失败: {exc!r}", flush=True)
            self._detect_ms = -1
        # 退出按钮（参考 Steel_ball：左上角红框 + 退出文字）
        img.draw_rect(self.BTN_X, self.BTN_Y, self.BTN_W, self.BTN_H,
                      self._im.COLOR_RED, 2)
        img.draw_string(self.BTN_X + 6, self.BTN_Y + 6, "退出",
                        self._im.COLOR_RED, scale=1.2)
        self._check_touch()
        if self._disp is not None:
            try:
                self._disp.show(img)
            except Exception:
                pass
        now = time.monotonic()
        if now - self._last_log >= 2.0:
            rings_info = [(cx, cy, ro, ri) for (cx, cy, ro, ri, s) in rings]
            print(f"[detect] {self._detect_ms:.0f}ms 环={rings_info}",
                  flush=True)
            self._last_log = now

    def _check_touch(self):
        """检测触控释放，在退出按钮区域内则设退出标志（优雅关闭）。"""
        if self._touch_ts is None or self._disp_w == 0:
            return
        try:
            if not self._touch_ts.available(0):
                return
            x, y, pressed = self._touch_ts.read()
            if pressed and not self._touch_debug:
                print(f"[detect] touch x={x} y={y} pressed={pressed}", flush=True)
                self._touch_debug = True
            if pressed:
                self._touch_was_pressed = True
            elif self._touch_was_pressed:
                self._touch_was_pressed = False
                # 触控坐标（屏幕）-> 图像坐标
                ix = int(x * self._w / self._disp_w)
                iy = int(y * self._h / self._disp_h)
                print(f"[detect] release ({ix},{iy}) btn=({self.BTN_X},{self.BTN_Y},{self.BTN_W},{self.BTN_H})", flush=True)
                if (self.BTN_X <= ix <= self.BTN_X + self.BTN_W
                        and self.BTN_Y <= iy <= self.BTN_Y + self.BTN_H):
                    print("[detect] 退出按钮点击", flush=True)
                    from maix import app as maix_app
                    maix_app.set_exit_flag(True)
        except Exception:
            pass

    def teardown(self, bus):
        self._cam = None
        self._disp = None

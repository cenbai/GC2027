"""设备端圆环检测：相机读帧 -> V4 两级检测（YOLO ring/ball/num + 读环号）
-> 画框 + 环号 -> 屏幕显示（无推流）。

模型直接吃 maix.image.Image，不再需要 to_bytes() 转 numpy（旧霍夫路径的
开销），检测耗时见 params，实测两级 ~21ms/帧。
"""
import os
import time

from fw import Component
from . import params
from .jitter_filter import JitterFilter
from .ring_detector_v4 import RingDigitDetector


class DetectOnly(Component):
    """纯检测组件：不需要 WS 推流，检测结果画框后直接屏幕显示。"""

    def __init__(self, width=320, height=320, show_display=True):
        self._w = int(width)
        self._h = int(height)
        self._show_display = bool(show_display)
        self._cam = None
        self._disp = None
        self._im = None
        self._detector = RingDigitDetector(
            dual_buff=params.DET_DUAL_BUFF,
            conf_th=params.DET_CONF_TH,
            iou_th=params.DET_IOU_TH,
            assoc_frac=params.DET_ASSOC_FRAC,
            inner_ratio=params.DET_INNER_RATIO)
        self._detect_ms = 0.0
        self._detect_n = 0
        self._last_log = 0.0
        self._jitter = JitterFilter()
        self._touch_ts = None
        self._touch_was_pressed = False
        self._touch_debug = False
        self._disp_w = self._disp_h = 0

    # 退出按钮区域（图像坐标系 320x320，左上角）
    BTN_X, BTN_Y, BTN_W, BTN_H = 5, 5, 70, 30

    # 屏幕上的中文（"退出" 按钮）需要显式加载中文字体：MaixPy 内置字体只有
    # ASCII，不加载时中文被画成 "?????"。字体缺失不影响检测，降级即可。
    CJK_FONT = "/maixapp/share/font/SourceHanSansCN-Regular.otf"

    def _load_font(self):
        try:
            if not os.path.isfile(self.CJK_FONT):
                print("[detect] 中文字体缺失，界面文字将不可读: %s" % self.CJK_FONT,
                      flush=True)
                return
            self._im.load_font("cjk", self.CJK_FONT, size=20)
            self._im.set_default_font("cjk")
            print("[detect] 中文字体已加载", flush=True)
        except Exception as exc:
            print("[detect] 中文字体加载失败: %r" % (exc,), flush=True)

    def setup(self, bus):
        from maix import camera, display, image, touchscreen
        self._im = image
        self._load_font()
        if params.DETECT_ENABLE:
            # 模型加载失败不阻断整个 app：退化成纯画面预览，并在日志里说清楚。
            try:
                t0 = time.monotonic()
                self._detector.load()
                print("[detect] V4 模型加载完成 %.2fs labels=%s" % (
                    time.monotonic() - t0, self._detector.labels), flush=True)
            except Exception as exc:
                print("[detect] V4 模型加载失败，退化为纯预览: %r" % (exc,),
                      flush=True)
                self._detector = None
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
        rings = []
        if self._detector is not None:
            try:
                rings, ms = self._detector.detect(img)
                rings = self._jitter.update(rings)  # 几何中值 + 环号投票
                self._detect_ms = ms
                self._detect_n = len(rings)
                # draw_circle 的 color 需要 maix.image.Color + FMT_RGB888
                # （Color 默认 FMT_GRAYSCALE，只取 ch1，实测 (0,255,0) 画成全黑）
                green = self._im.Color(0, 255, 0, format=self._im.Format.FMT_RGB888)
                red = self._im.Color(255, 0, 0, format=self._im.Format.FMT_RGB888)
                yellow = self._im.Color(255, 255, 0,
                                        format=self._im.Format.FMT_RGB888)
                for (cx, cy, ro, ri, score, ring_no) in rings:
                    img.draw_circle(cx, cy, ro, green, 2)   # 外圆
                    img.draw_circle(cx, cy, ri, green, 1)   # 内圆（估计）
                    img.draw_circle(cx, cy, 2, red, -1)     # 圆心
                    if ring_no is not None:
                        # 环贴着画面边缘时 cx+ro 会出界被裁掉，夹回可视区
                        tx = min(max(0, cx + ro + 2), self._w - 26)
                        ty = min(max(0, cy - 8), self._h - 26)
                        img.draw_string(tx, ty, str(ring_no), yellow, scale=1.2)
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
            info = [(cx, cy, ro, no) for (cx, cy, ro, ri, s, no) in rings]
            print(f"[detect] {self._detect_ms:.0f}ms 环(cx,cy,ro,环号)={info}",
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

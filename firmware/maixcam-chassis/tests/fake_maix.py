# -*- coding: utf-8 -*-
"""主机侧 fake maix 模块（PIL 后端）：只为桥屏幕面板的主机回归提供最小可用替身。

装到 sys.modules 之后 `from maix import image, display, touchscreen, app` 就能在 PC 上跑起来
（设备独有依赖 maix/cv2 只在板端存在，主机回归不能因此缺席）。

实现取舍（为什么是 PIL 而不是纯字节数组）：
  · 桥的启动页把 45px 标签渲染成位图再旋转，"字宽放不放得下 160px 方块"是本次的验收点，
    必须真的排版测量 ⇒ 用本机 CJK 字体（微软雅黑/黑体，与设备上的思源黑体同属 1em/字）按
    请求字号渲染，量的宽度与板端同量级；
  · display 记录最后一帧，测试可落盘 PNG 用肉眼核对布局与文字方向。

与设备行为的差距（不要在别处把它当设备规格用）：draw_string 的基线/字距、抗锯齿细节、
触控驱动的采样时序。这里只保证"几何/颜色/尺寸/像素坐标"这一层一致。

依赖：Pillow（python -m pip install pillow）。
"""

import os
import sys
import types
import tempfile

from PIL import Image as _PILImage
from PIL import ImageDraw as _PILDraw
from PIL import ImageFont as _PILFont

SCREEN_W, SCREEN_H = 640, 480

_FONT_CANDIDATES = (
    r"C:\Windows\Fonts\msyh.ttc",          # 微软雅黑
    r"C:\Windows\Fonts\simhei.ttf",        # 黑体
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
    "/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc",
)

_FONT_SIZE = {}          # 字体名 → 字号（image.load_font 登记）
_FONT_CACHE = {}         # 字号 → PIL font
_DEFAULT_FONT = [""]


def _pil_font(size):
    size = max(6, int(round(size)))
    got = _FONT_CACHE.get(size)
    if got is not None:
        return got
    font = None
    for path in _FONT_CANDIDATES:
        if os.path.isfile(path):
            try:
                font = _PILFont.truetype(path, size)
                break
            except Exception:
                font = None
    if font is None:
        font = _PILFont.load_default()
    _FONT_CACHE[size] = font
    return font


class Size:
    def __init__(self, w, h):
        self._w, self._h = int(w), int(h)

    def width(self):
        return self._w

    def height(self):
        return self._h

    def __getitem__(self, i):
        return (self._w, self._h)[i]

    def __str__(self):
        return "Size(%d, %d)" % (self._w, self._h)


class Format:
    FMT_RGB888 = "rgb888"
    FMT_RGBA8888 = "rgba8888"
    FMT_GRAYSCALE = "gray"


class Color:
    def __init__(self, r=0, g=0, b=0, a=255, fmt=None):
        # 设备上 Color(r,g,b) 会命中灰度重载（实测），真彩色一律走 from_rgb
        self.r, self.g, self.b, self.a = int(r), int(g), int(b), int(a)

    @classmethod
    def from_rgb(cls, r, g, b):
        return cls(r, g, b)

    def __iter__(self):
        return iter((self.r, self.g, self.b))

    def __getitem__(self, i):
        return (self.r, self.g, self.b)[i]

    def __repr__(self):
        return "Color(%d,%d,%d)" % (self.r, self.g, self.b)


COLOR_WHITE = Color(255, 255, 255)
COLOR_BLACK = Color(0, 0, 0)
COLOR_RED = Color(255, 0, 0)
COLOR_GREEN = Color(0, 255, 0)
COLOR_BLUE = Color(0, 0, 255)
COLOR_YELLOW = Color(255, 255, 0)


def _rgb(color):
    if isinstance(color, Color):
        return (color.r, color.g, color.b)
    return tuple(int(v) for v in color)[:3]


def _font_size_of(name):
    return _FONT_SIZE.get(name or _DEFAULT_FONT[0], 16)


def load_font(name, path, size=16):
    """登记"字体名 → 字号"；path 在主机上通常不存在，这里只记字号。"""
    _FONT_SIZE[name] = int(size)
    _FONT_CACHE.clear()
    return 0


def set_default_font(name):
    _DEFAULT_FONT[0] = name
    return 0


def string_size(string, scale=1, thickness=1, font=""):
    size = _font_size_of(font) * float(scale)
    f = _pil_font(size)
    try:
        w = f.getlength(string)
    except Exception:
        w = len(string) * size
    try:
        ascent, descent = f.getmetrics()
        h = ascent + descent
    except Exception:
        h = int(size * 1.35)
    return Size(max(1, int(round(w))), max(1, int(h)))


class Image:
    """最小 Image：矩形/线/贴图/文字 + to_bytes/from_bytes/cv2image + save。"""

    def __init__(self, width=0, height=0, format=None):
        self._w, self._h = max(1, int(width)), max(1, int(height))
        self._fmt = format
        self._pil = _PILImage.new("RGB", (self._w, self._h), (0, 0, 0))
        self._draw = _PILDraw.Draw(self._pil)

    # ── 属性 ──
    def width(self, w=-1):
        return self._w

    def height(self, h=-1):
        return self._h

    def format(self):
        return self._fmt

    # ── 绘制 ──
    def draw_rect(self, x, y, w, h, color, thickness=1):
        x, y, w, h = int(x), int(y), int(w), int(h)
        if w <= 0 or h <= 0:
            return
        rgb = _rgb(color)
        if thickness is None:
            thickness = 1
        if int(thickness) < 0:
            self._draw.rectangle([x, y, x + w - 1, y + h - 1], fill=rgb)
        else:
            self._draw.rectangle([x, y, x + w - 1, y + h - 1], outline=rgb,
                                 width=max(1, int(thickness)))

    def draw_line(self, x1, y1, x2, y2, color, thickness=1):
        self._draw.line([int(x1), int(y1), int(x2), int(y2)], fill=_rgb(color),
                        width=max(1, int(thickness)))

    def draw_string(self, x, y, text, color, font="", wrap=False, scale=1.0, thickness=1):
        size = _font_size_of(font) * float(scale)
        self._draw.text((int(x), int(y)), text, fill=_rgb(color), font=_pil_font(size))

    def draw_image(self, x, y, img, x_scale=1.0, y_scale=1.0):
        if img is None:
            return
        self._pil.paste(img._pil, (int(x), int(y)))

    # ── 字节互转 ──
    def to_bytes(self):
        return self._pil.tobytes()

    def rotate(self, angle, width=-1, height=-1, method=None):
        """与 maix 同语义：angle 为**逆时针**角度，90/270 自动交换宽高（PIL expand）。

        另外**复刻设备实测行为**：板端 rotate 出来的图最外 1px 是黑的（纯色图上 (0,0)
        读回 0）。复刻它，才能让 rotate_cw(img, bg) 的擦边修复在主机回归里被真正验证。
        """
        ang = float(angle) % 360.0
        pil = self._pil.rotate(ang, expand=True)
        out = Image(pil.width, pil.height, self._fmt)
        out._pil = pil
        out._draw = _PILDraw.Draw(out._pil)
        out._draw.rectangle([0, 0, out._w - 1, out._h - 1], outline=(0, 0, 0))
        return out

    def get_pixel(self, x, y):
        """板端返回 List[int] 且打包序为 0xBBGGRR（实测）；这里对齐同一口径。"""
        r, g, b = self._pil.getpixel((int(x), int(y)))[:3]
        return [(int(b) << 16) | (int(g) << 8) | int(r)]

    def save(self, path):
        self._pil.save(path)
        return 0

    def copy(self):
        out = Image(self._w, self._h, self._fmt)
        out._pil = self._pil.copy()
        out._draw = _PILDraw.Draw(out._pil)
        return out


def from_bytes(width, height, format, data, copy=True):
    img = Image(width, height, format)
    img._pil = _PILImage.frombytes("RGB", (int(width), int(height)), bytes(data))
    img._draw = _PILDraw.Draw(img._pil)
    return img


def cv2image(array, bgr=True, copy=True):
    img = Image(array.shape[1], array.shape[0], Format.FMT_RGB888)
    img._pil = _PILImage.fromarray(array, "RGB")
    img._draw = _PILDraw.Draw(img._pil)
    return img


def image2cv(img, ensure_bgr=True, copy=True):
    import numpy as np
    return np.array(img._pil)


# ── display ───────────────────────────────────────────────
class Display:
    last = None          # 最近一帧（测试用来落盘/取像素）

    def __init__(self, width=-1, height=-1, format=None, device="", open=True):
        pass

    def width(self):
        return SCREEN_W

    def height(self):
        return SCREEN_H

    def show(self, img, fit=None):
        Display.last = img
        return 0


# ── touchscreen ───────────────────────────────────────────
class TouchScreen:
    """事件队列：[(x, y, pressed), ...]，测试按顺序塞"按下/松开"。"""

    queue = []

    def __init__(self, *a, **k):
        pass

    def available(self, timeout=0):
        return len(TouchScreen.queue) > 0

    def read(self):
        if not TouchScreen.queue:
            return (0, 0, False)
        return TouchScreen.queue.pop(0)


# ── maix.app ──────────────────────────────────────────────
_EXIT = {"flag": False}
TMP_DIR = tempfile.mkdtemp(prefix="fake_maix_")


def get_tmp_path():
    return TMP_DIR


def set_exit_flag(v):
    _EXIT["flag"] = bool(v)


def need_exit():
    return _EXIT["flag"]


def reset():
    """测试间复位：清触控队列/退出标志/最后一帧/字体登记。"""
    TouchScreen.queue = []
    _EXIT["flag"] = False
    Display.last = None
    _FONT_SIZE.clear()
    _FONT_CACHE.clear()
    _DEFAULT_FONT[0] = ""


def install():
    """把 fake maix 装进 sys.modules，返回 image 模块（测试里直接取用）。"""
    maix = types.ModuleType("maix")
    image_mod = types.ModuleType("maix.image")
    for name, val in (("Image", Image), ("Color", Color), ("Format", Format), ("Size", Size),
                      ("load_font", load_font), ("set_default_font", set_default_font),
                      ("string_size", string_size), ("from_bytes", from_bytes),
                      ("cv2image", cv2image), ("image2cv", image2cv),
                      ("COLOR_WHITE", COLOR_WHITE), ("COLOR_BLACK", COLOR_BLACK),
                      ("COLOR_RED", COLOR_RED), ("COLOR_GREEN", COLOR_GREEN),
                      ("COLOR_BLUE", COLOR_BLUE), ("COLOR_YELLOW", COLOR_YELLOW)):
        setattr(image_mod, name, val)
    display_mod = types.ModuleType("maix.display")
    display_mod.Display = Display
    touch_mod = types.ModuleType("maix.touchscreen")
    touch_mod.TouchScreen = TouchScreen
    app_mod = types.ModuleType("maix.app")
    app_mod.get_tmp_path = get_tmp_path
    app_mod.set_exit_flag = set_exit_flag
    app_mod.need_exit = need_exit

    maix.image = image_mod
    maix.display = display_mod
    maix.touchscreen = touch_mod
    maix.app = app_mod
    sys.modules["maix"] = maix
    sys.modules["maix.image"] = image_mod
    sys.modules["maix.display"] = display_mod
    sys.modules["maix.touchscreen"] = touch_mod
    sys.modules["maix.app"] = app_mod
    return image_mod

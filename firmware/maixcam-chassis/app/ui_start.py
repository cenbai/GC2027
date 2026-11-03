# -*- coding: utf-8 -*-
"""一键启动页（桥的默认页）：右侧三格方块 + 左侧整块红色启动键。

规格（布局/配色常量在 params.py）：右侧自上而下三个正方形 —— 浅蓝"启停区1"、浅蓝"启停区2"
（选中的变蓝）、绿色"debug"；剩余空间（左侧整块）= 红色"一键启动"；文字 45px、顺时针
旋转 90°；本页不提供退出按钮（退出按钮只在调试页，见 app/ui.py）。

**实机事实（2026-11-03 在 maixcam-714d 上逐条探针实测，别再按文档猜）**：
  · `Image.rotate(angle)` 存在，但**角度是逆时针**（docstring 原文 "anti-clock wise"）；
    顺时针 90° 要用 `rotate(270)`，90°/270° 且未显式给 width/height 时自动交换长宽。
  · `image.Color(r, g, b)` 在这版 MaixPy 上**不当真彩色用**：Color(255,0,0) 画出来是白色、
    Color(10,20,30) 是灰度 10 —— 它命中灰度重载。要真彩色只能 `Color.from_rgb(r,g,b)`
    或 `COLOR_*` 常量（本模块统一走 rgb()）。
  · `image.from_bytes` 直接拒收（"data_size not match image content size"），所以不做
    "字节搬运式旋转"；`get_pixel` 读回的是打包整数且**通道序为 0xBBGGRR**。
  · `draw_rect(..., -1)` 是填充、`draw_image(x, y, img)` 是原位拷贝（都可用）。

**为什么整页只做位图 blit**：MaixCAM 单核，draw_string 是纯软件光栅（实测中文 ~0.7ms/字），
调试页一帧 ≈570ms；启动页要"一碰就亮"，所以四个标签在首帧各渲染一次 → rotate(270) →
缓存，之后每帧只做 4 次 draw_image，一帧降到几十毫秒量级（同一块核要留给串口 reader 收 ACK）。

**旋转自检**：prepare() 用 3×2 已知位图过一遍"画→转→读回"，逐像素确认"左上白点跑到右上"
（= 顺时针），顺带定出该版本对应的角度（90 还是 270）；转不了就如实降级为水平标签
（仍按 fit 长度等比缩小，方块布局不变），日志写明原因。
"""

from . import params

try:
    from maix import image
except Exception:                       # 桌面/无 maix：模块可导入，但绘制函数不可用
    image = None

PAGE_START = "start"
PAGE_DEBUG = "debug"

# 标签位图缓存：键含 (文字, 前景, 背景, 可用长度, 旋转是否可用)，
# 选择状态变化只换背景色 → 各缓存一份，点按切换时不再重渲染。
_CACHE = {}
_CACHE_MAX = 32
_MEASURE_CACHE = {}
_MEASURE_CACHE_MAX = 256
_LABEL_PAD = 2
_ROT_OK = [True]
_ROT_WHY = [""]
_ROT_ANGLE = [270]      # 顺时针 90° 对应的 rotate() 角度（逆时针语义 ⇒ 270；prepare() 实测定）


def rgb(r, g, b):
    """真彩色构造。

    ⚠ 不要用 image.Color(r, g, b)：该版本 MaixPy 把它绑到灰度重载（实测 Color(255,0,0)=白、
    Color(10,20,30)=灰度 10），整屏颜色会全变灰。from_rgb 不可用时才退回 5 参数形式。
    """
    if image is None:
        return (int(r), int(g), int(b))
    try:
        return image.Color.from_rgb(int(r), int(g), int(b))
    except Exception:
        try:
            return image.Color(int(r), int(g), int(b), 1.0, image.Format.FMT_RGB888)
        except Exception:
            return image.Color(int(r), int(g), int(b))


# ── 布局 / 命中 ────────────────────────────────────────────
def layout(w, h):
    """启动页几何：右列宽 = 正方形边长 = min(START_BTN_SIDE, 屏高/3)，剩余 = 左侧整块。

    按实际屏幕算（不写死 640×480）：三格始终是正方形且正好铺满屏高，红块拿剩下的全部。
    记录屏上别处被改尺寸时，本页自动跟着变，不会出现"红块压住按钮"的错位。
    """
    side = int(min(params.START_BTN_SIDE, max(24, h // 2)))
    col_x = w - side
    return {
        "side": side,
        "col_x": col_x,
        "zone": (col_x, 0, side, side),
        "debug": (col_x, side, side, side),
        "start": (0, 0, col_x, h),
    }


def hit(ix, iy, w, h):
    """触点 → 按钮名（'zone'/'debug'/'start'）或 None。图像坐标系入参。"""
    lay = layout(w, h)
    for name in ("zone", "debug"):
        x, y, bw, bh = lay[name]
        if x <= ix < x + bw and y <= iy < y + bh:
            return name
    x, y, bw, bh = lay["start"]
    if x <= ix < x + bw and y <= iy < y + bh:
        return "start"
    return None


# ── 文本度量 / 标签位图（含旋转）────────────────────────────
def _measure(text, font, scale=1.0):
    """返回 (宽, 高)，带缓存。

    image.string_size 在板上实测 ~33ms/次（见 ui.py 的事故注释），而状态行裁剪是二分查找
    （一次 8 次求宽 ≈ 260ms）。本页只量 5 个固定标签 + 少量状态行，缓存后重复求宽为 0。
    """
    key = (text, font or "", round(float(scale), 3))
    got = _MEASURE_CACHE.get(key)
    if got is not None:
        return got
    got = _measure_uncached(text, font, scale)
    if len(_MEASURE_CACHE) >= _MEASURE_CACHE_MAX:
        _MEASURE_CACHE.clear()
    _MEASURE_CACHE[key] = got
    return got


def _measure_uncached(text, font, scale=1.0):
    try:
        sz = image.string_size(text, scale=scale, thickness=-1, font=font)
        try:
            return int(sz.width()), int(sz.height())
        except Exception:
            return int(sz[0]), int(sz[1])
    except Exception:
        # 没有 maix（桌面）时的兜底：中文按 1em、ASCII 按 0.55em 估，只用于布局自检
        size = params.FONT_BIG_SIZE if font == params.FONT_BIG else params.FONT_BODY_SIZE
        wsum = 0.0
        for ch in text:
            wsum += size if ord(ch) > 0x2E80 else size * 0.55
        return int(wsum * scale), int(size * 1.3 * scale)


def rotate_cw(img, bg=None):
    """顺时针 90°（板上 rotate 是逆时针 ⇒ 用 _ROT_ANGLE）。不可用时原样返回 —— 调用方按横排布局。

    ⚠ 板上实测：`rotate()` 出来的图**外圈 1px 是黑的**（纯色图旋转后 (0,0) 读回 0），
    贴出去就是一条黑边（实机上看像给「启停区」加了下划线）。所以传了 bg 就把最外 1px
    按底色重画一遍 —— 标签位图四周本来有 _LABEL_PAD(2px) 留白，擦 1px 不会切到字形。
    """
    if image is None or not _ROT_OK[0] or img is None:
        return img
    try:
        out = img.rotate(_ROT_ANGLE[0])
    except Exception as exc:
        _ROT_OK[0] = False
        _ROT_WHY[0] = repr(exc)
        return img
    if bg is not None:
        try:
            out.draw_rect(0, 0, out.width(), out.height(), rgb(*bg), 1)
        except Exception:
            pass
    return out


def _render_label(text, fg, bg, fit_px):
    """把一个标签渲染成"底色=按钮底色"的位图并顺时针旋转 90°。

    底色与按钮同色 ⇒ 贴上去看不出位图边界（板上 draw_image 是原位拷贝，不做透明混合，
    所以位图必须自带底色）。超宽时按比例缩小**绘制**（draw_string 的 scale），字体仍按
    params.FONT_BIG_SIZE=45px 加载：规格要的是 45px 字号，缩只在字体实际更宽时救急。
    """
    scale = 1.0
    tw, th = _measure(text, params.FONT_BIG)
    fit = max(16, int(fit_px))
    if not _ROT_OK[0]:
        # 降级横排：标签长轴落在方块宽度方向，再收 20% 留边（正常竖排不需要）
        fit = max(16, int(fit * 0.8))
    if tw > fit:
        scale = max(0.2, fit / float(tw))
        tw, th = _measure(text, params.FONT_BIG, scale)
    iw = max(8, int(tw) + 2 * _LABEL_PAD)
    ih = max(8, int(th) + 2 * _LABEL_PAD)
    src = image.Image(iw, ih, image.Format.FMT_RGB888)
    src.draw_rect(0, 0, iw, ih, rgb(*bg), -1)
    src.draw_string(_LABEL_PAD, _LABEL_PAD, text, rgb(*fg),
                    font=params.FONT_BIG, scale=scale, wrap=False)
    return rotate_cw(src, bg)


def label(text, fg, bg, fit_px):
    """带缓存的标签位图（首帧渲染，之后每次点击只换缓存键）。"""
    key = (text, tuple(fg), tuple(bg), int(fit_px), bool(_ROT_OK[0]))
    got = _CACHE.get(key)
    if got is not None:
        return got
    if image is None:
        return None
    if len(_CACHE) >= _CACHE_MAX:
        _CACHE.clear()
    img = _render_label(text, fg, bg, fit_px)
    _CACHE[key] = img
    return img


def _render_stack(items, bg, max_w, max_h, gap):
    """多行文本块（**每行可不同字号/颜色**）：逐行水平居中 → 整块顺时针旋转 90°。

    items = [(text, color, font), ...]；旋转后源宽变高、源高变宽，所以 max_w/max_h 说的是
    **旋转后**的可用空间；不够大时按同一比例缩小绘制（字体仍按传入字号加载，不偷偷换）。
    """
    items = [(t, c, f, int(b)) for (t, c, f, b) in items]
    sizes = [_measure(t, f) for t, _c, f, _b in items]
    gap = max(0, int(gap))
    src_w = max(w for w, _h in sizes)
    src_h = sum(h for _w, h in sizes) + gap * (len(items) - 1)
    if _ROT_OK[0]:
        dest_w, dest_h = src_h + 2 * _LABEL_PAD, src_w + 2 * _LABEL_PAD
    else:
        dest_w, dest_h = src_w + 2 * _LABEL_PAD, src_h + 2 * _LABEL_PAD
    scale = min(1.0, float(max(8, max_w)) / max(1, dest_w),
                float(max(8, max_h)) / max(1, dest_h))
    if scale < 1.0:
        sizes = [_measure(t, f, scale) for t, _c, f, _b in items]
        gap = int(round(gap * scale))
        src_w = max(w for w, _h in sizes)
        src_h = sum(h for _w, h in sizes) + gap * (len(items) - 1)
    iw = max(8, int(src_w) + 2 * _LABEL_PAD)
    ih = max(8, int(src_h) + 2 * _LABEL_PAD)
    canvas = image.Image(iw, ih, image.Format.FMT_RGB888)
    canvas.draw_rect(0, 0, iw, ih, rgb(*bg), -1)
    y = _LABEL_PAD
    for (text, color, font, bold), (tw, th) in zip(items, sizes):
        tx = _LABEL_PAD + (int(src_w) - int(tw)) // 2
        # 伪粗体：板上只有 SourceHanSansCN-Regular 一个字重（实测 thickness=1/2/3 墨量完全
        # 一致，改不了字重），所以用同一字形多向错位叠加加粗；该半径按「接近 600 的观感」
        # 整定，将来换成真正的 SemiBold 字体文件时置 0 即可。
        offsets = ((0, 0),) if bold <= 0 else (
            (0, 0), (bold, 0), (-bold, 0), (0, bold), (0, -bold))
        for dx, dy in offsets:
            canvas.draw_string(tx + dx, y + dy, text, rgb(*color),
                               font=font, scale=scale, wrap=False)
        y += int(th) + gap
    return rotate_cw(canvas, bg)


def label_stack(items, bg, max_w, max_h, gap):
    """多行标签位图（带缓存）；渲染失败返回 None（页面照画，不因一个标签崩掉整页）。"""
    items = tuple((t, tuple(c), f, int(b)) for t, c, f, b in items)
    gap = int(gap)
    key = ("S", items, tuple(bg), int(max_w), int(max_h), gap, bool(_ROT_OK[0]))
    got = _CACHE.get(key)
    if got is not None:
        return got
    if image is None:
        return None
    try:
        img = _render_stack(items, bg, max_w, max_h, gap)
    except Exception as exc:
        print("[ui] 多行标签渲染失败：%r" % (exc,), flush=True)
        img = None
    if len(_CACHE) >= _CACHE_MAX:
        _CACHE.clear()
    _CACHE[key] = img
    return img


def zone_label(zone, max_w, max_h):
    """启停区切换键标签：两行居中 —— 「启停区」35px（深色）/ 当前启停区数字 90px（红色）。"""
    zone = 2 if int(zone) == 2 else 1
    items = ((params.START_ZONE_PREFIX, params.START_TEXT_DARK, params.FONT_ZONE_TEXT, 0),
             (str(zone), params.START_COLOR_ZONE_DIGIT, params.FONT_ZONE_DIGIT,
              params.START_ZONE_DIGIT_BOLD))
    return label_stack(items, params.START_COLOR_ZONE_IDLE, max_w, max_h,
                       params.START_ZONE_LINE_GAP)


def small_label(text, fg, bg, font=None):
    """单行小字（默认 16px）顺时针旋转 90°，带缓存；重绘失败返回 None。

    用途：跑完全程后在「一键/启动」字形**上方**标本次用时（16px）。
    """
    font = font or params.FONT_SMALL
    key = ("S16", text, tuple(fg), tuple(bg), font, bool(_ROT_OK[0]))
    got = _CACHE.get(key)
    if got is not None:
        return got
    if image is None:
        return None
    try:
        tw, th = _measure(text, font)
        iw = max(8, int(tw) + 2 * _LABEL_PAD)
        ih = max(8, int(th) + 2 * _LABEL_PAD)
        canvas = image.Image(iw, ih, image.Format.FMT_RGB888)
        canvas.draw_rect(0, 0, iw, ih, rgb(*bg), -1)
        canvas.draw_string(_LABEL_PAD, _LABEL_PAD, text, rgb(*fg), font=font, wrap=False)
        img = rotate_cw(canvas, bg)
    except Exception as exc:
        print("[ui] 小字渲染失败：%r" % (exc,), flush=True)
        img = None
    if len(_CACHE) >= _CACHE_MAX:
        _CACHE.clear()
    _CACHE[key] = img
    return img


def label_lines(lines, fg, bg, font, max_w, max_h, gap=None):
    """同字号多行标签（红块「一键/启动」用）：等价于 label_stack 的等字号封装。"""
    gap = params.START_LABEL_START_GAP if gap is None else int(gap)
    return label_stack(tuple((t, fg, font, 0) for t in lines), bg, max_w, max_h, gap)


def prepare():
    """启动页自检：软件旋转是否真的可用 + 顺时针对应哪个角度。返回 (ok, 原因)。

    ⚠ 为什么必须自检：`rotate()` 是逆时针、"90/270 自动换宽高"这些行为随 MaixPy 版本变，
    静态推断不了；用 3×2 的已知位图过一遍"画→转→读回"，逐像素确认左上白点落到右上
    （顺时针），顺带把该版本的角度定下来；转不过就降级（横排、等比缩小）并如实打日志。
    """
    if image is None:
        _ROT_WHY[0] = "无 maix.image"
        return (False, _ROT_WHY[0])
    _ROT_OK[0] = True
    _CACHE.clear()
    _MEASURE_CACHE.clear()
    last = None
    # ⚠ 探针画布必须够大：实测 3×2 这种极小图 rotate 出来是全黑（板端实现的小图坑），
    #   12×8 起就正常 —— 用 40×24 + 左上 8×8 白块，按象限判方向，不比单个像素。
    for ang in (270, 90):          # 先试逆时针 270（= 顺时针 90°），再试 90（个别版本语义相反）
        try:
            src = image.Image(40, 24, image.Format.FMT_RGB888)
            src.draw_rect(0, 0, 40, 24, image.COLOR_BLACK, -1)
            src.draw_rect(0, 0, 8, 8, image.COLOR_WHITE, -1)      # 左上角白块
            rot = src.rotate(ang)
            if (rot.width(), rot.height()) != (24, 40):
                raise RuntimeError("rotate(%d) 尺寸 %dx%d ≠ 24x40"
                                   % (ang, rot.width(), rot.height()))
            w2, h2 = rot.width(), rot.height()

            def _ink(x0, x1, y0, y1):
                for yy in range(y0, y1):
                    for xx in range(x0, x1):
                        if tuple(rot.get_pixel(xx, yy))[0] != 0:
                            return True
                return False

            # 顺时针：左上白块 → 右上象限；逆时针则会跑到左下象限
            if not (_ink(w2 // 2, w2, 0, h2 // 2) and not _ink(0, w2 // 2, h2 // 2, h2)):
                raise RuntimeError("rotate(%d) 不是顺时针（白块不在右上象限）" % (ang,))
            _ROT_ANGLE[0] = ang
            _ROT_WHY[0] = ""
            return (True, "")
        except Exception as exc:
            last = exc
    _ROT_OK[0] = False
    _ROT_WHY[0] = repr(last)
    return (False, _ROT_WHY[0])


# ── 绘制 ──────────────────────────────────────────────────
def _fill(img, rect, color):
    x, y, w, h = rect
    img.draw_rect(x, y, w, h, rgb(*color), -1)


def _border(img, rect, color, thickness=None):
    x, y, w, h = rect
    img.draw_rect(x, y, w, h, rgb(*color),
                  params.START_BTN_BORDER if thickness is None else thickness)


def _blit_center(img, rect, sub):
    if sub is None:
        return
    x, y, w, h = rect
    img.draw_image(x + (w - sub.width()) // 2, y + (h - sub.height()) // 2, sub)


def _clip_text(text, max_w, font):
    """按实际字宽裁剪状态行（二分：与 ui.py 的 _clip 同法，避免逐字求宽把主线程钉死）。"""
    if not text or _measure(text, font)[0] <= max_w:
        return text
    lo, hi = 0, len(text)
    while lo < hi:
        mid = (lo + hi + 1) // 2
        if _measure(text[:mid] + "…", font)[0] <= max_w:
            lo = mid
        else:
            hi = mid - 1
    return (text[:lo] + "…") if lo > 0 else "…"


def cell_label(arm_ready=True):
    """右列动作格显示什么：机械臂已校准 = 「debug」（进调试页）；未校准 = 「一键校准」。

    判据由调用方给（Panel 读 /status 的 arm_calib.zeroed）：本模块只负责显示，不猜硬件状态。
    """
    return params.START_LABEL_DEBUG if arm_ready else params.START_LABEL_ARM_CALIB


def draw(img, w, h, zone=1, pressed=None, msg_lines=(), arm_ready=True, stop_mode=False,
         elapsed=""):
    """画整页（只做矩形 + 位图 blit，不调用 draw_string 主字体以外的重活）。"""
    lay = layout(w, h)
    side = lay["side"]
    fit = min(params.START_LABEL_FIT_PX, side - 6)   # 旋转后长轴 = fit + 2*pad ≤ side - 2
    fit_zone = min(params.START_LABEL_FIT_ZONE, side - 20)

    # 剩余空间 = 红色一键启动（整块，含标签居中）
    start_rect = lay["start"]
    _fill(img, start_rect, params.START_COLOR_START)
    margin = params.START_LABEL_START_MARGIN
    # 任务/序列在跑 ⇒ 这一格是「急停」，否则是「一键启动」（同一个红块、同一个位置）
    lines = params.START_LABEL_STOP_LINES if stop_mode else params.START_LABEL_START_LINES
    big = label_lines(lines, params.START_TEXT_LIGHT,
                      params.START_COLOR_START, params.FONT_HUGE,
                      start_rect[2] - 2 * margin, start_rect[3] - 2 * margin,
                      params.START_LABEL_START_GAP)
    _blit_center(img, start_rect, big)
    # 跑完全程后：16px 用时标在字形**上方**。
    # ⚠ 注意坐标系：整页文字顺时针转了 90°，所以"字形上方"= **屏幕的右侧**（屏幕的"上"在
    #   操作员倾斜头部后是"左"，2026-11-03 用户实机反馈纠正过一次）。
    if elapsed and big is not None:
        tag = small_label(elapsed, params.START_ELAPSED_COLOR, params.START_COLOR_START)
        if tag is not None:
            big_x = start_rect[0] + (start_rect[2] - big.width()) // 2
            big_y = start_rect[1] + (start_rect[3] - big.height()) // 2
            x = big_x + big.width() + params.START_ELAPSED_GAP_PX      # 字形上方（屏幕右）
            y = big_y + (big.height() - tag.height()) // 2            # 与字形同轴居中
            img.draw_image(min(x, start_rect[0] + start_rect[2] - tag.width() - 4),
                           max(start_rect[1] + 4, y), tag)

    # 右侧两格：启停区切换（浅蓝底，点一下在 1/2 之间切换）/ debug（绿）
    rect = lay["zone"]
    _fill(img, rect, params.START_COLOR_ZONE_IDLE)
    _blit_center(img, rect, zone_label(zone, fit_zone, fit_zone))
    _border(img, rect, (40, 40, 40))
    rect = lay["debug"]
    _fill(img, rect, params.START_COLOR_DEBUG)
    _blit_center(img, rect, label(cell_label(arm_ready), params.START_TEXT_LIGHT,
                                  params.START_COLOR_DEBUG, fit))
    _border(img, rect, (0, 60, 20))
    img.draw_line(lay["col_x"], 0, lay["col_x"], h - 1, rgb(0, 0, 0))

    # 按下反馈：黄框描在按到的按钮上（松手前就能看出"按中了哪个"）
    if pressed in lay and pressed != "start":
        _border(img, lay[pressed], params.START_COLOR_PRESS, 5)
    elif pressed == "start":
        _border(img, lay["start"], params.START_COLOR_PRESS, 5)

    # 状态行：只在有话说时叠在红块左下角（不占布局；启动被拒/失败必须看得见）
    lines = [t for t in (msg_lines or ()) if t][-params.START_MSG_LINES:]
    for i, text in enumerate(lines):
        y = h - 8 - (len(lines) - i) * (params.FONT_BODY_SIZE + 6)
        img.draw_string(10, y, _clip_text(text, lay["col_x"] - 20, params.FONT_BODY),
                        rgb(*params.START_TEXT_LIGHT), font=params.FONT_BODY, wrap=False)


# ── 测试辅助 ───────────────────────────────────────────────
def reset_cache():
    _CACHE.clear()
    _MEASURE_CACHE.clear()
    _ROT_OK[0] = True
    _ROT_WHY[0] = ""


def rotation_state():
    return bool(_ROT_OK[0]), _ROT_WHY[0]

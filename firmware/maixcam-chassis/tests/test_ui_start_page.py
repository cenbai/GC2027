#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""一键启动页回归（主机，无硬件）：默认页/按钮几何/退出按钮作用域/一键启动接线/旋转算法。

断言（对应"桥默认画面 = 一键启动界面"的规格）：
1) 默认页 = 一键启动页；本页**不画退出按钮**，点左上角（调试页退出按钮的位置）不会退出 app；
2) 右侧三格是**正方形**、自上而下、正好铺满屏高、互不重叠；红块 = 右侧之外整块剩余空间；
3) 点"启停区2"选中变 zone 2、点"启停区1"变回 1；点 debug 才进调试页，
   **只有在调试页**点左上角退出按钮才会 request_exit；
4) 点红块 = 一键启动：调 routine.start(bridge, "fallback", zone=<选中>)，
   与 POST /run 同一条执行链；routine 抛错时页面显示"启动被拒：…"且不崩；
5) 45px 标签（顺转 90°）在 160px 方块内放得下；旋转算法逐像素正确（3×2 已知位图 → 2×3，
   左上红点转到右上）；
6) 旋转不可用（image.from_bytes / cv2image 缺失）时降级为水平标签，仍能出图。

运行：cd firmware/maixcam-chassis && python tests/test_ui_start_page.py
依赖：Pillow（测试专用替身用 PIL 排版/出图，设备端不依赖）。
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, HERE)

import fake_maix  # noqa: E402

image = fake_maix.install()          # 必须在 import app.* 之前装好替身

from app import params, ui, ui_start  # noqa: E402

FAILS = []
SIDE = params.START_BTN_SIDE
PREVIEW_DIR = os.path.join(HERE, "..", "..", "..", "temp")


def check(cond, msg):
    if not cond:
        FAILS.append(msg)
    return bool(cond)


def snapshot():
    """够调试页 _rows/_content_key 用的完整状态帧（字段口径见 app/ui.py）。"""
    return {
        "x": 2250, "y": 150, "heading_deg": 180.0,
        "moving": False, "calibrated": True, "connected": True,
        "radar_pose_ok": False, "uptime_s": 12.0,
        "serial": {"driver": True, "open": True, "maintenance": False,
                   "port": "/dev/ttyACM0", "baud": 115200, "reopens": 1,
                   "hint": None, "frames": 10, "frame_age_s": 0.2, "last_error": None},
        "cmds": {"sent": 0, "acked": 0, "timeouts": 0, "rejected": 0, "last": None},
        "http": {"port": params.HTTP_PORT, "requests": 3},
        "boot": None,
        "last_arrived": None,
        "radar": {"obstacles": []},
        "raw": {"lines": [], "bytes": 0},
        "events": [],
        "flash": None,
        "qr_task_code": None,
    }


class FakeBridge(object):
    def snapshot(self):
        return snapshot()

    def log(self, text):
        pass


class FakeRoutine(object):
    """序列执行器替身：只记录 start 调用；可在 start 时抛异常（测"启动被拒"）。"""

    def __init__(self, raise_exc=None):
        self.calls = []
        self.raise_exc = raise_exc
        self.state = {"name": None, "running": False, "step": 0, "total": 0,
                      "done": False, "error": None, "step_label": None}

    def start(self, bridge, name, zone=None, task_code=None):
        self.calls.append((name, zone))
        if self.raise_exc is not None:
            raise self.raise_exc
        self.state.update({"name": name, "running": True, "total": 47, "step": 0})
        return dict(self.state)

    def snapshot(self):
        return dict(self.state)

    def is_running(self):
        return bool(self.state.get("running"))


def new_panel(routine):
    panel = ui.Panel(FakeBridge(), None, routine)
    check(panel.setup(), "Panel.setup() 应成功（用了 fake maix）")
    return panel


def tap(panel, x, y):
    """按下 + 松开同一坐标，然后走一拍主循环。"""
    fake_maix.TouchScreen.queue.extend([(x, y, True), (x, y, False)])
    panel.step()


def px(img, x, y):
    buf = img.to_bytes()
    i = (int(y) * img.width() + int(x)) * 3
    return tuple(buf[i:i + 3])


def save_preview(img, name):
    if img is None:
        return
    try:
        os.makedirs(PREVIEW_DIR, exist_ok=True)
        img.save(os.path.join(PREVIEW_DIR, name))
    except Exception as exc:
        print("[preview] 保存失败：%r" % (exc,))


# ── 用例 ──────────────────────────────────────────────────
def case_geometry():
    """三格正方形 + 铺满屏高 + 红块 = 剩余空间（640x480 唯一解）。"""
    lay = ui_start.layout(640, 480)
    check(lay["side"] == SIDE, "正方形边长应为 %d（480/3），实际 %r" % (SIDE, lay["side"]))
    names = ("zone", "debug")
    rects = [lay[n] for n in names]
    for name, (x, y, w, h) in zip(names, rects):
        check(w == h, "%s 不是正方形：%dx%d" % (name, w, h))
        check(x + w <= 640 and y + h <= 480, "%s 出屏：%r" % (name, (x, y, w, h)))
        check(x == lay["col_x"], "%s 不在右列（x=%d，列 x=%d）" % (name, x, lay["col_x"]))
    check(rects[0][1] == 0 and rects[1][1] == SIDE,
          "两格没有自上而下紧贴排列：%r" % ([r[1] for r in rects],))
    check(rects[1][1] + rects[1][3] == 480, "两格未铺满屏高（底边 %d）"
          % (rects[1][1] + rects[1][3]))
    start = lay["start"]
    check(start == (0, 0, 640 - SIDE, 480),
          "红块应等于右侧之外整块剩余空间，实际 %r" % (start,))
    # 互不重叠
    for i in range(len(rects)):
        for j in range(i + 1, len(rects)):
            ax, ay, aw, ah = rects[i]
            bx, by, bw, bh = rects[j]
            check(ax + aw <= bx or bx + bw <= ax or ay + ah <= by or by + bh <= ay,
                  "%s 与 %s 重叠" % (names[i], names[j]))
    check(ui_start.hit(520, 120, 640, 480) == "zone", "命中判定启停区切换键错")
    check(ui_start.hit(520, 360, 640, 480) == "debug", "命中判定 debug 错")
    check(ui_start.hit(240, 240, 640, 480) == "start", "命中判定红块错")
    check(ui_start.hit(50, 20, 640, 480) == "start",
          "启动页左上角必须落在红块（那里不能是退出按钮）")


def case_rotation_math():
    """顺时针 90°：左上白块应落到右上（板端 rotate 是逆时针；且极小图会整张变黑，故用 12x8）。"""
    src = image.Image(12, 8, image.Format.FMT_RGB888)
    src.draw_rect(0, 0, 12, 8, image.COLOR_BLACK, -1)
    src.draw_rect(0, 0, 4, 4, image.COLOR_WHITE, -1)
    rot = ui_start.rotate_cw(src)
    if not check(rot.width() == 8 and rot.height() == 12,
                 "旋转后尺寸应为 8x12，实际 %dx%d" % (rot.width(), rot.height())):
        return
    pts = [(x, y) for y in range(rot.height()) for x in range(rot.width())
           if px(rot, x, y) != (0, 0, 0)]
    top_right = [p for p in pts if p[0] >= rot.width() // 2 and p[1] < rot.height() // 2]
    bottom_left = [p for p in pts if p[0] < rot.width() // 2 and p[1] >= rot.height() // 2]
    check(bool(top_right) and not bottom_left,
          "白块应旋到右上象限：右上 %d 个、左下 %d 个" % (len(top_right), len(bottom_left)))


def _ink(img, bg):
    bg = tuple(bg)
    return sum(1 for y in range(img.height()) for x in range(img.width())
               if px(img, x, y) != bg)


def case_rotate_edge_erased():
    """rotate 后最外 1px 会被设备染黑（实机看像下划线）⇒ rotate_cw(img, bg) 必须擦掉。"""
    src = image.Image(20, 12, image.Format.FMT_RGB888)
    src.draw_rect(0, 0, 20, 12, image.COLOR_WHITE, -1)
    raw = ui_start.rotate_cw(src)                   # 不传 bg：保留平台原始行为
    dark_raw = sum(1 for x in range(raw.width()) if px(raw, x, 0) == (0, 0, 0))
    check(dark_raw == raw.width(),
          "桩应复刻设备黑边（顶行应全黑），实际 %d/%d" % (dark_raw, raw.width()))
    fixed = ui_start.rotate_cw(src, (255, 255, 255))
    dark = [(x, y) for y in range(fixed.height()) for x in range(fixed.width())
            if px(fixed, x, y) == (0, 0, 0)]
    check(not dark, "擦边后仍有黑像素：%r" % (dark[:6],))
    # 真实标签的边框也不该有黑线（下划线回归）
    fit = min(params.START_LABEL_FIT_ZONE, SIDE - 20)
    lab = ui_start.zone_label(1, fit, fit)
    edge_black = sum(1 for x in range(lab.width()) if px(lab, x, 0) == (0, 0, 0))
    edge_black += sum(1 for x in range(lab.width())
                      if px(lab, x, lab.height() - 1) == (0, 0, 0))
    check(edge_black <= lab.width() // 4,
          "切换键标签上下边缘仍有成片黑线：%d/%d" % (edge_black, lab.width()))


def case_digit_weight():
    """数字字重：板上只有 Regular ⇒ 多向错位叠加加粗，墨量必须明显变大。"""
    fit = min(params.START_LABEL_FIT_ZONE, SIDE - 20)
    base = ((params.START_ZONE_PREFIX, params.START_TEXT_DARK, params.FONT_ZONE_TEXT, 0),
            ("1", params.START_COLOR_ZONE_DIGIT, params.FONT_ZONE_DIGIT, 0))
    bold = ((params.START_ZONE_PREFIX, params.START_TEXT_DARK, params.FONT_ZONE_TEXT, 0),
            ("1", params.START_COLOR_ZONE_DIGIT, params.FONT_ZONE_DIGIT,
             params.START_ZONE_DIGIT_BOLD))
    bg = params.START_COLOR_ZONE_IDLE
    ink0 = _ink(ui_start.label_stack(base, bg, fit, fit, params.START_ZONE_LINE_GAP), bg)
    inkb = _ink(ui_start.label_stack(bold, bg, fit, fit, params.START_ZONE_LINE_GAP), bg)
    check(params.START_ZONE_DIGIT_BOLD >= 1, "数字加粗半径没配")
    check(inkb > ink0 * 1.05,
          "数字没有变粗：加粗前墨量 %d，加粗后 %d" % (ink0, inkb))


def case_label_fits():
    """启停区切换键标签：两行 —— 「启停区」35px / 数字 90px 红色，顺转 90° 后落在 240 方块内。"""
    fit = min(params.START_LABEL_FIT_ZONE, SIDE - 20)
    lab = ui_start.zone_label(1, fit, fit)
    if not check(lab is not None, "启停区切换键标签未生成"):
        return
    check(lab.width() <= SIDE and lab.height() <= SIDE,
          "切换键标签旋转后 %dx%d 超出 %dx%d 方块" % (lab.width(), lab.height(), SIDE, SIDE))
    # 两行竖排：旋转后宽 = 两行堆叠高（35px 行 + 间隙 + 90px 行），高 = 最长一行宽
    w_pref = ui_start._measure(params.START_ZONE_PREFIX, params.FONT_ZONE_TEXT)
    w_digit = ui_start._measure("1", params.FONT_ZONE_DIGIT)
    want_w = w_pref[1] + params.START_ZONE_LINE_GAP + w_digit[1] + 4
    want_h = max(w_pref[0], w_digit[0]) + 4
    check(abs(lab.width() - want_w) <= 2 and abs(lab.height() - want_h) <= 2,
          "两行标签外框 %dx%d ≠ 期望 %dx%d（35px 行 + %dpx 间隙 + 90px 行）"
          % (lab.width(), lab.height(), want_w, want_h, params.START_ZONE_LINE_GAP))
    check(w_digit[1] >= 80, "数字 90px 行高只有 %dpx：90px 字号没生效？" % (w_digit[1],))
    # 数字必须是红色，且整体不能只有一种颜色
    reds = sum(1 for y in range(lab.height()) for x in range(lab.width())
               if px(lab, x, y) == tuple(params.START_COLOR_ZONE_DIGIT))
    darks = sum(1 for y in range(lab.height()) for x in range(lab.width())
                if px(lab, x, y) == tuple(params.START_TEXT_DARK))
    check(reds > 0 and darks > 0, "切换键标签应有红色数字 + 深色「启停区」：红=%d 深=%d"
          % (reds, darks))
    debug_lab = ui_start.label(params.START_LABEL_DEBUG, params.START_TEXT_LIGHT,
                               params.START_COLOR_DEBUG, min(params.START_LABEL_FIT_PX, SIDE - 6))
    check(debug_lab.width() <= SIDE and debug_lab.height() <= SIDE,
          "「debug」旋转后 %dx%d 超出方块" % (debug_lab.width(), debug_lab.height()))


def case_big_label():
    """红块标签：120px、两行（一键/启动），旋转后外框落在红块留白内且足够大。"""
    lay = ui_start.layout(640, 480)
    margin = params.START_LABEL_START_MARGIN
    max_w = lay["start"][2] - 2 * margin
    max_h = lay["start"][3] - 2 * margin
    lab = ui_start.label_lines(params.START_LABEL_START_LINES, params.START_TEXT_LIGHT,
                               params.START_COLOR_START, params.FONT_HUGE,
                               max_w, max_h, params.START_LABEL_START_GAP)
    if not check(lab is not None, "红块两行标签未生成"):
        return
    check(lab.width() <= max_w and lab.height() <= max_h,
          "两行标签 %dx%d 超出红块可用区 %dx%d" % (lab.width(), lab.height(), max_w, max_h))
    check(min(lab.width(), lab.height()) >= 200,
          "两行标签外框只有 %dx%d：120px 字号没生效？" % (lab.width(), lab.height()))
    check(len(params.START_LABEL_START_LINES) == 2,
          "红块标签应为两行，实际 %r" % (params.START_LABEL_START_LINES,))


def case_default_page_has_no_exit():
    # 整块左侧都是「一键启动」，点左上角会触发启动 ⇒ 用必被拒的执行器，
    # 这样既验证"不退出"，又不会把面板带进任务暂停态
    routine = FakeRoutine(raise_exc=RuntimeError("未标定"))
    panel = new_panel(routine)
    check(panel._page == ui_start.PAGE_START, "默认页应是一键启动页，实际 %r" % (panel._page,))
    panel.step()
    img = fake_maix.Display.last
    if check(img is not None, "启动页没有出图"):
        save_preview(img, "ui_start_page.png")
        check(px(img, 20, 12) == tuple(params.START_COLOR_START)
              and px(img, 60, 30) == tuple(params.START_COLOR_START),
              "启动页左上角不是纯红块 —— 退出按钮被画到启动页上了")
        # 右列两格底色：启停区切换键 = 浅蓝，debug = 绿。
        # 取样点避开居中的标签位图（文字墨水会盖住底色）⇒ 取按钮左侧留白列 x=415。
        check(px(img, 415, 60) == tuple(params.START_COLOR_ZONE_IDLE),
              "启停区切换键应为浅蓝底，实际 %r" % (px(img, 415, 60),))
        check(px(img, 415, 300) == tuple(params.START_COLOR_DEBUG),
              "debug 应为绿底，实际 %r" % (px(img, 415, 300),))
        check(px(img, 5, 240) == tuple(params.START_COLOR_START),
              "红块左边缘不是红色：%r" % (px(img, 5, 240),))
    tap(panel, 50, 20)
    check(not panel._exit and not panel.need_exit(), "启动页点左上角不该退出 app")
    check(panel._page == ui_start.PAGE_START, "启动页点左上角不该切页")


def case_zone_toggle():
    """启停区切换键：一个键点一下在 1 / 2 之间切换（不再是两个键）。"""
    panel = new_panel(FakeRoutine())
    check(panel._zone == 1, "默认启停区应为 1")
    # 按下（不松开）→ 应有按下态；松手同按钮 → 切换
    fake_maix.TouchScreen.queue.append((520, 120, True))
    panel.step()
    check(panel._pressed == "zone", "按下切换键应置按下态，实际 %r" % (panel._pressed,))
    fake_maix.TouchScreen.queue.append((520, 120, False))
    panel.step()
    check(panel._zone == 2, "点一下应切到 2，实际 %r" % (panel._zone,))
    check(panel._pressed is None, "松手后按下态应清空")
    tap(panel, 520, 120)
    check(panel._zone == 1, "再点一下应切回 1，实际 %r" % (panel._zone,))
    # 底色始终是浅蓝（选中与否不再靠底色区分，靠数字）
    img = fake_maix.Display.last
    check(px(img, 415, 60) == tuple(params.START_COLOR_ZONE_IDLE),
          "切换键底色应恒为浅蓝，实际 %r" % (px(img, 415, 60),))


def case_one_key_start():
    routine = FakeRoutine()
    panel = new_panel(routine)
    tap(panel, 200, 240)                       # 红块 = 一键启动
    check(routine.calls == [("fallback", 1)],
          "一键启动应调 routine.start(bridge,'fallback',zone=1)，实际 %r" % (routine.calls,))
    check("启动" in panel._msg, "启动后应有状态行，实际 %r" % (panel._msg,))
    tap(panel, 520, 120)                       # 切换键 → 启停区2
    check(panel._zone == 2, "切换键应切到 2")
    tap(panel, 200, 240)
    check(routine.calls[-1] == ("fallback", 2),
          "切到启停区2 后一键启动应带 zone=2，实际 %r" % (routine.calls[-1],))


def case_start_rejected():
    routine = FakeRoutine(raise_exc=RuntimeError("已有序列在跑：fallback"))
    panel = new_panel(routine)
    tap(panel, 200, 240)
    check(len(routine.calls) == 1, "启动被拒也应只调一次 routine.start")
    check("启动被拒" in panel._msg, "启动被拒必须上屏，实际 %r" % (panel._msg,))
    check(panel._page == ui_start.PAGE_START, "启动失败不该切页")
    img = fake_maix.Display.last
    if check(img is not None, "启动被拒后没有出图"):
        save_preview(img, "ui_start_rejected.png")


def case_debug_page_exit():
    panel = new_panel(FakeRoutine())
    tap(panel, 520, 360)                       # debug 格
    check(panel._page == ui_start.PAGE_DEBUG, "点 debug 应进调试页，实际 %r" % (panel._page,))
    img = fake_maix.Display.last
    if check(img is not None, "调试页没有出图"):
        save_preview(img, "ui_debug_page.png")
        check(px(img, 20, 12) != tuple(params.START_COLOR_START),
              "调试页左上角应被退出按钮占据（不是红块纯色）")
    # 调试页：按下点 + 松开点都在退出按钮内 → 退出
    tap(panel, 50, 20)
    check(panel._exit and panel.need_exit(), "调试页左上角退出按钮未生效")
    # 反向：按在别处拖到按钮上松手 → 不退出
    panel2 = new_panel(FakeRoutine())
    tap(panel2, 520, 360)
    fake_maix.TouchScreen.queue.extend([(300, 300, True), (50, 20, False)])
    panel2.step()
    check(not panel2._exit, "按下点不在按钮内时松手不该退出")


def case_debug_back():
    """调试页顶栏：返回（回启动页，不退 app）与退出（退 app）两个按钮，互不重叠、都在顶栏内。"""
    check(params.BACK_BTN_X >= params.BTN_X + params.BTN_W,
          "返回按钮压住退出按钮：%d < %d" % (params.BACK_BTN_X, params.BTN_X + params.BTN_W))
    check(params.TITLE_X > params.BACK_BTN_X + params.BACK_BTN_W,
          "标题压住返回按钮：TITLE_X=%d" % (params.TITLE_X,))
    check(max(params.BTN_Y + params.BTN_H, params.BACK_BTN_Y + params.BACK_BTN_H)
          < params.TOP_BAR_H, "顶栏按钮越出顶栏高度 %d" % (params.TOP_BAR_H,))
    panel = new_panel(FakeRoutine())
    fake_maix.set_exit_flag(False)             # 清掉上一个用例留下的 launcher 退出请求
    tap(panel, 520, 360)                       # 进调试页
    check(panel._page == ui_start.PAGE_DEBUG, '点 debug 应进调试页')
    tap(panel, params.BACK_BTN_X + params.BACK_BTN_W // 2,
             params.BACK_BTN_Y + params.BACK_BTN_H // 2)
    check(panel._page == ui_start.PAGE_START,
          "返回按钮未回到一键启动页，实际 %r" % (panel._page,))
    check(not panel._exit and not panel.need_exit(), "返回不是退出 app")
    save_preview(fake_maix.Display.last, "ui_start_after_back.png")
    # 进调试页再退：两个按钮各管各的（返回不会退 app，退出才会）
    tap(panel, 520, 360)
    tap(panel, params.BTN_X + params.BTN_W // 2, params.BTN_Y + params.BTN_H // 2)
    check(panel._exit and panel.need_exit(), "调试页退出按钮未生效")


def case_canvas_reuse():
    """整帧画布必须复用：每帧新建 921KB 图会与显示推送抢 VB 块（实机 show 失败冻屏）。"""
    panel = new_panel(FakeRoutine())
    snap = panel._bridge.snapshot()
    img1 = panel._compose(snap)
    img2 = panel._compose(snap)
    check(img1 is img2, "整帧画布没有复用（两次 compose 是不同的 image 对象）")
    check(img1.width() == 640 and img1.height() == 480, "画布尺寸不对")


def case_show_failure_retries():
    """show() 失败必须重试：否则内容不变就永不重画，屏幕冻在旧帧（所有按钮都像失灵）。"""
    panel = new_panel(FakeRoutine())
    panel.step()                              # 先正常出一帧
    calls = {"n": 0}
    real_show = fake_maix.Display.show

    def flaky(disp, img, fit=None):
        calls["n"] += 1
        if calls["n"] <= 2:                   # 前两次推帧失败（模拟 Err != 0）
            return 5
        return real_show(disp, img, fit)

    fake_maix.Display.show = flaky
    try:
        tap(panel, 520, 120)                  # 切启停区 → _draw_now → 第 1 次失败
        check(calls["n"] == 1, "点按应触发一次推帧，实际 %d" % calls["n"])
        check(panel._last_key is None, "推帧失败后不能记成已显示（否则永不重画）")
        panel._next_draw_at = 0.0
        panel.step()                          # 第 2 次失败，仍要重试
        check(calls["n"] == 2 and panel._last_key is None, "失败后没有继续重试")
        panel._next_draw_at = 0.0
        panel.step()                          # 第 3 次成功
        check(calls["n"] == 3, "重试次数不对：%d" % calls["n"])
        check(panel._last_key is not None, "推帧成功后应记录已显示")
    finally:
        fake_maix.Display.show = real_show


def case_zone_switch_during_mission():
    """任务执行中且屏上没有二维码页时，点启停区仍要出帧（否则操作员以为按钮坏了）。"""
    routine = FakeRoutine()
    routine.state.update({"name": "fallback", "running": True, "total": 5})
    panel = new_panel(routine)
    panel.step()                              # 进入暂停态
    check(panel._paused_for_task, "任务执行中应处于暂停刷新态")
    before = fake_maix.Display.last
    tap(panel, 520, 120)                      # 任务中点一次切换键 → 2
    check(panel._zone == 2, "任务中点切换键应切到 2，实际 %r" % (panel._zone,))
    check(fake_maix.Display.last is not before, "任务中点按应出一帧（不能毫无反馈）")
    # 一旦二维码页已上屏，就不能再覆盖它
    panel._shown_qr_code = "156+123+516+231"
    frame = fake_maix.Display.last
    tap(panel, 520, 120)                      # 任务中再点一下 → 回 1
    check(panel._zone == 1, "状态仍应更新")
    check(fake_maix.Display.last is frame, "二维码页在屏上时不得被启动页覆盖")


def case_rotation_degraded():
    """旋转 API 缺失 → 降级水平标签，仍要能出图（不抛、不黑屏）。"""
    ok_before, _ = ui_start.prepare()
    check(ok_before, "正常情况下软件旋转应可用")
    real_rotate = image.Image.rotate
    image.Image.rotate = lambda *a, **k: (_ for _ in ()).throw(RuntimeError("no rotate"))
    try:
        ui_start.reset_cache()
        ok, why = ui_start.prepare()
        check(not ok, "Image.rotate 不可用时自检应失败")
        check(bool(why), "降级原因必须如实记录，实际 %r" % (why,))
        panel = new_panel(FakeRoutine())
        tap(panel, 200, 240)
        check(fake_maix.Display.last is not None, "降级模式下启动页仍应出图")
        lab = ui_start.zone_label(1, SIDE - 20, SIDE - 20)
        check(lab is not None and lab.width() <= SIDE and lab.height() <= SIDE,
              "降级后切换键标签 %r 超出方块"
              % (None if lab is None else (lab.width(), lab.height()),))
        save_preview(fake_maix.Display.last, "ui_start_degraded.png")
    finally:
        image.Image.rotate = real_rotate
        ui_start.reset_cache()
        ui_start.prepare()


def main():
    fake_maix.reset()
    # 设备上由 ui.Panel._load_fonts() 按 params 注册；主机上 FONT_PATH 不存在，
    # 这里显式登记字号，保证 45px 的宽度测量是真的 45px（否则"放不放得下"就是空话）。
    image.load_font(params.FONT_BIG, "stub", params.FONT_BIG_SIZE)
    image.load_font(params.FONT_BODY, "stub", params.FONT_BODY_SIZE)
    image.load_font(params.FONT_TITLE, "stub", params.FONT_TITLE_SIZE)
    image.load_font(params.FONT_HUGE, "stub", params.FONT_HUGE_SIZE)
    image.load_font(params.FONT_ZONE_TEXT, "stub", params.FONT_ZONE_TEXT_SIZE)
    image.load_font(params.FONT_ZONE_DIGIT, "stub", params.FONT_ZONE_DIGIT_SIZE)

    case_geometry()
    case_rotation_math()
    case_rotate_edge_erased()
    case_digit_weight()
    case_label_fits()
    case_big_label()
    case_default_page_has_no_exit()
    case_zone_toggle()
    case_one_key_start()
    case_start_rejected()
    case_debug_page_exit()
    case_debug_back()
    case_canvas_reuse()
    case_show_failure_retries()
    case_zone_switch_during_mission()
    case_rotation_degraded()

    if FAILS:
        print("FAIL test_ui_start_page")
        for msg in FAILS:
            print(" - %s" % msg)
        return 1
    print("PASS test_ui_start_page")
    return 0


if __name__ == "__main__":
    sys.exit(main())

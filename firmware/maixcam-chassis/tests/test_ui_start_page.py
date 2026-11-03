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
    names = ("zone1", "zone2", "debug")
    rects = [lay[n] for n in names]
    for name, (x, y, w, h) in zip(names, rects):
        check(w == h, "%s 不是正方形：%dx%d" % (name, w, h))
        check(x + w <= 640 and y + h <= 480, "%s 出屏：%r" % (name, (x, y, w, h)))
        check(x == lay["col_x"], "%s 不在右列（x=%d，列 x=%d）" % (name, x, lay["col_x"]))
    check(rects[0][1] == 0 and rects[1][1] == SIDE and rects[2][1] == 2 * SIDE,
          "三格没有自上而下紧贴排列：%r" % ([r[1] for r in rects],))
    check(rects[2][1] + rects[2][3] == 480, "三格未铺满屏高（底边 %d）"
          % (rects[2][1] + rects[2][3]))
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
    check(ui_start.hit(560, 80, 640, 480) == "zone1", "命中判定 zone1 错")
    check(ui_start.hit(560, 240, 640, 480) == "zone2", "命中判定 zone2 错")
    check(ui_start.hit(560, 400, 640, 480) == "debug", "命中判定 debug 错")
    check(ui_start.hit(240, 240, 640, 480) == "start", "命中判定红块错")
    check(ui_start.hit(50, 20, 640, 480) == "start",
          "启动页左上角必须落在红块（那里不能是退出按钮）")


def case_rotation_math():
    """顺时针 90°：3x2 → 2x3，左上角白点应落到右上角（板端 rotate 是逆时针，见 ui_start）。"""
    src = image.Image(3, 2, image.Format.FMT_RGB888)
    src.draw_rect(0, 0, 3, 2, image.COLOR_BLACK, -1)
    src.draw_rect(0, 0, 1, 1, image.COLOR_WHITE, -1)
    rot = ui_start.rotate_cw(src)
    if not check(rot.width() == 2 and rot.height() == 3,
                 "旋转后尺寸应为 2x3，实际 %dx%d" % (rot.width(), rot.height())):
        return
    hits = [(x, y) for y in range(rot.height()) for x in range(rot.width())
            if px(rot, x, y) != (0, 0, 0)]
    check(hits == [(1, 0)], "顺时针旋转后白点应在右上角，实际 %r" % (hits,))


def case_label_fits():
    """45px「启停区1」顺转 90° 后必须落在 160×160 方块内（否则会压到相邻按钮）。"""
    fit = min(params.START_LABEL_FIT_PX, SIDE - 6)
    lab = ui_start.label(params.START_ZONE_LABELS[1], params.START_TEXT_DARK,
                         params.START_COLOR_ZONE_IDLE, fit)
    if not check(lab is not None, "标签位图未生成"):
        return
    check(lab.width() <= SIDE and lab.height() <= SIDE,
          "「启停区1」旋转后 %dx%d 超出 %dx%d 方块" % (lab.width(), lab.height(), SIDE, SIDE))
    check(lab.height() >= 100,
          "「启停区1」旋转后长轴只有 %dpx：字号没按 45px 生效？" % (lab.height(),))
    debug_lab = ui_start.label(params.START_LABEL_DEBUG, params.START_TEXT_LIGHT,
                               params.START_COLOR_DEBUG, fit)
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
    routine = FakeRoutine()
    panel = new_panel(routine)
    check(panel._page == ui_start.PAGE_START, "默认页应是一键启动页，实际 %r" % (panel._page,))
    panel.step()
    img = fake_maix.Display.last
    if check(img is not None, "启动页没有出图"):
        save_preview(img, "ui_start_page.png")
        check(px(img, 20, 12) == tuple(params.START_COLOR_START)
              and px(img, 60, 30) == tuple(params.START_COLOR_START),
              "启动页左上角不是纯红块 —— 退出按钮被画到启动页上了")
        # 右列三格底色：默认选中启停区1（蓝），启停区2 浅蓝，debug 绿。
        # 取样点避开居中的标签位图（文字墨水会盖住底色）⇒ 取按钮左侧留白列 x=495。
        check(px(img, 495, 80) == tuple(params.START_COLOR_ZONE_SEL),
              "默认选中的 zone1 应为蓝底，实际 %r" % (px(img, 495, 80),))
        check(px(img, 495, 240) == tuple(params.START_COLOR_ZONE_IDLE),
              "未选中的 zone2 应为浅蓝，实际 %r" % (px(img, 495, 240),))
        check(px(img, 495, 400) == tuple(params.START_COLOR_DEBUG),
              "debug 应为绿底，实际 %r" % (px(img, 495, 400),))
        check(px(img, 5, 240) == tuple(params.START_COLOR_START),
              "红块左边缘不是红色：%r" % (px(img, 5, 240),))
    tap(panel, 50, 20)
    check(not panel._exit and not panel.need_exit(), "启动页点左上角不该退出 app")
    check(panel._page == ui_start.PAGE_START, "启动页点左上角不该切页")


def case_zone_select_and_press():
    panel = new_panel(FakeRoutine())
    # 按下（不松开）→ 应有按下态；松手同按钮 → 选中
    fake_maix.TouchScreen.queue.append((560, 240, True))
    panel.step()
    check(panel._pressed == "zone2", "按下启停区2 应置按下态，实际 %r" % (panel._pressed,))
    fake_maix.TouchScreen.queue.append((560, 240, False))
    panel.step()
    check(panel._zone == 2, "点启停区2 后 _zone 应为 2，实际 %r" % (panel._zone,))
    check(panel._pressed is None, "松手后按下态应清空")
    img = fake_maix.Display.last
    check(px(img, 495, 240) == tuple(params.START_COLOR_ZONE_SEL),
          "选中区应为蓝底，实际 %r" % (px(img, 495, 240),))
    check(px(img, 495, 80) == tuple(params.START_COLOR_ZONE_IDLE),
          "zone1 取消选中后应回浅蓝，实际 %r" % (px(img, 495, 80),))
    tap(panel, 560, 80)
    check(panel._zone == 1, "点启停区1 后 _zone 应为 1，实际 %r" % (panel._zone,))


def case_one_key_start():
    routine = FakeRoutine()
    panel = new_panel(routine)
    tap(panel, 240, 240)                       # 红块 = 一键启动
    check(routine.calls == [("fallback", 1)],
          "一键启动应调 routine.start(bridge,'fallback',zone=1)，实际 %r" % (routine.calls,))
    check("启动" in panel._msg, "启动后应有状态行，实际 %r" % (panel._msg,))
    tap(panel, 560, 240)                       # 选启停区2
    tap(panel, 240, 240)
    check(routine.calls[-1] == ("fallback", 2),
          "选启停区2 后一键启动应带 zone=2，实际 %r" % (routine.calls[-1],))


def case_start_rejected():
    routine = FakeRoutine(raise_exc=RuntimeError("已有序列在跑：fallback"))
    panel = new_panel(routine)
    tap(panel, 240, 240)
    check(len(routine.calls) == 1, "启动被拒也应只调一次 routine.start")
    check("启动被拒" in panel._msg, "启动被拒必须上屏，实际 %r" % (panel._msg,))
    check(panel._page == ui_start.PAGE_START, "启动失败不该切页")
    img = fake_maix.Display.last
    if check(img is not None, "启动被拒后没有出图"):
        save_preview(img, "ui_start_rejected.png")


def case_debug_page_exit():
    panel = new_panel(FakeRoutine())
    tap(panel, 560, 400)                       # debug 格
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
    tap(panel2, 560, 400)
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
    tap(panel, 560, 400)                       # 进调试页
    check(panel._page == ui_start.PAGE_DEBUG, '点 debug 应进调试页')
    tap(panel, params.BACK_BTN_X + params.BACK_BTN_W // 2,
             params.BACK_BTN_Y + params.BACK_BTN_H // 2)
    check(panel._page == ui_start.PAGE_START,
          "返回按钮未回到一键启动页，实际 %r" % (panel._page,))
    check(not panel._exit and not panel.need_exit(), "返回不是退出 app")
    save_preview(fake_maix.Display.last, "ui_start_after_back.png")
    # 进调试页再退：两个按钮各管各的（返回不会退 app，退出才会）
    tap(panel, 560, 400)
    tap(panel, params.BTN_X + params.BTN_W // 2, params.BTN_Y + params.BTN_H // 2)
    check(panel._exit and panel.need_exit(), "调试页退出按钮未生效")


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
        tap(panel, 240, 240)
        check(fake_maix.Display.last is not None, "降级模式下启动页仍应出图")
        lab = ui_start.label(params.START_ZONE_LABELS[1], params.START_TEXT_DARK,
                             params.START_COLOR_ZONE_IDLE, SIDE - 6)
        check(lab is not None and lab.width() <= SIDE,
              "降级标签宽度 %r 超出方块" % (None if lab is None else lab.width(),))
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

    case_geometry()
    case_rotation_math()
    case_label_fits()
    case_big_label()
    case_default_page_has_no_exit()
    case_zone_select_and_press()
    case_one_key_start()
    case_start_rejected()
    case_debug_page_exit()
    case_debug_back()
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

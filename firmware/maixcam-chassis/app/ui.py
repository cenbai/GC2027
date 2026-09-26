# -*- coding: utf-8 -*-
"""屏幕调试面板：左上角退出按钮 + 调试信息显示（布局常量见 params.py）。

布局红线：退出按钮只占顶栏左侧，标题在其右侧，调试信息从顶栏之下开始 ——
三块区域互不相交（按钮底边 41 < 顶栏底边 47 < 信息区顶边 55）。

界面图与屏幕同为 640x480（实测 display.Display() 尺寸），触控坐标按显示尺寸
等比映射一次，屏/图尺寸不等时也不会错位。
"""

import os
import socket
import threading
import time

from . import params

try:
    from maix import app as maix_app
    from maix import display, image, touchscreen
    HAVE_MAIX = True
except Exception:      # 桌面上无 maix：桥照跑，只是没有界面
    maix_app = display = image = touchscreen = None
    HAVE_MAIX = False

ROW_LABELS = ("串口", "烧录", "HTTP", "ESP32", "底盘", "坐标", "航向",
              "最近到位", "BOOT", "命令", "最近命令", "ESP32输出")


def _lan_ip():
    """取本机对外 IP（UDP connect 只选路不发包）；取不到就退回绑定地址。"""
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            s.connect(("192.168.43.1", 80))
            return s.getsockname()[0]
        finally:
            s.close()
    except Exception:
        return params.HTTP_BIND


def _fmt_age(seconds):
    if seconds is None:
        return "无"
    if seconds < 60:
        return "%.1fs前" % seconds
    return "%.0fmin前" % (seconds / 60.0)


class Panel:
    def __init__(self, bridge, flash=None):
        self._bridge = bridge
        self._flash = flash
        self._disp = None
        self._ts = None
        self._W = self._H = 0
        self._body_font = ""
        self._title_font = ""
        self._rows_y = []
        self._value_x = params.LABEL_X + params.LABEL_MIN_W
        self._sep_y = 0
        self._event_hdr_y = 0
        self._event_y0 = 0
        self._footer_y = 0
        self._btn_pressed = False
        self._exit = False
        self._shot_lock = threading.Lock()
        self._shot_req = False
        self._shot_done = None
        self._shot_path = "/maixapp/tmp/" + params.SHOT_FILE
        self._lan_ip = params.HTTP_BIND
        self.enabled = False

    # ── 生命周期 ──────────────────────────────────────────
    def setup(self):
        if not HAVE_MAIX:
            print("[ui] 无 maix 模块：进入无界面模式（HTTP 桥照常工作）", flush=True)
            return False
        self._load_fonts()
        try:
            self._disp = display.Display()
            self._W, self._H = self._disp.width(), self._disp.height()
        except Exception as exc:
            print("[ui] 显示屏初始化失败，转无界面模式：%r" % (exc,), flush=True)
            self._disp = None
            return False
        try:
            self._ts = touchscreen.TouchScreen()
        except Exception as exc:
            print("[ui] 触控初始化失败（退出按钮不可点）：%r" % (exc,), flush=True)
            self._ts = None
        self._shot_path = os.path.join(self._tmp_dir(), params.SHOT_FILE)
        self._lan_ip = _lan_ip()
        self._compute_layout()
        self.enabled = True
        print("[ui] 面板就绪 %dx%d 字体=%s" % (self._W, self._H, self._body_font or "default"),
              flush=True)
        return True

    def teardown(self):
        self._disp = None
        self._ts = None
        self.enabled = False

    @staticmethod
    def _tmp_dir():
        try:
            return maix_app.get_tmp_path()
        except Exception:
            return "/maixapp/tmp"

    def _load_fonts(self):
        path = params.FONT_PATH
        if not os.path.isfile(path):
            print("[ui] 中文字体缺失，界面文字降级为 ASCII: %s" % path, flush=True)
            return
        try:
            image.load_font(params.FONT_BODY, path, params.FONT_BODY_SIZE)
            image.load_font(params.FONT_TITLE, path, params.FONT_TITLE_SIZE)
            image.set_default_font(params.FONT_BODY)
            self._body_font = params.FONT_BODY
            self._title_font = params.FONT_TITLE
        except Exception as exc:
            print("[ui] 字体加载失败：%r" % (exc,), flush=True)

    def _compute_layout(self):
        """按实际文字测量排布：标签列宽 = 最宽标签 + 间距（不会和值列挤在一起）。"""
        label_w = 0
        for label in ROW_LABELS:
            label_w = max(label_w, self._text_w(label, self._body_font))
        self._value_x = params.LABEL_X + max(label_w + 24, params.LABEL_MIN_W)
        body_y = params.TOP_BAR_H + params.BODY_TOP_GAP
        self._rows_y = [body_y + i * params.LINE_H for i in range(len(ROW_LABELS))]
        self._sep_y = self._rows_y[-1] + params.LINE_H + 4
        self._event_hdr_y = self._sep_y + 8
        self._event_y0 = self._event_hdr_y + params.LINE_H
        self._footer_y = self._H - params.FOOTER_MARGIN

    # ── 文本工具 ──────────────────────────────────────────
    def _text_w(self, text, font):
        try:
            size = image.string_size(text, scale=1, thickness=-1, font=font or "")
            try:
                return size.width()
            except Exception:
                return int(size[0])
        except Exception:
            return len(text) * 12

    def _clip(self, text, max_w, font=None):
        font = self._body_font if font is None else font
        if self._text_w(text, font) <= max_w:
            return text
        cut = text
        while cut and self._text_w(cut + "…", font) > max_w:
            cut = cut[:-1]
        return cut + "…"

    def _draw_text(self, img, x, y, text, color, font=None, max_w=None):
        if max_w is not None:
            text = self._clip(text, max_w, font)
        img.draw_string(x, y, text, color, font=font or "", wrap=False)

    # ── 渲染 ──────────────────────────────────────────────
    def step(self):
        if not self.enabled:
            time.sleep(0.2)
            return
        snap = self._bridge.snapshot()
        img = self._compose(snap)
        self._maybe_save_shot(img)
        try:
            self._disp.show(img)
        except Exception:
            pass
        self._check_touch()

    def _compose(self, s):
        img = image.Image(self._W, self._H, image.Format.FMT_RGB888)
        img.draw_rect(0, 0, self._W, self._H, image.Color(0, 0, 0), -1)
        self._draw_top_bar(img, s)
        self._draw_rows(img, s)
        self._draw_events(img, s)
        self._draw_footer(img, s)
        return img

    def _draw_top_bar(self, img, s):
        # 退出按钮：左上角，与标题/信息区都不重叠
        x, y, w, h = params.BTN_X, params.BTN_Y, params.BTN_W, params.BTN_H
        color = image.COLOR_YELLOW if self._btn_pressed else image.COLOR_RED
        img.draw_rect(x, y, w, h, image.Color(70, 0, 0), -1)
        img.draw_rect(x, y, w, h, color, params.BTN_BORDER)
        label = "退出"
        tw = self._text_w(label, self._body_font)
        th = params.FONT_BODY_SIZE
        img.draw_string(x + (w - tw) // 2, y + (h - th) // 2, label, color,
                        font=self._body_font, wrap=False)
        # 标题：按钮右侧
        title = "%s v%s" % (params.APP_NAME, params.APP_VERSION)
        max_w = self._W - params.TITLE_X - 8
        self._draw_text(img, params.TITLE_X, params.TITLE_Y, title,
                        image.COLOR_WHITE, self._title_font, max_w)
        img.draw_line(0, params.TOP_BAR_H, self._W - 1, params.TOP_BAR_H,
                      image.Color(90, 90, 90))

    def _flash_row(self, good, bad, warn, plain):
        """烧录状态行：烧录是高频操作，屏幕上必须一眼看到进度与结果。"""
        if self._flash is None:
            return ("烧录", "未启用（FLASH_ENABLE=0）", image.Color(140, 140, 140))
        f = self._flash.snapshot()
        phase = f["phase"]
        if phase == "idle":
            if f["ok"] is False:
                return ("烧录", "上次失败：%s" % (f["error"] or "?"), bad)
            if f["ok"] is True:
                return ("烧录", "上次成功 · %s" % f["firmware_path"].split("/")[-1], good)
            return ("烧录", "空闲（POST /esp/firmware 上传后 /esp/flash）",
                    image.Color(140, 140, 140))
        if phase in ("holding", "running"):
            pct = f["progress"]
            return ("烧录", "%s  %s  %.0fs"
                    % ("让出串口" if phase == "holding" else "烧录中",
                       ("%.0f%%" % pct) if pct is not None else "…",
                       f["elapsed_s"] or 0.0), warn)
        if phase == "done":
            return ("烧录", "成功 · Hash verified · %.0fs" % (f["elapsed_s"] or 0.0), good)
        if phase == "aborted":
            return ("烧录", "已中止", warn)
        return ("烧录", "失败：%s" % (f["error"] or "?"), bad)

    def _rows(self, s):
        link, cmds, http = s["serial"], s["cmds"], s["http"]
        good, bad, warn, plain = (image.COLOR_GREEN, image.COLOR_RED,
                                  image.COLOR_YELLOW, image.COLOR_WHITE)
        rows = []
        if not link["driver"]:
            rows.append(("串口", "pyserial 缺失，串口不可用", bad))
        elif link.get("maintenance") and not link["open"]:
            rows.append(("串口", "已让出给烧录（维护中，烧完自动重连）", warn))
        elif link["open"]:
            rows.append(("串口", "%s @%d  ●已连接（第%d次）"
                         % (link["port"], link["baud"], link["reopens"]), good))
        elif link["hint"]:
            rows.append(("串口", "%s 打开失败" % link["hint"], bad))
        else:
            rows.append(("串口", "未发现串口（等 /dev/ttyACM* 出现）", bad))
        rows.append(self._flash_row(good, bad, warn, plain))
        rows.append(("HTTP", "%s:%d  ●监听中  请求 %d"
                     % (self._lan_ip, http["port"], http["requests"]), good))
        if s["connected"]:
            rows.append(("ESP32", "状态帧 %d  最后 %s"
                         % (link["frames"], _fmt_age(link["frame_age_s"])), good))
        elif link["frames"]:
            rows.append(("ESP32", "失联！最后状态帧 %s" % _fmt_age(link["frame_age_s"]), bad))
        else:
            rows.append(("ESP32", "无状态帧（ESP32 未接入）", bad))
        rows.append(("底盘", "%s  %s"
                     % ("已标定" if s["calibrated"] else "未标定",
                        "运动中" if s["moving"] else "静止"),
                     good if s["calibrated"] else warn))
        rows.append(("坐标", "x=%d  y=%d mm" % (s["x"], s["y"]), plain))
        rows.append(("航向", "%.2f°" % s["heading_deg"], plain))
        arr = s["last_arrived"]
        if arr:
            rows.append(("最近到位", "%s (%d,%d) %.2f°  %s"
                         % ("平移" if arr["reason"] == 0 else
                            ("转向" if arr["reason"] == 1 else "看门狗"),
                            arr["x"], arr["y"], arr["yaw_deg"],
                            _fmt_age(time.time() - arr["at"])), plain))
        else:
            rows.append(("最近到位", "无", image.Color(140, 140, 140)))
        boot = s["boot"]
        if boot:
            rows.append(("BOOT", "reason=%d seq=%d  %s"
                         % (boot["reason"], boot["seq"],
                            _fmt_age(time.time() - boot["at"])), warn))
        else:
            rows.append(("BOOT", "无", image.Color(140, 140, 140)))
        rows.append(("命令", "发送 %d  执行 %d  超时 %d  拒绝 %d"
                     % (cmds["sent"], cmds["acked"], cmds["timeouts"], cmds["rejected"]),
                     bad if (cmds["timeouts"] or cmds["rejected"]) else plain))
        rows.append(("最近命令", cmds["last"] or "无", plain))
        raw = s["raw"]["lines"]
        if raw:
            rows.append(("ESP32输出", "%s  %s" % (_fmt_age(raw[-1]["age_s"]), raw[-1]["text"]),
                         image.Color(170, 170, 170)))
        else:
            rows.append(("ESP32输出", "（无文字输出）", image.Color(120, 120, 120)))
        return rows

    def _draw_rows(self, img, s):
        value_max = self._W - self._value_x - 8
        for (label, value, color), y in zip(self._rows(s), self._rows_y):
            self._draw_text(img, params.LABEL_X, y, label, image.Color(150, 150, 150))
            self._draw_text(img, self._value_x, y, value, color, max_w=value_max)
        img.draw_line(0, self._sep_y, self._W - 1, self._sep_y, image.Color(70, 70, 70))

    def _draw_events(self, img, s):
        self._draw_text(img, params.LABEL_X, self._event_hdr_y, "最近事件",
                        image.Color(150, 150, 150))
        events = s["events"][:params.EVENT_LINES]
        if not events:
            self._draw_text(img, params.LABEL_X, self._event_y0,
                            "（暂无）", image.Color(140, 140, 140))
        for i, ev in enumerate(events):
            y = self._event_y0 + i * params.LINE_H
            text = "%s  %s" % (_fmt_age(ev["age_s"]), ev["text"])
            self._draw_text(img, params.LABEL_X, y, text, image.COLOR_WHITE,
                            max_w=self._W - params.LABEL_X - 8)

    def _draw_footer(self, img, s):
        up = int(s["uptime_s"])
        text = "运行 %02d:%02d:%02d   时钟 %s   %dHz   截图 /screenshot" % (
            up // 3600, (up % 3600) // 60, up % 60,
            time.strftime("%H:%M:%S %Z"), params.UI_FPS)
        self._draw_text(img, params.LABEL_X, self._footer_y, text,
                        image.Color(140, 140, 140), max_w=self._W - params.LABEL_X - 8)

    # ── 触控 / 退出 ───────────────────────────────────────
    def _to_image(self, x, y):
        if self._disp is None:
            return x, y
        dw, dh = self._disp.width(), self._disp.height()
        if dw == 0 or dh == 0:
            return x, y
        return int(x * self._W / dw), int(y * self._H / dh)

    def _in_button(self, ix, iy):
        return (params.BTN_X <= ix <= params.BTN_X + params.BTN_W
                and params.BTN_Y <= iy <= params.BTN_Y + params.BTN_H)

    def _check_touch(self):
        """按下点必须在按钮内才算"按钮被按"（高亮与退出都以此为准）。

        曾经的写法是"屏幕任何位置按下都置 _btn_pressed"，结果点屏幕别处按钮也变黄。
        现在：按下点不在按钮内 → 不置位、不高亮；松开时还要求松开点仍在按钮内，
        这样"按在别处拖到按钮上再松手"也不会误退出。
        """
        if self._ts is None:
            return
        try:
            if not self._ts.available(0):
                return
            x, y, pressed = self._ts.read()
        except Exception:
            return
        ix, iy = self._to_image(x, y)
        inside = self._in_button(ix, iy)
        if pressed:
            self._btn_pressed = inside
            return
        if not self._btn_pressed:
            return
        self._btn_pressed = False
        if inside:
            print("[ui] 退出按钮点击 (%d,%d)，优雅退出" % (ix, iy), flush=True)
            self.request_exit()

    def request_exit(self):
        self._exit = True
        if HAVE_MAIX:
            try:
                maix_app.set_exit_flag(True)
            except Exception:
                pass

    def need_exit(self):
        if self._exit:
            return True
        if HAVE_MAIX:
            try:
                return bool(maix_app.need_exit())
            except Exception:
                return False
        return False

    # ── 截图（/screenshot 接口）────────────────────────────
    def request_shot(self, timeout=params.SHOT_TIMEOUT_S):
        """请界面线程把当前帧落盘，返回文件路径；无界面/超时返回 None。"""
        if not self.enabled:
            return None
        with self._shot_lock:
            self._shot_req = True
            self._shot_done = None
        deadline = time.time() + timeout
        while time.time() < deadline:
            with self._shot_lock:
                if self._shot_done:
                    return self._shot_done
            time.sleep(0.02)
        return None

    def _maybe_save_shot(self, img):
        with self._shot_lock:
            if not self._shot_req:
                return
            self._shot_req = False
        try:
            img.save(self._shot_path)
        except Exception as exc:
            print("[ui] 截图失败：%r" % (exc,), flush=True)
        ok = os.path.isfile(self._shot_path) and os.path.getsize(self._shot_path) > 0
        with self._shot_lock:
            self._shot_done = self._shot_path if ok else None
        if ok:
            print("[ui] 截图已保存 %s" % self._shot_path, flush=True)

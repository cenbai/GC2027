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

from . import params, protocol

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
            # 只选路不发包，目标地址不参与实际通信；用文档保留地址避免暗示真实网段
            s.connect(("203.0.113.1", 80))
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
        self._paused_for_task = False      # 任务执行期间暂停刷新的状态位
        self._shown_qr_code = None         # 本次任务已上屏的二维码任务码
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
        # 带缓存：image.string_size 在该平台上约 33ms/次，面板每帧要算十几次；
        # 缓存在 _compose 开头按帧清空（见 step/_begin_frame），保证同一帧内不重复计算。
        key = (font or "", text)
        cached = Panel._TEXT_W_CACHE.get(key)
        if cached is not None:
            return cached
        try:
            size = image.string_size(text, scale=1, thickness=-1, font=font or "")
            try:
                w = size.width()
            except Exception:
                w = int(size[0])
        except Exception:
            w = len(text) * 12
        if len(Panel._TEXT_W_CACHE) >= Panel._TEXT_W_CACHE_MAX:
            Panel._TEXT_W_CACHE.clear()
        Panel._TEXT_W_CACHE[key] = w
        return w

    @classmethod
    def _begin_frame(cls):
        """每帧清一次文本宽度缓存。

        为什么清：日志行每帧都在变，不清会无限增长；同一帧内同串只算一次已足够
        （二分查找的每次 mid 都是不同前缀，仍各算一次，但跨帧可复用）。
        """
        if len(cls._TEXT_W_CACHE) > cls._TEXT_W_CACHE_MAX // 2:
            cls._TEXT_W_CACHE.clear()

    # 文本宽度缓存：同一 (文本, 字体) 反复求宽很贵（image.string_size 实测 ~33ms/次），
    # 而面板每帧要算十几次。缓存把重复计算降到 0；键含字体，避免混用。
    _TEXT_W_CACHE = {}
    _TEXT_W_CACHE_MAX = 512

    def _clip(self, text, max_w, font=None):
        """把 text 裁到 max_w 内（超出加省略号）。

        ⚠ 2026-10-07 事故根因（**本函数是元凶**）：原实现是**逐字符回退**——
        每砍 1 个字符就调一次 _text_w（→ image.string_size，实测 33.4ms/次）。
        面板每帧要画一行「最新 ESP32 日志原文」（_draw_rows 的 "ESP32输出"），
        [RD] 行长 155 字符 ⇒ 单次裁剪 ~105 次 string_size ≈ **3.0s**；
        在**单核** MaixCAM 上主线程一直占着 GIL ⇒ 串口 reader 线程被钉住，
        4 字节的 ACK 帧来不及收 ⇒ 桥判"无应答" ⇒ /goto 中止整条路径
        （实机停在 (1198,2052)，2026-10-07）。
        修法：**二分查找**（O(log n) 次求宽）+ 宽度缓存 ⇒ 同长度从 ~105 次降到 ≤8 次，
        单帧从 ~3.0s 降到 ~0.2s 量级。二分与逐字符的边界语义一致（都取"最大可容纳"）。
        """
        font = self._body_font if font is None else font
        if self._text_w(text, font) <= max_w:
            return text
        # 二分最大可容纳前缀
        lo, hi = 0, len(text)                    # 不变式：text[:lo] + "…" 可容纳
        while lo < hi:
            mid = (lo + hi + 1) // 2
            if self._text_w(text[:mid] + "…", font) <= max_w:
                lo = mid
            else:
                hi = mid - 1
        return (text[:lo] + "…") if lo > 0 else "…"

    def _draw_text(self, img, x, y, text, color, font=None, max_w=None):
        if max_w is not None:
            text = self._clip(text, max_w, font)
        img.draw_string(x, y, text, color, font=font or "", wrap=False)

    # ── 渲染 ──────────────────────────────────────────────
    @staticmethod
    def _content_key(s):
        """把"画面上会显示成什么"压成一个可比较的键（内容不变就不重绘）。

        ⚠ 2026-10-07 事故：本面板每帧全量重绘 640×480，且 _clip 逐字符求宽，在单核
        MaixCAM 上把 GIL 钉死，饿死串口 reader ⇒ ACK 超时 ⇒ /goto 误判失败、中止整条路径。
        屏幕是调试面板，不该与运动控制抢那唯一的核。

        覆盖原则（重要）：**_draw_rows 里每一项都要能引起重绘**，否则会静默显示旧值——
        对调试面板而言那是新坑。所以这里覆盖 串口/烧录/HTTP/ESP32/底盘/坐标/航向/
        最近到位/BOOT/命令/最近命令/ESP32输出。
        变化频繁的"年龄"类取 **5 秒桶**：画面跟得上，又不会每帧都变（否则等于没省）。
        页脚有"运行时长/时钟"，故保留 **1 秒粒度**时间桶：空闲约 1Hz 重绘，不像死机。
        """
        link = s.get("serial") or {}
        cmds = s.get("cmds") or {}
        boot = s.get("boot") or {}
        arr = s.get("last_arrived") or {}
        rdr = s.get("radar") or {}
        raw = s.get("raw") or {}
        raw_lines = raw.get("lines") or []
        last_raw = (raw_lines[-1].get("text") if raw_lines else "") or ""
        evs = s.get("events") or []
        return (
            int(time.time()),                       # 1s 粒度：页脚时钟/运行时长要看得见在走
            s.get("x"), s.get("y"), round(s.get("heading_deg") or 0.0, 1),
            bool(s.get("moving")), bool(s.get("calibrated")), bool(s.get("radar_pose_ok")),
            bool(link.get("open")), link.get("port"), link.get("hint"), link.get("reopens"),
            link.get("last_error"), bool(link.get("maintenance")),
            int((link.get("frame_age_s") or 0) // 5),          # ESP32 行：5s 桶
            cmds.get("sent"), cmds.get("acked"), cmds.get("timeouts"),
            cmds.get("rejected"), cmds.get("last"),
            (s.get("http") or {}).get("requests"), int(s.get("uptime_s") or 0),
            boot.get("reason"), boot.get("seq"),
            arr.get("reason"), arr.get("x"), arr.get("y"), round(arr.get("yaw_deg") or 0.0, 1),
            len(rdr.get("obstacles") or []),
            last_raw, int(raw.get("bytes", 0) // 4096),        # 末条日志原文/字节量
            tuple((e.get("text"), int(e.get("age_s", 0) // 5)) for e in evs[-6:]),
            s.get("flash") if isinstance(s.get("flash"), dict) else None,
        )

    def step(self):
        if not self.enabled:
            time.sleep(0.2)
            return

        # 触控每拍都轮询：退出按钮不能被限流拖到失灵（它很便宜）。
        self._check_touch()

        # ── 任务执行期间【完全停掉屏幕刷新】（用户 2026-10-07 定案，最彻底的一招）──
        # 依据：MaixCAM 单核；面板一帧 _compose 实测 ≈570ms（draw_string 是纯软件渲染，
        # 中文字体每字符 ~0.7ms）。只要重绘与运动控制抢那唯一的核，串口 reader 就可能
        # 收不到 4 字节 ACK ⇒ 桥误判"无应答"⇒ 中止整条路径（实机停在 (1198,2052)）。
        # 与其反复调参，不如**任务期间零重绘**：真正的实时监视走网页
        # （http://<ip>:8080，HTTP 通道、不占这块屏），屏幕只是调试面板。
        # 任务期间只做两件廉价事：轮询触控（退出按钮不失灵）+ 每拍小睡，把 CPU 全让给串口。
        # 不做"任务结束立刻补画"的花哨逻辑：任务一结束 UI_TASK_RESUME_DELAY_MS 后自然恢复。
        if params.UI_PAUSE_WHILE_RUNNING and self._task_running():
            if not self._paused_for_task:
                self._paused_for_task = True
                print("[ui] 任务执行中：暂停屏幕刷新（把 CPU 让给串口/NAV）", flush=True)
            self._maybe_show_qr()
            time.sleep(0.05)
            return
        if self._paused_for_task:
            self._paused_for_task = False
            self._shown_qr_code = None
            self._last_key = None          # 恢复后强制重画一帧（补上任务期间的变化）
            self._next_draw_at = 0.0
            print("[ui] 任务结束：恢复屏幕刷新", flush=True)

        now = time.monotonic()
        # ── 硬性占空比上限（见 params.UI_MIN_PERIOD_MS 的推导）──────────
        # 单帧 _compose 实测 ≈570ms；若内容持续在变（日志每 200ms 一行），
        # 光靠 UI_FPS 挡不住连续重绘。这里强制"两帧至少隔 UI_MIN_PERIOD_MS"，
        # 保证任意两次重绘之间都留出 ≥1.5s 给串口 reader 收 ACK。
        # ⚠ 不可用 return 早退代替：那会让本帧被永久跳过而画面停更；
        #   这里是"推迟到到期再画"，到期后照常出图。
        if not getattr(self, "_shot_req", False):
            due = getattr(self, "_next_draw_at", 0.0)
            if now < due:
                time.sleep(min(0.05, due - now))
                return

        snap = self._bridge.snapshot()
        # 内容未变且上一帧已显示 ⇒ 跳过整帧重建（空闲 CPU 降到 ~0 的关键）
        key = self._content_key(snap)
        force = getattr(self, "_shot_req", False)      # 截图请求必须出图
        if (params.UI_REDRAW_ONLY_ON_CHANGE and not force
                and key == getattr(self, "_last_key", None)):
            return
        self._last_key = key
        t0 = time.monotonic()
        img = self._compose(snap)
        self._maybe_save_shot(img)
        try:
            self._disp.show(img)
        except Exception:
            pass
        # 下一帧最早何时可画：既不低于 UI_MIN_PERIOD_MS，也把本帧实际耗时算进去
        # （保证"重绘占用的时间 + 间隔"里始终有足够的空隙留给串口）。
        gap = max(params.UI_MIN_PERIOD_MS / 1000.0, 0.0)
        self._next_draw_at = time.monotonic() + gap

    def _maybe_show_qr(self):
        """任务执行期间只上屏一次二维码任务码（命题要求显示）。

        任务期面板整体暂停以让出 CPU；这里只做一次最小画面，不重绘整块面板。
        """
        if not self.enabled or self._disp is None:
            return
        try:
            qr = (self._bridge.snapshot().get("qr_task_code") or {}).get("text")
        except Exception:
            return
        if not qr or qr == self._shown_qr_code:
            return
        try:
            img = image.Image(self._W, self._H, image.Format.FMT_RGB888)
            img.draw_rect(0, 0, self._W, self._H, image.Color(0, 0, 0), -1)
            title = "二维码任务码"
            tw = self._text_w(title, self._title_font)
            img.draw_string((self._W - tw) // 2, 150, title,
                            image.Color(0, 220, 80), font=self._title_font, wrap=False)
            cw = self._text_w(qr, self._body_font)
            img.draw_string((self._W - cw) // 2, 230, qr,
                            image.COLOR_WHITE, font=self._body_font, wrap=False)
            self._disp.show(img)
            self._shown_qr_code = qr
        except Exception as exc:
            print("[ui] 任务码上屏失败：%r" % (exc,), flush=True)

    @staticmethod
    def _task_running():
        """是否有任务正在执行（/goto 调试序列 或 routine 异步执行器）。

        /goto 用 sequence.SEQ_LOCK；赛时 /run 与 /routine 异步序列用 routine.is_running()。
        两者任一为真都暂停屏幕重绘，把 CPU 让给串口/ESP 链路。
        不猜、不看状态帧；import 失败（极旧部署）时按"没有任务"处理。
        """
        try:
            from . import sequence, routine
            return sequence.is_active() or routine.is_running()
        except Exception:
            try:
                from . import sequence
                return sequence.is_active()
            except Exception:
                return False

    def _compose(self, s):
        self._begin_frame()          # 文本宽度缓存按帧复位（见 _text_w 的性能说明）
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
            # reason 三态口径以 protocol.ARRIVED_REASON 为唯一来源（2=无法执行）；
            # 屏幕上只取主词（括号里的细分留给 /status 与事件日志），否则一行放不下。
            kind = protocol.ARRIVED_REASON.get(arr["reason"], "reason=%d" % arr["reason"])
            kind = kind.split("（")[0]
            rows.append(("最近到位", "%s (%d,%d) %.2f°  %s"
                         % (kind, arr["x"], arr["y"], arr["yaw_deg"],
                            _fmt_age(time.time() - arr["at"])),
                         plain if arr["reason"] != 2 else warn))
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

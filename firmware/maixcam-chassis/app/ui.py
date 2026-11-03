# -*- coding: utf-8 -*-
"""屏幕面板：两个页面 —— 默认页「一键启动页」+ 调试页（布局常量见 params.py）。

页面口径（用户 2026-11-03 定案）：
  · 默认页 = 一键启动页（app/ui_start.py）：右列两格正方形（启停区切换键 / debug）+ 左侧
    整块红色"一键启动"，文字顺时针 90°（三格内 45px、红块 120px 两行）；**本页不提供退出
    按钮** —— 车上只有"发车/进调试"两个动作，误触退出会让赛时 app 消失。
  · 调试页 = 本文件原有面板：顶栏左侧「返回」+「退出」两个按钮 + 标题 + 调试信息 + 事件 +
    页脚。「返回」回一键启动页（不退 app）；「退出」优雅退出整个 app。两个按钮**只在调试页**
    绘制与响应（规格："仅点击进入 debug 页后才显示其退出按钮"）。

调试页布局红线：退出按钮只占顶栏左侧，标题在其右侧，调试信息从顶栏之下开始 ——
三块区域互不相交（按钮底边 41 < 顶栏底边 47 < 信息区顶边 55）。

界面图与屏幕同为 640x480（实测 display.Display() 尺寸），触控坐标按显示尺寸
等比映射一次，屏/图尺寸不等时也不会错位。
"""

import gc
import os
import socket
import threading
import time

from . import params, protocol, ui_start

try:
    from maix import app as maix_app
    from maix import display, image, touchscreen
    HAVE_MAIX = True
except Exception:      # 桌面上无 maix：桥照跑，只是没有界面
    maix_app = display = image = touchscreen = None
    HAVE_MAIX = False

# 推帧失败后的重试间隔（秒）：VO 拿不到 VB 块时不能就此永久停更（见 Panel._show）
SHOW_RETRY_S = 0.2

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
    def __init__(self, bridge, flash=None, routine=None):
        self._bridge = bridge
        self._flash = flash
        # 与 httpd 共享的序列执行器：一键启动走的就是 POST /run 那条链（同一个实例、同一套校验）
        self._routine = routine
        self._disp = None
        self._ts = None
        self._canvas = None              # 复用的整帧画布（见 _canvas_image）
        self._show_fail = 0              # 连续推帧失败次数（首帧/每 50 次打日志）
        # 重绘计数诊断：静态页若出现持续重绘，单核会被吃掉（每 60s 打一行，成本可忽略）
        self._win_n = 0
        self._win_t0 = time.monotonic()
        self._np_buf = None              # numpy 画布后备（不让画布占 VB 池，见 _canvas_image）
        self._W = self._H = 0
        self._body_font = ""
        self._title_font = ""
        self._rows_y = []
        self._value_x = params.LABEL_X + params.LABEL_MIN_W
        self._sep_y = 0
        self._event_hdr_y = 0
        self._event_y0 = 0
        self._footer_y = 0
        self._btn_pressed = None         # 调试页顶栏按住的按钮：'exit'/'back'/None
        self._exit = False
        # ── 页面状态（默认页 = 一键启动页；退出按钮只在调试页）──
        self._page = ui_start.PAGE_START
        self._zone = 1                   # 当前选中的启停区（1|2）
        self._pressed = None             # 启动页当前按住的按钮（'zone1'/'zone2'/'debug'/'start'）
        self._msg = ""                   # 启动页状态行（最近一次操作结果）
        self._rot_ok = False             # 启动页竖排文字是否可用（prepare() 自检结果）
        self._arm_ready = False          # 机械臂是否已校准（决定动作格显示 debug / 一键校准）
        self._arm_calib_busy = False     # 一键校准进行中（0x25 固件侧同步阻塞，放后台线程）
        self._paused_for_task = False      # 任务执行期间暂停刷新的状态位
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
        self._rot_ok, rot_why = ui_start.prepare()
        if self._rot_ok:
            print("[ui] 启动页文字：顺时针 90° 可用（rotate(%d)）；切换键 %d/%dpx、debug %dpx、"
                  "红块 %dpx 两行"
                  % (ui_start._ROT_ANGLE[0], params.FONT_ZONE_TEXT_SIZE,
                     params.FONT_ZONE_DIGIT_SIZE, params.FONT_BIG_SIZE,
                     params.FONT_HUGE_SIZE), flush=True)
        else:
            print("[ui] ⚠ 启动页文字旋转不可用（%s）：降级为水平标签，方块布局不变"
                  % (rot_why,), flush=True)
        self.enabled = True
        # 臂校准态：0x05 状态帧不报，必须回读一次 0x28 才知道绿格该显示 debug 还是「一键校准」
        self._refresh_arm_state()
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
            # 一键启动页的标签字体：不注册的话 draw_string(font="cjk45") 在板上直接抛
            # RuntimeError: font not load（2026-11-03 首次实机部署实测）。
            # 三格按钮 = 45px；红块「一键启动」两行 = 120px。
            image.load_font(params.FONT_BIG, path, params.FONT_BIG_SIZE)
            image.load_font(params.FONT_HUGE, path, params.FONT_HUGE_SIZE)
            image.load_font(params.FONT_ZONE_TEXT, path, params.FONT_ZONE_TEXT_SIZE)
            image.load_font(params.FONT_ZONE_DIGIT, path, params.FONT_ZONE_DIGIT_SIZE)
            image.load_font(params.FONT_SMALL, path, params.FONT_SMALL_SIZE)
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
    def _content_key(self, s):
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
        # 启动页：内容 = 选中区 / 按下态 / 状态行，全是静态内容 ⇒ 不变就零重绘（把核留给串口）
        if self._page == ui_start.PAGE_START:
            self._arm_ready = self._arm_calibrated(s)
            return ("start", self._zone, self._pressed, bool(self._arm_ready),
                    bool(self._task_running()), self._elapsed_text(),
                    tuple(self._status_lines()))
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
            self._btn_pressed,               # 顶栏按钮按下态（按下/松手都要立刻重画）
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
        now0 = time.monotonic()
        if now0 - self._win_t0 >= 60.0:
            print("[ui] 近 %.0fs 重绘 %d 帧（内容不变不重绘）"
                  % (now0 - self._win_t0, self._win_n), flush=True)
            self._win_t0, self._win_n = now0, 0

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
                # 任务里会开相机扫二维码（画布已走 numpy，不与 VO 抢 VB 池）
                print("[ui] 任务执行中：暂停屏幕刷新（把 CPU 让给串口/NAV）", flush=True)
            # 任务期整页停刷：屏幕停在发车时那一帧（红块=急停），把单核让给串口/NAV。
            # 这里**不再**画任务码页（2026-11-03 定案）：任务码的显示载体是车上 TJC 串口屏
            # （固件 0x41 DISPLAY_STATE），桥屏幕没必要再画一遍，而原来那张黑底小字的页在
            # 停刷窗口里就是操作员看到的“扫码后黑屏”。
            time.sleep(0.05)
            return
        if self._paused_for_task:
            self._paused_for_task = False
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
        t0 = time.monotonic()
        img = self._compose(snap)
        self._win_n += 1
        self._maybe_save_shot(img)
        shown = self._show(img)
        # 只有真的推上屏才算"已显示"：原来先记 key 再 show、失败还 pass，导致
        # show 一旦失败（VO 取不到 VB 块，实测 Can't acquire vb block size:921600），
        # 内容又不变就永远不会重画 ⇒ 屏幕永久冻在旧帧，点任何按钮都像失灵。
        self._last_key = key if shown else None
        # 下一帧最早何时可画：既不低于 UI_MIN_PERIOD_MS，也把本帧实际耗时算进去
        # （保证"重绘占用的时间 + 间隔"里始终有足够的空隙留给串口）。
        gap = max(self._min_period_ms() / 1000.0, 0.0)
        self._next_draw_at = time.monotonic() + (gap if shown else SHOW_RETRY_S)


    def _task_running(self):
        """是否有任务正在执行（/goto 调试序列 或 routine 异步执行器）。

        两个判据都**只取真实状态**：sequence.SEQ_LOCK（/goto 同步序列）与本机序列执行器
        Routine（/run 赛时一键，实例由 __main__ 建好后共享进来）。
        ⚠ 2026-11-03 修正：原实现写的是模块级 `routine.is_running()`，而 routine.py 只有
        类方法 Routine.is_running() —— 那行一直抛 AttributeError 被 except 吞掉，等于
        "/run 期间暂停屏幕刷新"从未生效；接一键启动时一并改正（否则一按启动，屏幕继续
        以 0.57s/帧软光栅，串口 reader 收不到 ACK ⇒ 误判无应答）。
        """
        try:
            from . import sequence
            if sequence.is_active():
                return True
        except Exception:
            pass
        r = self._routine
        if r is not None:
            try:
                return bool(r.is_running())
            except Exception:
                return False
        return False

    def _canvas_image(self):
        """复用的整帧画布（640×480 RGB888）。

        ⚠ 为什么不用 `image.Image()`：板上 640x480x3 的图从 **VB 池 2** 分配，而那个池总共只有
        2 块（实测 `relese PoolId: 2, BlkSize: 921600, BlkCnt: 2`），刚好是显示 VO 双缓冲的份额。
        我们自己再占一块 ⇒ VO 拿不到块 ⇒ `vb_ioctl_get_block NG`、`display.show()` 却仍返回
        ERR_NONE（屏幕停在旧帧/黑屏，靠返回值发现不了）。
        所以画布走 numpy 缓冲区 + `cv2image(copy=False)`（通用内存，不占 VB 池），把 2 块 VO
        缓冲完整留给显示；numpy 不可用时才回落 image.Image。
        """
        if (self._canvas is not None and self._canvas.width() == self._W
                and self._canvas.height() == self._H):
            return self._canvas
        self._canvas = None
        self._np_buf = None
        try:
            import numpy as np
            self._np_buf = np.zeros((self._H, self._W, 3), dtype=np.uint8)
            # copy=False：直接复用 numpy 缓冲区（必须自己持有 _np_buf，否则会被 GC 掉）
            self._canvas = image.cv2image(self._np_buf, bgr=False, copy=False)
            print("[ui] 画布走 numpy（不占 VB 池，把 VO 双缓冲留给显示）", flush=True)
        except Exception as exc:
            print("[ui] numpy 画布不可用（%r）：回落 image.Image（可能与 VO 抢 VB 块）"
                  % (exc,), flush=True)
            self._canvas = image.Image(self._W, self._H, image.Format.FMT_RGB888)
        return self._canvas

    def _rebuild_display(self, why=""):
        """破坏性重建显示：**先释放旧 Display，再新建**。

        为什么必须这个顺序（2026-11-03 实机实测两次）：旧对象还活着时 `display.Display()`
        必然失败 —— `[mmf_add_vo_channel2] vi bind vpss failed` → `display open failed`，
        而失败对象的析构会执行 `maix multi-media driver released`，屏幕直接黑死。
        先用在这里：任务里开过相机扫码之后，`display.show()` 仍返回 ERR_NONE 但屏幕是黑的
        （VO 被解绑），只有重建 VO 才能恢复。
        """
        if not HAVE_MAIX or display is None:
            return False
        old = self._disp
        self._disp = None
        self._canvas = None
        self._np_buf = None
        try:
            del old
        except Exception:
            pass
        gc.collect()
        time.sleep(0.3)
        try:
            self._disp = display.Display()
            self._W, self._H = self._disp.width(), self._disp.height()
            self._compute_layout()
            print("[ui] 显示已破坏性重建%s（OK）" % (("：" + why) if why else ""),
                  flush=True)
            return True
        except Exception as exc:
            print("[ui] 显示重建失败：%r（屏幕可能保持黑屏，需重启 app）" % (exc,),
                  flush=True)
            return False

    def _show(self, img):
        """把一帧推给屏幕，**返回是否成功**（原来 except: pass 把失败吞了）。

        display.show() 返回 maix.err.Err：0=成功，非 0=没推上去（VO 拿不到 VB 块等）。
        失败必须让调用方知道，否则 `_last_key` 会被误记成已显示，画面永久冻住。
        """
        if self._disp is None:
            return False
        try:
            ret = self._disp.show(img)
        except Exception as exc:
            ret = exc
        ok = True
        try:
            ok = (int(ret) == 0)
        except Exception:
            ok = False if isinstance(ret, Exception) else True
        if ok:
            self._show_fail = 0
            return True
        self._show_fail += 1
        # 只在**确有推帧失败**时做一次破坏性重建（是自愈，不是常规路径）
        if self._show_fail == 3:
            self._rebuild_display("推帧连续失败 3 次")
        if self._show_fail == 1 or self._show_fail % 50 == 0:
            print("[ui] ⚠ 显示推送失败第 %d 次（%r）：屏幕可能停在旧帧，%.1fs 后重试"
                  % (self._show_fail, ret, SHOW_RETRY_S), flush=True)
        return False

    def _compose(self, s):
        self._begin_frame()          # 文本宽度缓存按帧复位（见 _text_w 的性能说明）
        img = self._canvas_image()
        img.draw_rect(0, 0, self._W, self._H, ui_start.rgb(0, 0, 0), -1)
        if self._page == ui_start.PAGE_START:
            # 一键启动页：只画矩形 + 预渲染标签位图（无 draw_string 主字体），且**不画退出按钮**
            ui_start.draw(img, self._W, self._H, self._zone, self._pressed,
                          self._status_lines(), arm_ready=self._arm_ready,
                          stop_mode=self._task_running(), elapsed=self._elapsed_text())
            return img
        self._draw_top_bar(img, s)
        self._draw_rows(img, s)
        self._draw_events(img, s)
        self._draw_footer(img, s)
        return img

    def _draw_top_button(self, img, x, y, w, h, label, fill, border, pressed):
        """顶栏按钮：按下变黄框（反馈），否则用各自语义色（退出红 / 返回绿）。"""
        color = image.COLOR_YELLOW if pressed else border
        img.draw_rect(x, y, w, h, ui_start.rgb(*fill), -1)
        img.draw_rect(x, y, w, h, color, params.BTN_BORDER)
        tw = self._text_w(label, self._body_font)
        th = params.FONT_BODY_SIZE
        img.draw_string(x + (w - tw) // 2, y + (h - th) // 2, label, color,
                        font=self._body_font, wrap=False)

    def _draw_top_bar(self, img, s):
        # 退出（退 app）+ 返回（回一键启动页）：都只占顶栏左侧，与标题/信息区不重叠
        self._draw_top_button(img, params.BTN_X, params.BTN_Y, params.BTN_W, params.BTN_H,
                              "退出", (70, 0, 0), image.COLOR_RED,
                              self._btn_pressed == "exit")
        self._draw_top_button(img, params.BACK_BTN_X, params.BACK_BTN_Y,
                              params.BACK_BTN_W, params.BACK_BTN_H,
                              "返回", (0, 45, 20), ui_start.rgb(0, 200, 90),
                              self._btn_pressed == "back")
        # 标题：按钮右侧
        title = "%s v%s" % (params.APP_NAME, params.APP_VERSION)
        max_w = self._W - params.TITLE_X - 8
        self._draw_text(img, params.TITLE_X, params.TITLE_Y, title,
                        image.COLOR_WHITE, self._title_font, max_w)
        img.draw_line(0, params.TOP_BAR_H, self._W - 1, params.TOP_BAR_H,
                      ui_start.rgb(90, 90, 90))

    def _flash_row(self, good, bad, warn, plain):
        """烧录状态行：烧录是高频操作，屏幕上必须一眼看到进度与结果。"""
        if self._flash is None:
            return ("烧录", "未启用（FLASH_ENABLE=0）", ui_start.rgb(140, 140, 140))
        f = self._flash.snapshot()
        phase = f["phase"]
        if phase == "idle":
            if f["ok"] is False:
                return ("烧录", "上次失败：%s" % (f["error"] or "?"), bad)
            if f["ok"] is True:
                return ("烧录", "上次成功 · %s" % f["firmware_path"].split("/")[-1], good)
            return ("烧录", "空闲（POST /esp/firmware 上传后 /esp/flash）",
                    ui_start.rgb(140, 140, 140))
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
            rows.append(("最近到位", "无", ui_start.rgb(140, 140, 140)))
        boot = s["boot"]
        if boot:
            rows.append(("BOOT", "reason=%d seq=%d  %s"
                         % (boot["reason"], boot["seq"],
                            _fmt_age(time.time() - boot["at"])), warn))
        else:
            rows.append(("BOOT", "无", ui_start.rgb(140, 140, 140)))
        rows.append(("命令", "发送 %d  执行 %d  超时 %d  拒绝 %d"
                     % (cmds["sent"], cmds["acked"], cmds["timeouts"], cmds["rejected"]),
                     bad if (cmds["timeouts"] or cmds["rejected"]) else plain))
        rows.append(("最近命令", cmds["last"] or "无", plain))
        raw = s["raw"]["lines"]
        if raw:
            rows.append(("ESP32输出", "%s  %s" % (_fmt_age(raw[-1]["age_s"]), raw[-1]["text"]),
                         ui_start.rgb(170, 170, 170)))
        else:
            rows.append(("ESP32输出", "（无文字输出）", ui_start.rgb(120, 120, 120)))
        return rows

    def _draw_rows(self, img, s):
        value_max = self._W - self._value_x - 8
        for (label, value, color), y in zip(self._rows(s), self._rows_y):
            self._draw_text(img, params.LABEL_X, y, label, ui_start.rgb(150, 150, 150))
            self._draw_text(img, self._value_x, y, value, color, max_w=value_max)
        img.draw_line(0, self._sep_y, self._W - 1, self._sep_y, ui_start.rgb(70, 70, 70))

    def _draw_events(self, img, s):
        self._draw_text(img, params.LABEL_X, self._event_hdr_y, "最近事件",
                        ui_start.rgb(150, 150, 150))
        events = s["events"][:params.EVENT_LINES]
        if not events:
            self._draw_text(img, params.LABEL_X, self._event_y0,
                            "（暂无）", ui_start.rgb(140, 140, 140))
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
                        ui_start.rgb(140, 140, 140), max_w=self._W - params.LABEL_X - 8)

    # ── 触控 / 退出 ───────────────────────────────────────
    def _to_image(self, x, y):
        if self._disp is None:
            return x, y
        dw, dh = self._disp.width(), self._disp.height()
        if dw == 0 or dh == 0:
            return x, y
        return int(x * self._W / dw), int(y * self._H / dh)

    @staticmethod
    def _in_rect(ix, iy, rect):
        x, y, w, h = rect
        return x <= ix <= x + w and y <= iy <= y + h

    def _top_button_at(self, ix, iy):
        """调试页顶栏按钮命中：'exit'（退 app）/ 'back'（回一键启动页）/ None。"""
        if self._in_rect(ix, iy, (params.BTN_X, params.BTN_Y, params.BTN_W, params.BTN_H)):
            return "exit"
        if self._in_rect(ix, iy, (params.BACK_BTN_X, params.BACK_BTN_Y,
                                  params.BACK_BTN_W, params.BACK_BTN_H)):
            return "back"
        return None

    def _check_touch(self):
        """触控分派：调试页 = 顶栏「返回/退出」；启动页 = 四个按钮（启动页没有退出按钮）。

        点击判定沿用原语义：**按下点与松开点都落在同一个按钮里**才算一次点击
        （按在别处拖到按钮上再松手不触发，避免误触把 app 退掉）。
        每拍最多消化 8 条事件：主循环节拍 UI_LOOP_S=50ms，正常一拍 0~1 条；
        上限只是防"读不空"时把主循环卡死。
        """
        if self._ts is None:
            return
        for _ in range(8):
            try:
                if not self._ts.available(0):
                    return
                x, y, pressed = self._ts.read()
            except Exception:
                return
            self._touch_event(*self._to_image(x, y), pressed)

    def _touch_event(self, ix, iy, pressed):
        if self._page == ui_start.PAGE_START:
            action = ui_start.hit(ix, iy, self._W, self._H)
            if pressed:
                if action != self._pressed:
                    self._pressed = action
                    self._invalidate()          # 按下反馈：立刻出黄框，不等节流
                return
            was, self._pressed = self._pressed, None
            if was is None:
                return
            self._invalidate()
            if action == was:
                print("[ui] 启动页点击 %s (%d,%d)" % (was, ix, iy), flush=True)
                self._activate(was)
            return
        # 调试页顶栏：返回 / 退出（按下点与松开点都在同一按钮内才触发）
        target = self._top_button_at(ix, iy)
        if pressed:
            if target != self._btn_pressed:
                self._btn_pressed = target
                self._invalidate()          # 按下反馈：下一拍出黄框
            return
        was, self._btn_pressed = self._btn_pressed, None
        if was is None:
            return
        self._invalidate()
        if target != was:
            return
        if was == "exit":
            print("[ui] 退出按钮点击 (%d,%d)，优雅退出" % (ix, iy), flush=True)
            self.request_exit()
        else:
            print("[ui] 返回按钮点击 (%d,%d)，回一键启动页" % (ix, iy), flush=True)
            self._page = ui_start.PAGE_START
            self._msg = ""
            self._draw_now()

    # ── 一键启动页：动作 / 状态行 / 立即出图 ─────────────────
    def _activate(self, action):
        """启动页按钮被点中（按下点与松开点都在同一按钮内）后的动作。"""
        if action == "zone":
            # 一个键一个启停区：点一下在 1 / 2 之间切换（面板上直接显示当前值）
            self._zone = 2 if int(self._zone) == 1 else 1
            self._msg = ""
            print("[ui] 启停区切到 %d%s" % (self._zone,
                  "（任务执行中，跑完生效）" if self._paused_for_task else ""), flush=True)
            self._invalidate()
            self._draw_now()
            self._reseed_zone()        # 切区立刻重播种（见方法注释：这是走廊被污染的真根因）
            return
        if action == "debug":
            # 用实时快照判定，而不是上一帧缓存的 _arm_ready（首次点按可能还没出过帧）
            try:
                self._arm_ready = self._arm_calibrated(self._bridge.snapshot())
            except Exception:
                pass
            if not self._arm_ready:
                # 动作格此刻显示的是「一键校准」：未校准点它就是校准，而不是进调试页
                self._start_arm_calibrate()
                return
            self._page = ui_start.PAGE_DEBUG
            self._msg = ""
            print("[ui] 进入调试页（退出按钮只在调试页显示）", flush=True)
            self._invalidate()
            self._draw_now()
            return
        if action == "start":
            # 同一块红键两种语义：任务/序列在跑时它是「急停」，否则是「一键启动」
            if self._task_running():
                self._stop()
            else:
                self._start_mission()

    @staticmethod
    def _arm_calibrated(s):
        """机械臂是否已校准：以固件 `arm_is_calibrated()` 为准。

        两条来源（都是固件真值，不是猜）：
          ① 0x28 ARM_POS 的 flags bit3 → snapshot.arm_pos.calibrated —— 回读轴状态时带出来，
             优先级最高（实机：arm_calib=null 但臂其实已校准，只看 zeroed 会误判成未校准）；
          ② 0x30 校准结果的 zeroed —— 跑完 0x25 才有，作为没有回读时的退路。
        两者都缺（含 ESP32 复位后 bridge 主动置空）⇒ 未校准。
        """
        arm_pos = (s or {}).get("arm_pos") or {}
        if "calibrated" in arm_pos:
            return bool(arm_pos.get("calibrated"))
        cal = (s or {}).get("arm_calib") or {}
        return bool(cal.get("zeroed"))

    def _refresh_arm_state(self):
        """一次性回读臂状态（0x27 → 0x28），把固件真实的 arm_is_calibrated() 拿到手。

        为什么必须主动问：0x05 状态帧里没有「臂已校准」位，0x30 只在本机跑过 0x25 之后才出现；
        不问一次，面板会一直误以为未校准、把绿格显示成「一键校准」。
        这是**事件驱动的一次读取**（启动 / 校准后），不是周期轮询，不增加串口常态负担。
        """
        def _run():
            try:
                self._bridge.query_arm_pos(0, timeout=params.CMD_TIMEOUT_S)
            except Exception as exc:
                print("[ui] 臂状态回读失败（不影响其它功能）：%r" % (exc,), flush=True)
            try:
                self._arm_ready = self._arm_calibrated(self._bridge.snapshot())
            except Exception:
                pass
            self._invalidate()

        threading.Thread(target=_run, daemon=True).start()

    def _reseed_zone(self):
        """切换启停区时**立刻重播种**（0x06 带航向），不等一键启动。

        为什么必须在这一刻做（用户 2026-11-03 定案，赛场可用性优先）：
        ESP32 上电默认把车播种在启停区1/朝西；若实车其实停在启停区2，那么从开机到第一次
        一键启动之间采集的雷达点，全部是以"启停区1"为基准算出来的。等一键启动才重锚到
        启停区2，那些点的数值就指向了错误位置（场外的东西被当成场内障碍），而固件里
        Avoid 的点集是只增不减的 ⇒ 走廊被永久污染 ⇒ AVOID_ERR_NO_PATH ⇒ 到站 reason=2
        停车。切区即重播种，保证**任何一次采集之前**坐标系已经是对的。
        """
        if self._routine is not None:
            try:
                if self._routine.is_running():
                    self._msg = "任务执行中：切区不重播种（跑完再切）"
                    print("[ui] 切区未重播种：序列在跑", flush=True)
                    self._draw_now()
                    return
            except Exception:
                pass
        try:
            st = self._bridge.snapshot()
        except Exception:
            st = {}
        if st.get("moving"):
            self._msg = "车在动：切区未重播种（停稳后再切）"
            print("[ui] 切区未重播种：车在动", flush=True)
            self._draw_now()
            return
        if not st.get("connected"):
            self._msg = "串口未连：切区未重播种"
            print("[ui] 切区未重播种：串口未连", flush=True)
            self._draw_now()
            return
        zone = params.ZONES.get(int(self._zone)) or {}
        if not zone:
            return
        self._msg = "启停区%d：重播种中…" % int(self._zone)
        self._draw_now()

        def _run():
            try:
                from . import routine as routine_mod
                routine_mod._calib(self._bridge, float(zone["x"]), float(zone["y"]),
                                   float(params.RUN_DEFAULT_HEADING_DEG))
                msg = "启停区%d：已重播种（%.0f,%.0f,%.0f°），旧障碍点已作废" % (
                    int(self._zone), float(zone["x"]), float(zone["y"]),
                    float(params.RUN_DEFAULT_HEADING_DEG))
            except Exception as exc:
                msg = "重播种失败：%s" % (exc,)
            self._msg = msg
            print("[ui] %s" % msg, flush=True)
            self._invalidate()
            self._draw_now()

        threading.Thread(target=_run, daemon=True).start()

    def _stop(self):
        """红块此刻是「急停」：发 0x02 STOP（与 POST /stop 同一条命令）。

        bridge.send() 见到 0x02 会自增 sequence_epoch ⇒ 正在跑的 routine / /goto 序列随上下文
        失效中止；固件侧 USB RX 任务置中断标志 ≤2ms 停下阻塞动作。
        ACK 只等 0.5s：帧在 send() 第一时间就写出去了，物理停车不等 ACK；
        但**未确认就如实说未确认**，不编造"已停"。
        """
        self._msg = "急停：已下发，等待确认…"
        print("[ui] 红块=急停：下发 0x02 STOP", flush=True)
        self._invalidate()
        self._draw_now(force=True)
        try:
            written, acked, status = self._bridge.send("STOP", protocol.pack_stop(),
                                                      timeout=0.5)
        except Exception as exc:
            self._msg = "急停发送异常：%r" % (exc,)
        else:
            if not written:
                self._msg = "急停失败：串口未连接（停止帧未发出！）"
            elif not acked:
                self._msg = "急停：停止帧已发，ESP32 未在 0.5s 内回 ACK"
            elif status != 1:
                self._msg = "急停：命令已受理但停止帧未全部投递"
            else:
                self._msg = "急停已确认（0x02 ACK）"
        print("[ui] %s" % self._msg, flush=True)
        self._invalidate()
        self._draw_now(force=True)

    def _start_arm_calibrate(self):
        """未校准时的「一键校准」：发 0x25 完整校准（与 POST /arm_calibrate 同一条命令）。

        ⚠ 固件侧同步阻塞（最长 ~90s，params.ARM_CALIB_TIMEOUT_S）⇒ 必须放后台线程：
        在界面线程里等会把整屏卡死（连 ACK 都可能来不及收）。
        """
        if self._arm_calib_busy:
            self._msg = "机械臂校准进行中…"
            print("[ui] 一键校准：已有校准在跑，忽略重复点按", flush=True)
            self._draw_now()
            return
        if self._routine is not None:
            try:
                if self._routine.is_running():
                    self._msg = "任务执行中：校准被拒（等任务结束再校准）"
                    print("[ui] 一键校准被拒：序列在跑", flush=True)
                    self._draw_now()
                    return
            except Exception:
                pass
        self._arm_calib_busy = True
        self._msg = "机械臂校准中…（最长约 90s）"
        print("[ui] 未校准 → 一键校准：0x25 ARM_CALIBRATE", flush=True)
        self._draw_now()
        threading.Thread(target=self._arm_calibrate_worker, daemon=True).start()

    def _arm_calibrate_worker(self):
        """后台跑 0x25 并如实回报：结果只认 0x30 的 zeroed，不看"ACK 成功"就当校准好了。"""
        msg = "校准结束"
        try:
            written, acked, status = self._bridge.send(
                "ARM_CALIBRATE", protocol.pack_arm_calibrate(),
                timeout=params.ARM_CALIB_TIMEOUT_S)
            if status == "maintenance":
                msg = "校准被拒：串口维护中（桥内烧录）"
            elif not written:
                msg = "校准失败：串口未连接"
            elif not acked:
                msg = "校准失败：ESP32 无应答（超时，动作可能仍在跑）"
            elif status != 1:
                msg = "校准被拒（轴离线/有轴在动/维护态）"
            else:
                try:
                    cal = (self._bridge.snapshot() or {}).get("arm_calib") or {}
                except Exception:
                    cal = {}
                if cal.get("zeroed"):
                    msg = "机械臂校准完成"
                else:
                    msg = ("校准结束但未归零：lift_reason=%s ext_reason=%s"
                           % (cal.get("lift_reason"), cal.get("ext_reason")))
        except Exception as exc:
            msg = "校准异常：%r" % (exc,)
        finally:
            self._arm_calib_busy = False
            self._msg = msg
            print("[ui] 一键校准：%s" % msg, flush=True)
            # 校准结果既看 0x30(zeroed) 也看 0x28(calibrated)：回读一次把面板状态对齐固件
            try:
                self._bridge.query_arm_pos(0, timeout=params.CMD_TIMEOUT_S)
                self._arm_ready = self._arm_calibrated(self._bridge.snapshot())
            except Exception:
                pass
            self._invalidate()
            self._draw_now()

    def _start_mission(self):
        """一键启动 = POST /run 的同一条执行链（同一个 Routine 实例、同一套 zone 校验）。

        桥侧没有第二条赛时通路：routine.start(bridge, "fallback", zone) 就是 /run 干的事
        （校验 zone → 起线程 → 站点序列 + 站内物料动作）。面板只负责"选哪个启停区"。
        """
        if self._routine is None:
            self._msg = "一键启动不可用：面板未接序列执行器"
            print("[ui] 一键启动不可用：Panel 没拿到 Routine 实例", flush=True)
            self._draw_now()
            return
        try:
            from . import sequence
            if sequence.is_active():
                self._msg = "调试序列执行中：等它结束后再启动"
                print("[ui] 一键启动被拒：/goto 调试序列执行中", flush=True)
                self._draw_now()
                return
        except Exception:
            pass
        try:
            st = self._routine.start(self._bridge, "fallback", zone=self._zone)
            self._msg = "已启动 启停区%d（共 %s 步）" % (self._zone, st.get("total"))
            print("[ui] 一键启动：zone=%d routine=%s total=%s"
                  % (self._zone, st.get("name"), st.get("total")), flush=True)
        except Exception as exc:
            self._msg = "启动被拒：%s" % (exc,)
            print("[ui] 一键启动失败：%r" % (exc,), flush=True)
        self._draw_now()

    def _elapsed_text(self):
        """本次全程用时（只在**完整跑完且无 error** 时给）："全程 3:42"。

        数据来自序列执行器自己的 started_at/finished_at（/routine 同源），不另记时间：
        面板启动与 HTTP /run 启动都能覆盖，且不依赖 UI 线程时钟。
        """
        r = self._routine
        if r is None:
            return ""
        try:
            st = r.snapshot()
        except Exception:
            return ""
        if not st or not st.get("done") or st.get("error"):
            return ""
        t0, t1 = st.get("started_at"), st.get("finished_at")
        try:
            secs = float(t1) - float(t0)
        except Exception:
            return ""
        if secs <= 0 or secs > 24 * 3600:
            return ""
        secs = int(round(secs))
        if secs >= 3600:
            return "%d:%02d:%02d" % (secs // 3600, (secs % 3600) // 60, secs % 60)
        return "%d:%02d" % (secs // 60, secs % 60)

    def _status_lines(self):
        """启动页状态行：最近一次操作结果 + 序列执行器的真实状态（不猜、不缓存旧状态）。"""
        lines = []
        if self._msg:
            lines.append(self._msg)
        r = self._routine
        if r is not None:
            try:
                st = r.snapshot()
            except Exception:
                st = None
            if st:
                if st.get("running"):
                    lines.append("执行中 %s：%s/%s %s"
                                 % (st.get("name"), st.get("step"), st.get("total"),
                                    st.get("step_label") or ""))
                elif st.get("error"):
                    lines.append("上次失败：%s" % (st.get("error"),))
                elif st.get("done"):
                    lines.append("上次完成：%s（%s 步）"
                                 % (st.get("name"), st.get("total")))
        return lines[-params.START_MSG_LINES:]

    def _min_period_ms(self):
        """两帧最小间隔：启动页只有位图 blit（便宜）⇒ 0.15s；调试页 1.5s（软光栅会饿死串口）。"""
        if self._page == ui_start.PAGE_START:
            return params.START_MIN_PERIOD_MS
        return params.UI_MIN_PERIOD_MS

    def _invalidate(self):
        """作废当前帧键，并让下一次 step 立即出图（不等最小间隔）。"""
        self._last_key = None
        self._next_draw_at = 0.0

    def _draw_now(self, force=False):
        """立即出一帧：点按反馈/启动结果不能等节流。

        尤其 /run 一启动就进入"任务期暂停刷新"，若不在这里主动画一帧，
        操作员按完一键启动屏幕上不会有任何变化，无法判断是否真的启动了。
        """
        if not self.enabled or self._disp is None:
            return
        # 任务期整页停刷（把单核让给串口/NAV），但**点按仍允许出一帧**：启动页一帧只有 4 次
        # 位图 blit（几十毫秒），屏上冻的本来也是启动页（红块=急停），覆盖它没有副作用；
        # 否则操作员在任务执行中点「启停区」或「急停」会完全没反应（实机反馈：以为按钮坏了）。
        # 任务码不再上桥屏（由车上 TJC 串口屏显示），所以这里没有"别盖住二维码页"的顾虑。
        try:
            snap = self._bridge.snapshot()
            key = self._content_key(snap)
            img = self._compose(snap)
            shown = self._show(img)
            self._last_key = key if shown else None
            self._next_draw_at = time.monotonic() + (
                self._min_period_ms() / 1000.0 if shown else SHOW_RETRY_S)
        except Exception as exc:
            print("[ui] 立即重绘失败：%r" % (exc,), flush=True)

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

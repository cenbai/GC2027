"""设备端圆环检测：相机读帧 -> V4 两级检测（YOLO ring/ball/num + 读环号）
-> 画外接框 + 圆心 + 环号 -> 屏幕显示（无推流）。

模型直接吃 maix.image.Image，不再需要 to_bytes() 转 numpy（旧霍夫路径的
开销），检测耗时见 params，实测两级 ~21ms/帧。
"""
import os
import time

from fw import Component
from . import arm_uart, params
from .smoother import SimpleSmoother
from .vision_trace import VisionTrace
from .ring_detector_v4 import RingDigitDetector


# ── 快照口 ────────────────────────────────────────────────────────────
# 臂端相机**没有 /dev/fb***（截不了屏），app 也不推流，所以画面只能从 app 内部
# 取：SSH 侧 touch 触发文件，下一帧把**已经画好框的** img 存成 JPEG，再取回来看。
# 用触发文件而不是常开 HTTP 口：不占端口、不常写盘、不影响检测节拍。
SNAP_REQ = "/maixapp/tmp/snap.req"
SNAP_JPG = "/maixapp/tmp/snap.jpg"


def draw_result(img, rings, balls, im):
    """把检测结果画到 img 上：环（绿框 + 圆心红点 + 环号）+ 物料（蓝框）。

    抽成纯函数是为了设备端能直接调真实绘制代码做验证（不必复制一份而漂移）。
    im 是 maix.image 模块（Color/Format 从这里取，便于桌面复用）。
    """
    green = im.Color(0, 255, 0, format=im.Format.FMT_RGB888)
    red = im.Color(255, 0, 0, format=im.Format.FMT_RGB888)
    yellow = im.Color(255, 255, 0, format=im.Format.FMT_RGB888)
    blue = im.Color(0, 0, 255, format=im.Format.FMT_RGB888)
    W, H = img.width(), img.height()
    # 先画物料再画环：环是主目标，重叠时压在上层
    for (x, y, w, h, _score, _no) in balls:
        img.draw_rect(x, y, w, h, blue, 2)
    for (x, y, w, h, _score, ring_no) in rings:
        img.draw_rect(x, y, w, h, green, 2)          # 环外接框
        cx, cy = x + w // 2, y + h // 2
        img.draw_circle(cx, cy, 2, red, -1)          # 圆心
        if ring_no is not None:
            # 环贴着画面边缘时右边会出界被裁掉，夹回可视区
            tx = min(max(0, x + w + 2), W - 26)
            ty = min(max(0, cy - 8), H - 26)
            img.draw_string(tx, ty, str(ring_no), yellow, scale=1.2)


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
            assoc_frac=params.DET_ASSOC_FRAC)
        self._detector_ready = False
        self._next_model_retry = 0.0
        self._next_link_retry = 0.0
        self._hello_acked = False
        self._last_hello = -10.0
        self._detect_ms = 0.0
        self._detect_n = 0
        self._ring_centers = []
        self._frame_idx = 0          # 上屏节流计数（每 DISP_EVERY_N 帧推一次屏）
        self._last_log = 0.0
        self._trace = VisionTrace()
        # 极简防抖：就近配对 + EMA，无确认帧/无抑制（见 smoother.py 的设计取舍）
        self._smooth = SimpleSmoother(alpha=params.DET_SMOOTH_ALPHA,
                                      max_move=params.DET_SMOOTH_MAX_MOVE)
        self._smooth_ball = SimpleSmoother(alpha=params.DET_SMOOTH_ALPHA,
                                           max_move=params.DET_SMOOTH_MAX_MOVE)
        self._touch_ts = None
        self._touch_was_pressed = False
        self._touch_debug = False
        self._disp_w = self._disp_h = 0
        # 臂端相机链路状态
        self._uart = None
        self._cap_mode = int(params.UART_CAP_MODE_BOOT)      # 数据开关，见 params.py
        self._last_tx = 0.0
        self._last_vsync = 0.0
        self._pending_verify = False                         # ON_DEMAND 用
        self._msg_cap_mode = 0
        self._msg_verify = 0
        self._msg_ack = 0
        self._tx_frames = 0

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
        if params.ILLUMINATION_ALWAYS_ON:
            from .illumination import ensure_on
            ensure_on()  # 不重复占相机、不sleep、不限制检测率；失败明确阻断启动
        from maix import camera, display, image, touchscreen
        self._im = image
        self._load_font()
        self._recover_detector()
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
        self._open_link()

    # ── 臂端相机链路（UART0 → ESP32，协议 §7）────────────────────────
    def _recover_detector(self):
        if not params.DETECT_ENABLE or self._detector_ready:
            return
        now = time.monotonic()
        if now < self._next_model_retry:
            return
        self._next_model_retry = now + 5.0  # 重试节流，非尝试额度/任务期限
        try:
            self._detector.load()
            self._detector_ready = True
            print("[detect] V4 模型加载完成 labels=%s" % self._detector.labels, flush=True)
        except Exception as exc:
            print("[detect] 模型不可用，保留预览并等待重试: %r" % (exc,), flush=True)

    def _hello(self):
        now = time.monotonic()
        if self._uart is not None and not self._hello_acked and now-self._last_hello >= 1.0:
            self._last_hello = now
            self._uart.send(arm_uart.MSG_HELLO, b"\x01") # 丢HELLO/ACK持续重发

    def _open_link(self):
        if not params.UART_ENABLE:
            print("[uart] 链路关闭（params.UART_ENABLE=False）", flush=True)
            return
        self._next_link_retry = time.monotonic() + 1.0
        self._hello_acked = False
        self._last_hello = -10.0
        try:
            self._uart = arm_uart.ArmUart(
                dev=params.UART_DEV, baud=params.UART_BAUD,
                on_msg=self._on_msg, log=lambda s: print(s, flush=True))
            self._uart.open()
            # HELLO持续至ACK，不能一次丢包就永久拒新发送时钟。
            self._hello()
            print("[uart] HELLO 已发，数据开关=%d（0=不上行 1=上行 2=按需）"
                  % self._cap_mode, flush=True)
        except Exception as exc:
            print("[uart] 链路打开失败（检测继续，只是不上行）: %r" % (exc,), flush=True)
            self._uart = None

    def _on_msg(self, msg_type, body, flags):
        """下行消息：只认模式/请求，不做任何运动（相机无执行权，§7.6）。"""
        if msg_type == arm_uart.MSG_CMD_CAPTURE_MODE and len(body) >= 1:
            self._msg_cap_mode += 1
            self._cap_mode = int(body[0])
            print("[uart] <- CAPTURE_MODE=%d" % self._cap_mode, flush=True)
            self._uart.send(arm_uart.MSG_ACK, bytes([arm_uart.MSG_CMD_CAPTURE_MODE,
                                                     self._cap_mode & 0xFF]))
        elif msg_type == arm_uart.MSG_VERIFY_REQ:
            self._msg_verify += 1
            self._pending_verify = True
        elif msg_type in (arm_uart.MSG_HELLO_ACK, arm_uart.MSG_ACK):
            self._msg_ack += 1
            if msg_type == arm_uart.MSG_HELLO_ACK:
                self._hello_acked = True

    def _heartbeat(self):
        """1Hz VSYNC：仅在有活动模式下发（A5 要求 STANDBY 不上行）。"""
        if self._cap_mode == arm_uart.CAP_STANDBY and not params.UART_VSYNC_IN_STANDBY:
            return
        now = time.monotonic()
        if now - self._last_vsync < 1.0:
            return
        self._last_vsync = now
        self._uart.send(arm_uart.MSG_VSYNC, bytes([self._cap_mode & 0xFF]))

    def _upload(self, rings, balls):
        """按模式/节流上行一帧 VISION_RESULT（§7.3：最多 6 项，环优先按面积排序）。"""
        if self._uart is None:
            return
        now = time.monotonic()
        on_demand = (self._cap_mode == arm_uart.CAP_ON_DEMAND)
        if not on_demand and now - self._last_tx < params.UART_TX_MIN_INTERVAL_S:
            return
        self._last_tx = now
        W, H = self._w, self._h
        m = params.DET_EDGE_MARGIN_PX
        items = []
        ring_centers=self._ring_centers
        if len(ring_centers)!=len(rings):ring_centers=[(r[0]+r[2]*0.5,r[1]+r[3]*0.5) for r in rings]
        for (x, y, bw, bh, score, ring_no), (cx,cy) in sorted(
                zip(rings,ring_centers), key=lambda pair: pair[0][2]*pair[0][3], reverse=True):
            fl = arm_uart.IF_VALID
            if ring_no is not None:
                fl |= arm_uart.IF_RING_NO_CLS
            fl |= arm_uart.box_edge_flags(x, y, bw, bh, W, H, m)
            items.append(arm_uart.pack_item(
                cx,cy,bw,bh,int(round(float(score)*100.0)),
                0,int(ring_no) if ring_no else 0,fl,center_q4=True))
        for (x, y, bw, bh, score, _no) in sorted(
                balls, key=lambda b: b[2] * b[3], reverse=True):
            if len(items) >= arm_uart.MAX_ITEMS:
                break
            items.append(arm_uart.pack_item(
                x + bw // 2, y + bh // 2, bw, bh,
                int(round(float(score) * 100.0)), 0, 0,
                arm_uart.IF_VALID | arm_uart.IF_IS_BALL, center_q4=True))
        # ⚠ dx/dy/x/y（臂系毫米）本阶段留 0：它需要"观测位姿"下的外参（§7.4），
        #   在 P4 接入臂位姿回显后由相机侧换算；本地闭环用 cu/cv（像素），不依赖它。
        body = arm_uart.pack_vision_result(items, center_q4=True)
        if self._uart.send(arm_uart.MSG_VISION_RESULT, body):
            self._tx_frames += 1
            if on_demand:
                self._pending_verify = False

    def step(self, bus):
        self._recover_detector()
        if self._uart is None and params.UART_ENABLE and time.monotonic() >= self._next_link_retry:
            self._open_link()
        self._hello()
        # 下行优先：模式切换必须赶在"是否取帧"之前生效（公理 A5）
        if self._uart is not None:
            self._uart.poll()
            self._heartbeat()
        if self._cam is None:
            return
        # ── 数据开关（2026-10-09 用户定案：ESP32 主动操控上行）──
        # 三个模式**都**照常取帧/检测/上屏，只有"发不发 VISION_RESULT"不同：
        #   0 STANDBY  : 不发（默认）
        #   1 PERIODIC : 发
        #   2 ON_DEMAND: 只在 VERIFY_REQ 后发
        # ⚠ 这里绝不能在取帧之前 return：那样屏上停在开机那一帧 = 黑屏，
        #   跟"app 没启动"完全分辨不出来（2026-10-09 实际误导过一次排查）。
        uplink = (self._cap_mode == arm_uart.CAP_PERIODIC or
                  (self._cap_mode == arm_uart.CAP_ON_DEMAND
                   and self._pending_verify))
        img = self._cam.read()
        if img is None:
            return
        rings, balls = [], []
        if self._detector_ready:
            try:
                rings, balls, ms = self._detector.detect(img)
                raw_rings = list(rings)
                if params.DET_SMOOTH_ENABLE:
                    rings = self._smooth.update(rings)
                    balls = self._smooth_ball.update(balls)
                    self._ring_centers=self._smooth.centers()
                else:
                    self._ring_centers=[(r[0]+r[2]*0.5,r[1]+r[3]*0.5) for r in rings]
                self._trace.sample(raw_rings, rings, self._frame_idx, ms, centers=self._ring_centers)
                self._detect_ms = ms
                self._detect_n = len(rings)
                if uplink:
                    self._upload(rings, balls)
            except Exception as exc:
                print(f"[detect] 检测失败: {exc!r}", flush=True)
                self._detect_ms = -1
        # ── 绘制 + 上屏：只在"该上屏的那一帧"做 ──────────────────────
        # draw_result（逐目标画框 + 中文字体）与 show()（整帧提交）都**只为显示
        # 服务**，闭环用的是当帧检测结果，与它们无关。之前每帧都画，白烧几 ms/帧。
        # 快照请求时强制绘制一次，保证存下来的是带框画面。
        try:
            import os as _os
            snap_want = _os.path.exists(SNAP_REQ)
        except Exception:
            snap_want = False
        self._frame_idx += 1
        disp_due = (self._disp is not None and
                    (self._frame_idx % params.DISP_EVERY_N) == 0)
        if disp_due or snap_want:
            # 绘制细节在 draw_result()：Color 必须带 FMT_RGB888
            # （默认 FMT_GRAYSCALE 只取 ch1，实测 (0,255,0) 画成全黑）
            draw_result(img, rings, balls, self._im)
            # 退出按钮（参考 Steel_ball：左上角红框 + 退出文字）
            img.draw_rect(self.BTN_X, self.BTN_Y, self.BTN_W, self.BTN_H,
                          self._im.COLOR_RED, 2)
            img.draw_string(self.BTN_X + 6, self.BTN_Y + 6, "退出",
                            self._im.COLOR_RED, scale=1.2)
            if disp_due:
                try:
                    self._disp.show(img)
                except Exception:
                    pass
        self._check_touch()

        # ── 快照：存在触发文件就把当前带框画面存盘（见文件头 SNAP_* 说明）──
        try:
            import os as _os
            if _os.path.exists(SNAP_REQ):
                _os.remove(SNAP_REQ)
                img.save(SNAP_JPG)
                print("[snap] 已保存 %s %dx%d" % (SNAP_JPG, img.width(), img.height()),
                      flush=True)
        except Exception as exc:
            print("[snap] 保存失败 %r" % (exc,), flush=True)

        now = time.monotonic()
        if now - self._last_log >= 2.0:
            info = [(x, y, w, h, no) for (x, y, w, h, s, no) in rings]
            binfo = [(x, y, w, h) for (x, y, w, h, s, no) in balls]
            link = ""
            if self._uart is not None:
                link = (" | uart tx=%d rx=%d crc=%d drop=%d mode=%d"
                        % (self._uart.tx_frames, self._uart.rx_frames,
                           self._uart.rx_crc_err, self._uart.rx_drops, self._cap_mode))
            print(f"[detect] {self._detect_ms:.0f}ms 环={info} 物料={binfo}{link}",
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
        if self._uart is not None:
            try:
                self._uart.send(arm_uart.MSG_EVENT, b"bye")   # 下线告知
            except Exception:
                pass
            self._uart.close()
            self._uart = None
        self._cam = None
        self._disp = None

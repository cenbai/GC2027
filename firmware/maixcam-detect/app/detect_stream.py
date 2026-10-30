"""设备端圆环检测：相机读帧 -> V4 两级检测（YOLO ring/ball/num + 读环号）
-> 画外接框 + 圆心 + 环号 -> 屏幕显示（无推流）。

模型直接吃 maix.image.Image，不再需要 to_bytes() 转 numpy（旧霍夫路径的
开销），检测耗时见 params，实测两级 ~21ms/帧。
"""
import os
import time

from fw import Component
from . import arm_uart, material_color, params
from .smoother import SimpleSmoother
from .vision_trace import VisionTrace
from .ring_detector_v5 import RingMaterialDetector


# ── 快照口 ────────────────────────────────────────────────────────────
# 臂端相机**没有 /dev/fb***（截不了屏），app 也不推流，所以画面只能从 app 内部
# 取：SSH 侧 touch 触发文件，下一帧把**已经画好框的** img 存成 JPEG，再取回来看。
# 用触发文件而不是常开 HTTP 口：不占端口、不常写盘、不影响检测节拍。
SNAP_REQ = "/maixapp/tmp/snap.req"
SNAP_JPG = "/maixapp/tmp/snap.jpg"

# 原始帧落盘（攒素材用）：存在 dump.on 时，每 DUMP_EVERY_N 帧把**画框之前**的模型输入帧
# 存到 DUMP_DIR。画框之后的帧会污染训练数据，所以必须在 draw_result 之前保存。
# 用目录里的文件数当计数，进程重启也能接着攒；达到 DUMP_MAX 自动停（防写满 flash）。
DUMP_ON = "/maixapp/tmp/dump.on"
DUMP_DIR = "/maixapp/tmp/dump"


def draw_result(img, rings, balls, mats, im):
    """把检测结果画到 img 上。

    环（绿框 + 圆心红点 + 环号）、环心白盘（蓝框）、物料（黄框 + 颜色名）。
    抽成纯函数是为了设备端能直接调真实绘制代码做验证（不必复制一份而漂移）。
    im 是 maix.image 模块（Color/Format 从这里取，便于桌面复用）。

    mats 元素 = (x, y, w, h, score, color)；color 为颜色名或 None。
    """
    green = im.Color(0, 255, 0, format=im.Format.FMT_RGB888)
    red = im.Color(255, 0, 0, format=im.Format.FMT_RGB888)
    yellow = im.Color(255, 255, 0, format=im.Format.FMT_RGB888)
    blue = im.Color(0, 0, 255, format=im.Format.FMT_RGB888)
    W, H = img.width(), img.height()
    # 绘制顺序 = 视觉层级：物料在最下、环心白盘居中、环在最上（环是主目标）
    for (x, y, w, h, _score, color) in mats:
        img.draw_rect(x, y, w, h, yellow, 2)
        if color:
            tx = min(max(0, x), W - 30)
            ty = min(max(0, y - 12), H - 14)
            img.draw_string(tx, ty, str(color)[:3], yellow, scale=1.0)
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
        self._detector = RingMaterialDetector(
            dual_buff=params.DET_DUAL_BUFF,
            conf_th=params.DET_CONF_TH,
            iou_th=params.DET_IOU_TH,
            assoc_frac=params.DET_ASSOC_FRAC,
            classify_no=params.DET_CLASSIFY_RING_NO,
            color_enabled=params.DET_COLOR_ENABLE,
            expected_colors=params.DET_EXPECTED_COLORS,
            digit_roi=params.DET_DIGIT_ROI,
            digit_margin=params.DET_DIGIT_MARGIN,
            mat_min_side=params.DET_MAT_MIN_SIDE,
            mat_min_area=params.DET_MAT_MIN_AREA,
            mat_max_aspect=params.DET_MAT_MAX_ASPECT,
            mat_edge_area=params.DET_MAT_EDGE_AREA,
            mat_edge_margin=params.DET_MAT_EDGE_MARGIN)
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
        self._smooth_mat = SimpleSmoother(alpha=params.DET_SMOOTH_ALPHA,
                                          max_move=params.DET_SMOOTH_MAX_MOVE)
        self._color_assigner = material_color.ColorAssigner()
        self._expected_color = None     # 原料任务当前目标颜色名；None=任意
        self._expected_palette = None   # 本批三种颜色名（桥按任务码 A/C 下发）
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
        # ── 长时运行健康计数（安全检查 2026-10-16）：每一路故障都必须可见，
        #    并且必须自带恢复路径；不允许以"异常冒泡 + 静默丢帧"的形式表现为
        #    "相机不稳定"。这些计数只用于诊断与触发恢复，**不是**放弃判据。
        self._cam_none = 0        # read() 返回 None 的次数
        self._cam_err = 0         # read() 抛异常的次数
        self._cam_streak = 0      # 连续取帧失败计数（达阈值触发重建相机，不设上限）
        self._cam_reopen = 0      # 相机重建次数
        self._crop_warned = False  # 裁切失败告警只报一次
        self._dump_cnt = -1        # 素材落盘计数（-1 = 还没初始化）
        self._dump_warned = False
        self._det_err = 0         # 检测抛异常次数
        self._link_err = 0        # 链路 poll 异常次数
        self._health_ms = 0.0
        self._next_cam_retry = 0.0
        self._err_tx_ms = 0.0
        self._over_soft_since = 0.0   # 内存软阈值连续超限的起点
        self._mem_restart = 0         # 因内存护栏主动重启的次数（诊断用）
        self._frame_cnt = 0           # 成功取帧累计（算 fps，诊断用）
        self._fps_cnt = 0
        self._fps_ms = 0.0
        self._fps = 0.0

    # 退出按钮区域（图像坐标系 320x320，左上角）
    BTN_X, BTN_Y, BTN_W, BTN_H = 5, 5, 70, 30

    # 连续取帧失败多少次后重建 Camera（recovery 阈值，**不是**失败/放弃判据：
    # 重建失败也只是下一拍继续试，永不停止推进）。
    CAM_STREAK_RECOVER = 5
    # 链路重建重试间隔（秒）；重建失败后下一拍继续试。
    LINK_RETRY_S = 1.0
    # [health] 行周期（秒）：与 2s 的 [detect] 行解耦，故障时也必须照常出现。
    HEALTH_PERIOD_S = 30.0
    # 心跳文件：每 HEALTH_PERIOD_S 刷新一次时间戳。外部监督者据此判断"进程还在
    # 但已经卡死"（卡死的 step 不会再刷新它）——这是"卡死也有恢复路径"的落点。
    HEARTBEAT = "/maixapp/tmp/ring-detect.heartbeat"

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
        self._cam = camera.Camera(params.CAM_REQ_WIDTH, params.CAM_REQ_HEIGHT,
                                  image.Format.FMT_RGB888)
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
            print("[detect] V5 模型加载完成 labels=%s" % self._detector.labels, flush=True)
            # 首次 forward 有一次性 ~7.5s 的 shared memory 分配，加载后立刻预热；
            # 不预热会让上线后第一帧卡住，并可能被误当成"相机不稳"。
            try:
                from maix import image as _img
                warm = _img.Image(self._w, self._h)
                self._detector.warmup(warm)
                print("[detect] 预热完成", flush=True)
            except Exception as exc:
                print("[detect] 预热跳过（不影响后续）: %r" % (exc,), flush=True)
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
            mode = int(body[0])
            # 只接受协议定义的三态。非法值若被原样采纳，会让相机进入"既不是
            # STANDBY 也不是 PERIODIC"的静默不上行状态，而 ESP32 侧以为切换成功。
            if mode in (arm_uart.CAP_STANDBY, arm_uart.CAP_PERIODIC,
                        arm_uart.CAP_ON_DEMAND):
                self._cap_mode = mode
                print("[uart] <- CAPTURE_MODE=%d" % self._cap_mode, flush=True)
            else:
                print("[uart!] CAPTURE_MODE=%d 非法，忽略（保持 %d）"
                      % (mode, self._cap_mode), flush=True)
            # ACK 回**实际生效**的模式，让上位机看到真实状态。
            self._uart.send(arm_uart.MSG_ACK, bytes([arm_uart.MSG_CMD_CAPTURE_MODE,
                                                     self._cap_mode & 0xFF]))
        elif msg_type == arm_uart.MSG_CMD_EXPECTED_COLOR and len(body) >= 1:
            cid = int(body[0])
            if cid == 0:
                self._expected_color = None
            elif 1 <= cid <= len(material_color.COLOR_NAMES):
                self._expected_color = material_color.COLOR_NAMES[cid - 1]
            else:
                print("[uart!] EXPECTED_COLOR=%d 非法，忽略（保持 %r）"
                      % (cid, self._expected_color), flush=True)
                cid = 0
            print("[uart] <- EXPECTED_COLOR=%d (%r)" % (cid, self._expected_color), flush=True)
            self._uart.send(arm_uart.MSG_ACK,
                            bytes([arm_uart.MSG_CMD_EXPECTED_COLOR, cid & 0xFF]))
        elif msg_type == arm_uart.MSG_CMD_EXPECTED_PALETTE and len(body) >= 3:
            ids = [int(x) for x in body[:3]]
            if (len(set(ids)) == 3 and
                    all(1 <= c <= len(material_color.COLOR_NAMES) for c in ids)):
                self._expected_palette = [material_color.COLOR_NAMES[c - 1] for c in ids]
                print("[uart] <- EXPECTED_PALETTE=%r" % (self._expected_palette,), flush=True)
                self._uart.send(arm_uart.MSG_ACK,
                                bytes([arm_uart.MSG_CMD_EXPECTED_PALETTE, *ids]))
            else:
                print("[uart!] EXPECTED_PALETTE=%r 非法，忽略" % (ids,), flush=True)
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

    def _upload(self, rings, balls, mats=()):
        """按模式/节流上行一帧 VISION_RESULT（§7.3：最多 6 项，环优先按面积排序）。

        名额顺序 = 环 → 环心白盘 → 物料。环是主目标、白盘是环号裁切源，
        物料只吃剩余名额（转盘 3 环 + 3 物料刚好 6 项用满）。
        """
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
        # 物料（V5 系列新增）：同样打 IF_IS_BALL，语义 = "这不是环，别拿它做几何"。
        # target_slot 承载任务码颜色 ID 1..6（0=未定色）；ESP32 按它只抓指定颜色。
        for (x, y, bw, bh, score, color) in sorted(
                mats, key=lambda b: b[2] * b[3], reverse=True):
            if len(items) >= arm_uart.MAX_ITEMS:
                break
            cid = (material_color.COLOR_NAMES.index(color) + 1) if color else 0
            items.append(arm_uart.pack_item(
                x + bw // 2, y + bh // 2, bw, bh,
                int(round(float(score) * 100.0)), cid, 0,
                arm_uart.IF_VALID | arm_uart.IF_IS_BALL, center_q4=True))
        # ⚠ dx/dy/x/y（臂系毫米）本阶段留 0：它需要"观测位姿"下的外参（§7.4），
        #   在 P4 接入臂位姿回显后由相机侧换算；本地闭环用 cu/cv（像素），不依赖它。
        body = arm_uart.pack_vision_result(items, center_q4=True)
        if self._uart.send(arm_uart.MSG_VISION_RESULT, body):
            self._tx_frames += 1
            if on_demand:
                self._pending_verify = False

    def step(self, bus):
        now = time.monotonic()
        # 健康行放在最前：后面任何一步抛异常都不能把它吞掉（它正是"相机不稳定"
        # 唯一能留下现场的地方）。
        self._health_log(now)
        self._mem_guard(now)
        self._recover_detector()
        if self._uart is None and params.UART_ENABLE and now >= self._next_link_retry:
            self._open_link()
        self._hello()
        # 下行优先：模式切换必须赶在"是否取帧"之前生效（公理 A5）
        if self._uart is not None:
            try:
                self._uart.poll()
                self._heartbeat()
            except Exception as exc:
                # 链路硬失败：丢弃并待重开（恢复路径）。绝不让异常冒出去——
                # 它会跳过本拍后面全部取帧/检测/上行/上屏，把 UART 故障放大成
                # "臂端相机瞎了"，且 0Hz 不节流的循环会变成满速异常打印风暴。
                self._link_err += 1
                print("[uart!] poll 异常 #%d，丢弃链路待重开: %r"
                      % (self._link_err, exc), flush=True)
                try:
                    self._uart.close()
                except Exception:
                    pass
                self._uart = None
                self._next_link_retry = now + self.LINK_RETRY_S
        if self._cam is None:
            # 相机不可用时的恢复路径：按节流反复重建，不放弃、不设上限。
            if now >= self._next_cam_retry:
                self._next_cam_retry = now + self.LINK_RETRY_S
                self._reopen_camera()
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
        img = self._read_frame()
        if img is None:
            return
        rings, balls, mats = [], [], []
        if self._detector_ready:
            try:
                rings, balls, mats, ms = self._detector.detect(img)
                raw_rings = list(rings)
                # 颜色判据只在相机侧做：用 LAB 中心 60% ROI，目标颜色由 ESP32
                # 按任务码下发。期望色非空时做排列配对，不用单框硬判色。
                if mats:
                    samples = [material_color.sample_lab(
                        img, (m[0], m[1], m[2], m[3]), th=self._color_assigner.th)
                        for m in mats]
                    expected = self._expected_palette or (
                        [self._expected_color] if self._expected_color else [])
                    labels = self._color_assigner.assign(samples, expected)
                    mats = [(m[0], m[1], m[2], m[3], m[4], labels[i])
                            for i, m in enumerate(mats)]
                if params.DET_SMOOTH_ENABLE:
                    rings = self._smooth.update(rings)
                    balls = self._smooth_ball.update(balls)
                    # 物料也过一遍平滑：key 用颜色名，避免不同颜色互相套位置
                    mats = self._smooth_mat.update(mats)
                    self._ring_centers=self._smooth.centers()
                else:
                    self._ring_centers=[(r[0]+r[2]*0.5,r[1]+r[3]*0.5) for r in rings]
                self._trace.sample(raw_rings, rings, self._frame_idx, ms, centers=self._ring_centers)
                self._detect_ms = ms
                self._detect_n = len(rings)
                if uplink:
                    self._upload(rings, balls, mats)
            except Exception as exc:
                self._det_err += 1
                print(f"[detect] 检测失败 #{self._det_err}: {exc!r}", flush=True)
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
        # ── 原始帧落盘：必须在 draw_result 之前（画了框的帧不能进训练集）──
        if (self._frame_idx % params.DUMP_EVERY_N) == 0:
            self._dump_frame(img)
        if disp_due or snap_want:
            # 绘制细节在 draw_result()：Color 必须带 FMT_RGB888
            # （默认 FMT_GRAYSCALE 只取 ch1，实测 (0,255,0) 画成全黑）
            draw_result(img, rings, balls, mats, self._im)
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
            minfo = [(x, y, w, h, c) for (x, y, w, h, s, c) in mats]
            link = ""
            if self._uart is not None:
                link = (" | uart tx=%d rx=%d crc=%d drop=%d mode=%d"
                        % (self._uart.tx_frames, self._uart.rx_frames,
                           self._uart.rx_crc_err, self._uart.rx_drops, self._cap_mode))
            print(f"[detect] {self._detect_ms:.0f}ms 环={info} 白盘={binfo} 物料={minfo}{link}",
                  flush=True)
            self._last_log = now

    # ── 长时运行健康与恢复（安全检查 2026-10-16）──────────────────────
    def _rss_kb(self):
        """本进程 RSS（kB）；读不到返回 -1。用于让长时内存退化可见。"""
        try:
            with open("/proc/self/statm") as f:
                return int(f.read().split()[1]) * (os.sysconf("SC_PAGE_SIZE") // 1024)
        except Exception:
            return -1

    def _health_log(self, now):
        """固定周期健康行：**无论检测/上行是否正常都必须出现**。

        起因（实机取证 2026-10-16）：相机 read() 返回 None 时旧代码直接 return，
        不计数、不打印，2s 的 [detect] 行又在 step 末尾——取帧失败或链路抛异常时
        日志里只剩"什么都没有"，现场无法区分"没有环"与"相机坏了"。
        """
        if now - self._health_ms < self.HEALTH_PERIOD_S:
            return
        self._health_ms = now
        if self._fps_ms > 0.0:
            self._fps = (self._frame_cnt - self._fps_cnt) / (now - self._fps_ms)
        self._fps_ms = now
        self._fps_cnt = self._frame_cnt
        try:
            with open(self.HEARTBEAT, "w") as f:
                f.write("%d" % int(time.time()))
        except Exception:
            pass
        print("[health] rss=%dkB fps=%.1f cam_none=%d cam_err=%d cam_reopen=%d det_err=%d "
              "link_err=%d link=%s mode=%d detect_ms=%.0f rings=%d"
              % (self._rss_kb(), self._fps, self._cam_none, self._cam_err,
                 self._cam_reopen, self._det_err, self._link_err,
                 "up" if self._uart is not None else "down",
                 self._cap_mode, self._detect_ms, self._detect_n), flush=True)

    def _mem_guard(self, now):
        """长时运行内存护栏：把"迟早被内核 OOM 强杀"换成"安全窗口内主动优雅重启"。

        红线对照：**不是**失败判据、不设时长/次数上限；只在 ESP32 不需要数据的
        窗口（STANDBY 且无待发请求）或超过硬阈值时才动作；动作后由监督者拉起，
        剩余步骤照常继续。动作窗口内一律让路（禁止无根据中断）。
        """
        soft = float(getattr(params, "RSS_RESTART_SOFT_MB", 0.0) or 0.0)
        if soft <= 0.0:
            return
        rss_mb = self._rss_kb() / 1024.0
        if rss_mb < soft:
            self._over_soft_since = 0.0
            return
        hard_mb = float(getattr(params, "RSS_RESTART_HARD_MB", 0.0) or 0.0)
        hard = hard_mb > 0.0 and rss_mb >= hard_mb
        safe = (self._cap_mode == arm_uart.CAP_STANDBY) and not self._pending_verify
        if not hard and not safe:
            return                    # 动作窗口内：绝不中断，等窗口过去
        if self._over_soft_since == 0.0:
            self._over_soft_since = now
        if not hard and now - self._over_soft_since < params.RSS_RESTART_DWELL_S:
            return                    # 连续超限满 dwell 才动手
        self._mem_restart += 1
        print("[mem!] rss=%.1fMB 达%s阈值（%s）：优雅重启 #%d，由监督者拉起"
              % (rss_mb, "硬" if hard else "软",
                 "超过硬阈值，无条件" if hard else "当前不在动作窗口", self._mem_restart),
              flush=True)
        self._send_error(2)
        try:
            from maix import app as maix_app
            maix_app.set_exit_flag(True)   # 与"退出按钮"同一路径：走正常 teardown
        except Exception as exc:
            print("[mem!] 设置退出标志失败: %r" % (exc,), flush=True)

    def _dump_frame(self, img):
        """dump.on 存在时把当前（未画框）帧存盘；达到 DUMP_MAX 就自动停。

        纯采集用：素材攒够后主机侧删 dump.on 即可停止。任何失败都不影响检测主流程。
        """
        import os as _os
        try:
            if not _os.path.exists(DUMP_ON):
                return
            if self._dump_cnt < 0:
                _os.makedirs(DUMP_DIR, exist_ok=True)
                self._dump_cnt = len([f for f in _os.listdir(DUMP_DIR) if f.endswith('.jpg')])
            if self._dump_cnt >= params.DUMP_MAX:
                return
            img.save(_os.path.join(DUMP_DIR, 'd%06d.jpg' % self._dump_cnt))
            self._dump_cnt += 1
            if self._dump_cnt == 1 or self._dump_cnt % 50 == 0:
                print('[dump] 已存 %d 帧' % self._dump_cnt, flush=True)
        except Exception as exc:
            if not self._dump_warned:
                self._dump_warned = True
                print('[dump!] 落盘失败，停用: %r' % (exc,), flush=True)

    def _crop_frame(self, img):
        """把请求帧裁到模型输入（CAM_CROP）。透明失败：尺寸不符就原样返回并报一次。

        裁切是**纯像素搬移**，不缩放、不改长宽比：输出 px 与原生 px 的比例保持 2.25，
        所以所有尺度类标定都不受影响。见 params.CAM_REQ_WIDTH 的完整论证。
        """
        cx, cy, cw, ch = params.CAM_CROP
        try:
            if img.width() == cw and img.height() == ch:
                return img
            out = img.crop(cx, cy, cw, ch)
            if out is not None and out.width() == cw and out.height() == ch:
                return out
        except Exception as exc:
            if not self._crop_warned:
                self._crop_warned = True
                print("[cam!] 裁切失败，退化为整帧: %r" % (exc,), flush=True)
        return img

    def _read_frame(self):
        """取帧，异常/None 都计数；连续失败达阈值触发相机重建（含恢复路径）。"""
        try:
            img = self._cam.read()
            if img is not None:
                img = self._crop_frame(img)
        except Exception as exc:
            self._cam_err += 1
            self._cam_streak += 1
            print("[cam!] 取帧异常 #%d（连续 %d）: %r"
                  % (self._cam_err, self._cam_streak, exc), flush=True)
            if self._cam_streak >= self.CAM_STREAK_RECOVER:
                self._reopen_camera()
            return None
        if img is None:
            self._cam_none += 1
            self._cam_streak += 1
            if self._cam_streak >= self.CAM_STREAK_RECOVER:
                self._reopen_camera()
            return None
        self._cam_streak = 0
        self._frame_cnt += 1
        return img

    def _reopen_camera(self):
        """重建 Camera（恢复路径）。失败也只报告，下一拍继续试，永不放弃。"""
        self._cam_reopen += 1
        self._cam_streak = 0
        print("[cam!] 重建相机 #%d（失败也继续下一拍再试）" % self._cam_reopen, flush=True)
        try:
            if self._cam is not None:
                try:
                    self._cam.close()
                except Exception:
                    pass
            from maix import camera, image
            self._cam = camera.Camera(params.CAM_REQ_WIDTH, params.CAM_REQ_HEIGHT,
                                      image.Format.FMT_RGB888)
            self._send_error(1)      # 通知 ESP32：本机刚发生过相机故障
        except Exception as exc:
            print("[cam!] 重建失败（下一拍继续试）: %r" % (exc,), flush=True)
            self._cam = None

    def _send_error(self, code):
        """1Hz 限流的 MSG_ERROR：让 ESP32 能把"相机坏了"与"画面里没有环"分开。"""
        if self._uart is None:
            return
        now = time.monotonic()
        if now - self._err_tx_ms < 1.0:
            return
        self._err_tx_ms = now
        try:
            self._uart.send(arm_uart.MSG_ERROR, bytes([code & 0xFF]))
        except Exception:
            pass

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
        # 显式 close 而不是只丢引用：VI/display 是进程级资源，只丢引用等于把
        # 释放交给 GC 时机；deploy 的 stop 依赖 teardown 释放相机，否则下一个
        # 进程 camera 初始化会失败（deploy.py 注释里的同一个坑）。
        for attr in ("_cam", "_disp"):
            obj = getattr(self, attr, None)
            if obj is not None:
                try:
                    obj.close()
                except Exception:
                    pass
            setattr(self, attr, None)
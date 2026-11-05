# -*- coding: utf-8 -*-
"""臂端 MaixCAM <-> ESP32 的 UART0 链路（协议 docs/机械臂模块设计.md §7）。

分工（公理 A3/A3.1）：本模块**只做收发与成帧**，不含任何运动语义；
相机侧的唯一职责是"在动作窗口内把测量结果如实发上去"（§7.6）。

帧格式（§7.1）
    0xAA | len(1B) | payload[len] | crc8(1B)
    payload = 13 字节定长头 + body：0xFE|type|seq(2)|ts(4)|src|dst|flags(2)|body_len
    CRC-8/ATM：poly=0x07 init=0x00 refin/refout=false xorout=0x00，覆盖 payload 全部

⚠ 设备端前置条件：MaixCAM 的 UART0 是系统 maix comm protocol 的默认端口。
   若 sys_conf.ini 里 [comm] method=uart，MaixCDK 会常驻监听并抢字节
   （实测：ESP32 发 8 帧、相机只收到 1 帧，整帧被吞）。必须 method=none。
"""

import struct
import time

# ── 消息类型（§7.2；一律 < 0x20，文本/二进制靠 payload[1] 分流）──────────
MSG_HELLO            = 0x01
MSG_VERIFY_REQ       = 0x02
MSG_VISION_RESULT    = 0x03
MSG_CMD_ARM_STATE    = 0x04
MSG_CMD_CAPTURE_MODE = 0x05
MSG_VSYNC            = 0x06
MSG_CMD_DIAG         = 0x07
MSG_CMD_EXPECTED_COLOR = 0x08  # ESP32→相机 当前原料目标颜色 0=任意，1..6=任务码颜色
MSG_CMD_EXPECTED_PALETTE = 0x09 # ESP32→相机 本批三种颜色（任务码颜色ID）
MSG_EVENT            = 0x0A
MSG_ERROR            = 0x0E
MSG_LOG              = 0x0F
MSG_HELLO_ACK        = 0x1E
MSG_ACK              = 0x1F

SRC_ESP32  = 0
SRC_CAMERA = 1

# 抓帧模式（§7.8 / 公理 A5）
CAP_STANDBY   = 0   # **只停上行**（数据开关关）；取帧/检测/上屏照常，默认
CAP_PERIODIC  = 1
CAP_ON_DEMAND = 2

HDR_LEN   = 13
ITEM_LEN  = 20     # 单项字节数（§7.3：16 基础 + w/h 升 u16 + cu/cv 中心）
MAX_ITEMS = 6      # 业务上限（6 项）：每项 20 字节 + 2 字节头 = 122B，远小于 len u8 的 254B 上限
BODY_F_POSE_ECHO = 0x01
BODY_F_CENTER_Q4 = 0x02  # cu/cv有符号Q4像素，18字节项长度保持；旧帧没有此位为整数像素

# item.flags 位（§7.3）
IF_VALID       = 0x01
IF_RING_NO_CLS = 0x02
IF_IS_BALL     = 0x04
IF_BOX_AT_EDGE = 0x08
IF_EDGE_LEFT   = 0x10
IF_EDGE_RIGHT  = 0x20
IF_EDGE_TOP    = 0x40
IF_EDGE_BOTTOM = 0x80

def box_edge_flags(x, y, w, h, image_w, image_h, margin):
    """保留原始框近边预警方向；ESP结合边距/形状判截断，不在相机侧过滤。"""
    flags = 0
    if x <= margin: flags |= IF_EDGE_LEFT
    if x + w >= image_w - margin: flags |= IF_EDGE_RIGHT
    if y <= margin: flags |= IF_EDGE_TOP
    if y + h >= image_h - margin: flags |= IF_EDGE_BOTTOM
    return flags | IF_BOX_AT_EDGE if flags else 0


def crc8_atm(data):
    """CRC-8/ATM：poly=0x07, init=0x00, refin/refout=false, xorout=0x00。"""
    crc = 0x00
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if (crc & 0x80) else ((crc << 1) & 0xFF)
    return crc


def build_frame(msg_type, body=b"", flags=0, dst=SRC_ESP32, seq=0, ts_ms=None):
    """组一整帧（含 0xAA 与 CRC）。msg_type 必须 < 0x20。"""
    if msg_type >= 0x20:
        raise ValueError("msg_type 必须 < 0x20（§7.2）")
    if len(body) > 114:
        raise ValueError("body 超过 body_len 上限 114")
    if ts_ms is None:
        ts_ms = int(time.monotonic() * 1000) & 0xFFFFFFFF
    payload = struct.pack(">BBHIBBHB", 0xFE, msg_type, seq & 0xFFFF, ts_ms & 0xFFFFFFFF,
                          SRC_CAMERA, dst, flags & 0xFFFF, len(body)) + bytes(body)
    return bytes([0xAA, len(payload)]) + payload + bytes([crc8_atm(payload)])


ITEM_WH_LIMIT = 65535   # 协议里 w/h 是 u16（2026-11-06 由 u8 扩宽：u8 会把 >255 的框压缩成 255，
                        # 而压缩后的尺寸没有任何"已饱和"标记 ⇒ ESP32 分不清"255 是真的 255"还是"被压过的 323"，
                        # 于是"框太大=离太近"这个事实被丢掉，下降排他继续往下压（2026-11-06 实机压到 170mm 上限）。


def fit_wh_u16(w_px, h_px, limit=ITEM_WH_LIMIT):
    """把框的宽高压进协议 u8 上限，**以框中心为不动点等比缩放**。

    为什么不能按维各自饱和（旧口径 max(0,min(255,x))）：
      画面 320x320 而 u8 上限 255，模型会给出 293、323 这类尺寸。按维饱和会把
      w=323 压成 255 而 h=200 原样保留，**长宽比被篡改成 1.275**；再加上 cu/cv 是
      相机单独上报的（不由 w/h 反算），饱和后「中心」与「尺寸」互相矛盾，ESP32 的
      精修窗按尺寸估 σ 就会与实际散布对不上（历史事故：σ 超抖动门 → 死锁）。
      等比缩放同时保住长宽比与中心，中心与尺寸永远自洽。

    代价：尺寸被低估（最大 255/320 = 80%）。ESP32 侧 ARM_VIS_MAX_W_PX(230) /
      ARM_VIS_BOX_MAX_PX(255) 本就是「框太大 = 离太近/不可信」的门，被压到 255 仍
      会命中该门，语义不变。

    返回 (w, h)，均已 clamp 到 [0, limit]。
    """
    w = int(round(float(w_px)))
    h = int(round(float(h_px)))
    if w < 0:
        w = 0
    if h < 0:
        h = 0
    m = w if w > h else h
    if m <= limit or m == 0:
        return w, h
    s = float(limit) / float(m)
    w = int(round(w * s))
    h = int(round(h * s))
    return (limit if w > limit else w), (limit if h > limit else h)


def pack_item(cu_px, cv_px, w_px, h_px, score_pct, target_slot, ring_no, flags,
              dx_0p1mm=0, dy_0p1mm=0, x_0p1mm=0, y_0p1mm=0, center_q4=False):
    """一项 = 20 字节（§7.3）：w/h 为 u16 原样像素，不再压缩。cu/cv 是外接框中心，是闭环的直接测量。"""
    ww, hh = fit_wh_u16(w_px, h_px)
    return struct.pack(">hhhhHHBBBBhh",
                       int(dx_0p1mm), int(dy_0p1mm), int(x_0p1mm), int(y_0p1mm),
                       ww, hh, int(score_pct) & 0xFF,
                       int(target_slot) & 0xFF, int(ring_no) & 0xFF, int(flags) & 0xFF,
                       int(round(float(cu_px) * 16)) if center_q4 else int(cu_px),
                       int(round(float(cv_px) * 16)) if center_q4 else int(cv_px))


def pack_vision_result(items, pose_echo=None, center_q4=False):
    """body = [n u8][flags u8][items...][可选 lift/extend ÷16 各 u16]（§7.3/§7.4）。"""
    if len(items) > MAX_ITEMS:
        items = items[:MAX_ITEMS]
    flags = (BODY_F_POSE_ECHO if pose_echo else 0) | (BODY_F_CENTER_Q4 if center_q4 else 0)
    body = struct.pack(">BB", len(items), flags) + b"".join(items)
    if pose_echo:
        body += struct.pack(">HH", int(pose_echo[0]) & 0xFFFF, int(pose_echo[1]) & 0xFFFF)
    return body


class ArmUart:
    """UART0 链路的设备端封装：成帧发送 + 收字节解帧 + 下行消息回调。

    线程/协程安全：只在单一线程（app 的 step）里调用 poll()/send()。
    """

    def __init__(self, dev="/dev/ttyS0", baud=115200, on_msg=None, log=None):
        self._dev_path = dev
        self._baud = int(baud)
        self._on_msg = on_msg
        self._log = log or (lambda *a: None)
        self._uart = None
        self._st = 0
        self._flen = 0
        self._buf = bytearray()
        self._fidx = 0
        self._crc = 0
        # 统计（供日志/自检）
        self.tx_frames = 0
        self.rx_frames = 0
        self.rx_crc_err = 0
        self.rx_drops = 0
        self.tx_err = 0
        self.last_tx_bytes = 0

    # ── 打开 / 关闭 ──────────────────────────────────────────────
    def open(self):
        from maix import uart, pinmap, err, app as maix_app
        # 抢字节是本链路头号坑，启动时明确检查，避免误判成接线/波特率问题
        try:
            method = maix_app.get_sys_config_kv("comm", "method")
            self._log("[uart] sys_conf [comm] method = %s" % method)
            if method == "uart":
                self._log("[uart] !! method=uart 会抢 UART0 字节，必须先置 none 并重启 launcher")
        except Exception as exc:
            self._log("[uart] 读 comm.method 失败（忽略）：%r" % (exc,))
        for pin, func in (("A16", "UART0_TX"), ("A17", "UART0_RX")):
            err.check_raise(pinmap.set_pin_function(pin, func),
                            "set_pin_function %s -> %s failed" % (pin, func))
        self._uart = uart.UART(self._dev_path, self._baud)
        # 打开后必须等一拍再发首帧：bring-up 工具实测同样处理（立即写会丢）
        time.sleep(0.2)
        self._log("[uart] %s @%d opened" % (self._dev_path, self._baud))
        return True

    def close(self):
        self._uart = None

    # ── 发送 ────────────────────────────────────────────────────
    def send(self, msg_type, body=b"", flags=0):
        if self._uart is None:
            return False
        try:
            frame = build_frame(msg_type, body, flags=flags)
            n = self._uart.write(frame)
            self.tx_frames += 1
            self.last_tx_bytes = n or 0
            if not n or n < len(frame):
                self.tx_err += 1
                self._log("[uart] tx 短写/失败 type=0x%02X 想发 %d 实发 %s"
                          % (msg_type, len(frame), n))
                return False
            return True
        except Exception as exc:
            self.tx_err += 1
            self._log("[uart] tx 失败 %s: %r" % (hex(msg_type), exc))
            return False

    # ── 接收 ────────────────────────────────────────────────────
    def poll(self):
        """排空收缓冲；完整且 CRC 正确的帧回调 on_msg(type, body, flags)。返回收帧数。"""
        if self._uart is None:
            return 0
        if self._uart.available() <= 0:
            return 0
        data = self._uart.read(-1)
        if not data:
            return 0
        got = 0
        for b in data:
            if self._st == 0:
                if b == 0xAA:
                    self._st = 1
            elif self._st == 1:
                if 1 <= b <= 127:
                    self._flen, self._fidx, self._buf, self._st = b, 0, bytearray(), 2
                else:
                    self.rx_drops += 1
                    self._st = 0
            elif self._st == 2:
                self._buf.append(b)
                self._fidx += 1
                if self._fidx >= self._flen:
                    self._st = 3
            else:
                if crc8_atm(self._buf) == b:
                    self.rx_frames += 1
                    got += 1
                    self._dispatch(bytes(self._buf))
                else:
                    self.rx_crc_err += 1
                self._st = 0
        return got

    def _dispatch(self, payload):
        if len(payload) < HDR_LEN or payload[0] != 0xFE:
            return
        msg_type = payload[1]
        if msg_type >= 0x20:
            return
        flags = struct.unpack(">H", payload[10:12])[0]
        body_len = payload[12]
        if HDR_LEN + body_len != len(payload):
            return
        body = payload[HDR_LEN:]
        if self._on_msg is not None:
            try:
                self._on_msg(msg_type, body, flags)
            except Exception as exc:
                self._log("[uart] on_msg 异常: %r" % (exc,))

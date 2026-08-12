"""
ZDT_XS 系列闭环步进电机 — 自定义二进制协议（Emm 固件）
======================================================
通过 MaixCAM Pro UART 与 CAN 收发模块通信。
协议参考：ZDT闭环步进电机用户手册 V1.0.5

物理层参数：115200 8N1，默认地址 ID=1，校验模式 0x6B
"""

import time
from maix import uart, pinmap, err

# ---------- 帧常量 ----------
CHECKSUM_6B = 0x6B          # 固定校验字节

# 方向
DIR_CW  = 0x00
DIR_CCW = 0x01

# 运动模式
MODE_ABSOLUTE = 0x00
MODE_RELATIVE = 0x01

# 控制模式
CTRL_OPEN  = 0x00            # 开环
CTRL_FOC   = 0x01            # 闭环 FOC

# 脉冲换算：1.8° 电机 @ 16 细分 = 3200 pulse/rev
PULSES_PER_REV = 3200


class MotorProtocol:
    """单台 ZDT 电机的协议封装"""

    def __init__(self, serial: uart.UART, addr: int = 1):
        """
        serial : maix.uart.UART — 已打开的串口
        addr   : 电机地址 ID (1-255, 0=广播)
        """
        self._uart = serial
        self._addr = addr

    # ==================== 基础帧构建 ====================

    def _send(self, payload: bytes) -> None:
        """发送原始帧：[payload] + 0x6B"""
        self._uart.write(payload + b'\x6B')

    # ==================== 使能 / 停止 ====================

    def enable(self, state: bool = True, sync: bool = False) -> None:
        """
        使能 / 失能电机
        state: True=使能, False=失能
        sync : True=排队等待多机同步触发
        """
        self._send(bytes([
            self._addr, 0xF3, 0xAB,
            0x01 if state else 0x00,
            0x01 if sync else 0x00,
        ]))

    def stop(self, sync: bool = False) -> None:
        """立即停止"""
        self._send(bytes([
            self._addr, 0xFE, 0x98,
            0x01 if sync else 0x00,
        ]))

    def sync_trigger(self) -> None:
        """触发多机同步运动（send addr=0 for broadcast）"""
        self._send(bytes([self._addr, 0xFF, 0x66]))

    # ==================== 速度模式 ====================

    def set_velocity(self, rpm: int, direction: int = DIR_CW,
                     acc: int = 10, sync: bool = False) -> None:
        """
        速度模式
        rpm       : 转速 0-3000 RPM
        direction : DIR_CW / DIR_CCW
        acc       : 加速度 0-255 (0=直启)
        sync      : 排队同步
        """
        rpm = max(0, min(3000, rpm))
        self._send(bytes([
            self._addr, 0xF6,
            direction,
            (rpm >> 8) & 0xFF, rpm & 0xFF,
            acc,
            0x01 if sync else 0x00,
        ]))

    # ==================== 位置模式 ====================

    def set_position(self, pulses: int, rpm: int = 500,
                     direction: int = DIR_CW, acc: int = 10,
                     mode: int = MODE_RELATIVE, sync: bool = False) -> None:
        """
        位置模式
        pulses    : 脉冲数（相对）或目标角度（绝对），3200/rev
        rpm       : 转速
        direction : 方向
        acc       : 加速度
        mode      : MODE_ABSOLUTE / MODE_RELATIVE
        sync      : 排队同步
        """
        rpm = max(0, min(3000, rpm))
        self._send(bytes([
            self._addr, 0xFD,
            direction,
            (rpm >> 8) & 0xFF, rpm & 0xFF,
            acc,
            (pulses >> 24) & 0xFF,
            (pulses >> 16) & 0xFF,
            (pulses >> 8) & 0xFF,
            pulses & 0xFF,
            0x01 if mode == MODE_RELATIVE else 0x00,
            0x01 if sync else 0x00,
        ]))

    def set_angle(self, degrees: float, rpm: int = 500,
                  direction: int = DIR_CW, acc: int = 10,
                  mode: int = MODE_RELATIVE, sync: bool = False) -> None:
        """角度控制（内部换算为脉冲）"""
        pulses = int(degrees / 360.0 * PULSES_PER_REV)
        self.set_position(pulses, rpm, direction, acc, mode, sync)

    # ==================== 读取参数 ====================

    def read_param(self, func_code: int, aux_code: int = 0) -> None:
        """
        发送读取命令（不解析响应，交给上层处理）
        func_code : 功能码
        aux_code  : 辅助码（0x42→0x6C, 0x43→0x7A, 其他→0）
        """
        if aux_code:
            self._send(bytes([self._addr, func_code, aux_code]))
        else:
            self._send(bytes([self._addr, func_code]))

    def request_position(self) -> None:
        """请求实时位置"""
        self.read_param(0x36)

    def request_speed(self) -> None:
        """请求实时转速"""
        self.read_param(0x35)

    def request_status(self) -> None:
        """请求状态标志"""
        self.read_param(0x3A)

    def request_version(self) -> None:
        """请求固件版本"""
        self.read_param(0x1F)

    def request_encoder(self) -> None:
        """请求编码器值"""
        self.read_param(0x31)

    # ==================== 设置参数 ====================

    def set_ctrl_mode(self, mode: int, save: bool = False) -> None:
        """
        切换开环/闭环
        mode : CTRL_OPEN / CTRL_FOC
        save : 写入 EEPROM
        """
        self._send(bytes([
            self._addr, 0x46, 0x69,
            0x01 if save else 0x00,
            mode,
        ]))

    def reset_position(self) -> None:
        """当前位置清零"""
        self._send(bytes([self._addr, 0x0A, 0x6D]))

    def clear_stall(self) -> None:
        """解除堵转保护"""
        self._send(bytes([self._addr, 0x0E, 0x52]))

    # ==================== 回零 ====================

    def home_trigger(self, mode: int = 0, sync: bool = False) -> None:
        """触发回零"""
        self._send(bytes([
            self._addr, 0x9A, mode,
            0x01 if sync else 0x00,
        ]))

    def home_cancel(self) -> None:
        """取消回零"""
        self._send(bytes([self._addr, 0x9C, 0x48]))

    def home_set_zero(self, save: bool = True) -> None:
        """设置当前为零点"""
        self._send(bytes([
            self._addr, 0x93, 0x88,
            0x01 if save else 0x00,
        ]))


# ==================== 响应解析 ====================

def parse_position_response(data: bytes) -> tuple[float, bool]:
    """
    解析 0x36 实时位置响应
    返回 (角度_deg, 成功)
    响应帧: [Addr] [0x36] [Sign] [P15..8] [P7..0] [0x6B]
    """
    if len(data) < 5 or data[1] != 0x36:
        return 0.0, False
    sign = data[2]
    raw = (data[3] << 8) | data[4]
    angle = raw * 360.0 / 65536.0
    if sign:
        angle = -angle
    return angle, True


def parse_speed_response(data: bytes) -> tuple[int, bool]:
    """
    解析 0x35 实时转速响应
    返回 (rpm, 成功)
    """
    if len(data) < 5 or data[1] != 0x35:
        return 0, False
    sign = data[2]
    raw = (data[3] << 8) | data[4]
    rpm = raw if not sign else -raw
    return rpm, True


def parse_status_response(data: bytes) -> tuple[dict, bool]:
    """
    解析 0x3A 状态标志响应
    返回 (flags_dict, 成功)
    """
    if len(data) < 3 or data[1] != 0x3A:
        return {}, False
    f = data[2]
    return {
        'enabled':    bool(f & 0x01),
        'reached':    bool(f & 0x02),
        'collision1': bool(f & 0x04),
        'collision2': bool(f & 0x08),
        'limit_L':    bool(f & 0x10),
        'limit_R':    bool(f & 0x20),
        'overcurrent':bool(f & 0x80),
    }, True


def read_response(ser: uart.UART, timeout_ms: int = 200) -> bytes:
    """
    从串口读取一个完整响应帧（以 0x6B 为结束标志）
    返回 bytes，超时返回 b''
    """
    t0 = time.ticks_ms()
    buf = bytearray()
    while time.ticks_ms() - t0 < timeout_ms:
        b = ser.read(1)
        if b:
            buf.extend(b)
            if b[0] == 0x6B:
                return bytes(buf)
        time.sleep_ms(1)
    return bytes(buf) if buf else b''


# ==================== 串口初始化 ====================

def open_motor_uart(device: str = "/dev/ttyS1",
                    tx_pin: str = "A19",
                    rx_pin: str = "A18",
                    baudrate: int = 115200) -> uart.UART:
    """
    在 MaixCAM Pro 上打开电机通信串口。
    默认使用 UART1 (A18 RX, A19 TX)，避免 UART0 启动日志干扰。
    """
    err.check_raise(
        pinmap.set_pin_function(tx_pin, "UART1_TX"),
        "set TX pin failed")
    err.check_raise(
        pinmap.set_pin_function(rx_pin, "UART1_RX"),
        "set RX pin failed")

    ser = uart.UART(device, baudrate)
    print(f"[motor_protocol] UART opened: {device} @ {baudrate}")
    return ser

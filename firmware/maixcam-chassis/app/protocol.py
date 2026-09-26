# -*- coding: utf-8 -*-
"""ESP32 串口帧协议：组帧 + 切帧（与 firmware/esp32-chassis/src/main.cpp 对齐）。

线格式：`0xAA [len] [payload...]`，len = payload 字节数（含 payload 首字节 0xFE）。
长度上限由固件 UART_MAX_PAYLOAD 决定，这里只发短帧。

上报帧（15 字节定长，payload = FE <cmd> + 11B）：
  0x05 状态帧  [x_i32][y_i32][yaw_i16 0.01°][flags]  flags bit0=moving bit1=calibrated
  0x09 到位事件[reason][x_i32][y_i32][yaw_i16]       reason 0=平移 1=转向 2=看门狗
  0x0A BOOT    [reason][seq_i32]
ACK（4 字节，独立于定长帧）：0xAA 0x02 0x01 [status]  status 1=执行 0=拒绝
"""

import struct

HEAD = 0xAA
STREAM = 0xFE
REPORT_LEN = 15
ACK_LEN = 4

RPT_ACK = 0x01
RPT_STATUS = 0x05
RPT_ARRIVED = 0x09
RPT_BOOT = 0x0A

CMD_MOVE = 0x01
CMD_STOP = 0x02
CMD_ENABLE = 0x03
CMD_TURN = 0x04
CMD_CALIBRATE = 0x06
CMD_MOVE_TO = 0x07
CMD_TURN_TO = 0x08
CMD_IMU_GYRO_CALIB = 0x11

ARRIVED_REASON = {0: "平移到位", 1: "转向到位", 2: "看门狗超时"}


def wrap(payload):
    """加帧头与长度字节。"""
    payload = bytes(payload)
    return bytes([HEAD, len(payload)]) + payload


def pack_calibrate(x, y, heading_c=None):
    """0x06 CALIBRATE：标定位置（可选航向 0.01°），不触发移动。"""
    if heading_c is None:
        return struct.pack(">BBii", STREAM, CMD_CALIBRATE, int(x), int(y))
    return struct.pack(">BBiii", STREAM, CMD_CALIBRATE, int(x), int(y), int(heading_c))


def pack_move_to(tx, ty, speed):
    """0x07 MOVE_TO：移动到地图目标点。"""
    return struct.pack(">BBiiH", STREAM, CMD_MOVE_TO, int(tx), int(ty), int(speed))


def pack_turn_to(heading_c):
    """0x08 TURN_TO：场地系绝对航向（0.01°，固件四点量化）。"""
    return struct.pack(">BBi", STREAM, CMD_TURN_TO, int(heading_c))


def pack_stop():
    """0x02 STOP：停机 + 清队列（不发 ARRIVED）。"""
    return struct.pack(">BB", STREAM, CMD_STOP)


def pack_imu_calib():
    """0x11 IMU_GYRO_CALIB：E56 官方陀螺校准（0x70），车必须完全静止。

    注意：固件对该命令恒回 ACK=1（只表示帧已写入 IMU 串口），
    "IMU 是否在线"要看 IMU 回的 0x81 应答 —— 固件会打印
    `[I] calib resp cmd=0x70 status=1 OK`，用 GET /rawlog 取。
    """
    return struct.pack(">BB", STREAM, CMD_IMU_GYRO_CALIB)


def extract_ack(buf):
    """提取第一个 ACK 帧，返回 (status|None, 剩余缓冲)。"""
    tag = bytes([HEAD, 0x02, RPT_ACK])
    i = buf.find(tag)
    if i < 0 or i + ACK_LEN > len(buf):
        return None, buf
    return buf[i + 3], buf[:i] + buf[i + ACK_LEN:]


# 保底的"可能的帧头残片"长度：一帧 15 字节，头部 4 字节，留够跨界拼接的余量
KEEP_TAIL = 32


def split_reports_ex(buf):
    """按 15 字节定长切上报帧，返回 (frames, 剩余缓冲, junk)。

    junk = 确定不属于任何上报帧的字节：ESP32 用同一个 USB CDC 打印的文字日志
    （[C] CAN OK / [Z] CAN bus not operational / [M] Motors ENABLE ...）就混在
    帧流里。以前这些字节被静默丢弃，排查"命令 ACK 了但底盘不动"时等于瞎猜；
    现在原样交回调用方，由 bridge 收集成可读文本。

    只认三种已知帧头；找不到帧头时除尾部 KEEP_TAIL 字节（可能是跨读取的帧头残片）
    外都算 junk。
    """
    frames = []
    junk = b""
    tags = [bytes([HEAD, 0x0D, STREAM, c]) for c in (RPT_STATUS, RPT_ARRIVED, RPT_BOOT)]
    while True:
        i = -1
        for tag in tags:
            j = buf.find(tag)
            if j >= 0 and (i < 0 or j < i):
                i = j
        if i < 0:
            if len(buf) > KEEP_TAIL:
                junk += buf[:-KEEP_TAIL]
                buf = buf[-KEEP_TAIL:]
            return frames, buf, junk
        if i > 0:
            junk += buf[:i]
            buf = buf[i:]
        if len(buf) < REPORT_LEN:
            return frames, buf, junk
        frames.append(buf[:REPORT_LEN])
        buf = buf[REPORT_LEN:]


def split_reports(buf):
    """兼容旧签名：只取 (frames, 剩余缓冲)。"""
    frames, rest, _junk = split_reports_ex(buf)
    return frames, rest


def parse_report(frame):
    """解析 15 字节上报帧 → dict。"""
    cmd = frame[3]
    if cmd == RPT_STATUS:
        x, y = struct.unpack(">ii", frame[4:12])
        yaw_c = struct.unpack(">h", frame[12:14])[0]
        flags = frame[14]
        return {"kind": "status", "x": x, "y": y, "yaw_deg": yaw_c / 100.0,
                "moving": bool(flags & 0x01), "calibrated": bool(flags & 0x02)}
    if cmd == RPT_BOOT:
        return {"kind": "boot", "reason": frame[4],
                "seq": struct.unpack(">i", frame[5:9])[0]}
    reason = frame[4]
    x, y = struct.unpack(">ii", frame[5:13])
    yaw_c = struct.unpack(">h", frame[13:15])[0]
    return {"kind": "arrived", "reason": reason, "x": x, "y": y, "yaw_deg": yaw_c / 100.0}

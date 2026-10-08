# -*- coding: utf-8 -*-
"""ESP32 串口帧协议：组帧 + 切帧（与 firmware/esp32-chassis/src/main.cpp 对齐）。

线格式：`0xAA [len] [payload...]`，len = payload 字节数（含 payload 首字节 0xFE）。
长度上限由固件 UART_MAX_PAYLOAD 决定，这里只发短帧。

上报帧（15 字节定长，payload = FE <cmd> + 11B）：
  0x05 状态帧  [x_i32][y_i32][yaw_i16 0.01°][flags]  flags bit0=moving bit1=calibrated
                                                      bit2=radar_pose_ok（舵机确定位，雷达外参成立）
  0x09 到位事件[reason][x_i32][y_i32][yaw_i16]       reason 0=平移 1=转向 2=看门狗
  0x0A BOOT    [reason][seq_i32]
  0x0B 陀螺标度[cw_i16][ccw_i16][coarse_i16]  各 ×10000（改完/BOOT 时上报真值）
  0x2C 障碍物  [idx][x_i16][y_i16][w_cm][h_cm][n][dist_u16][flags]  每条一帧，
        场地系 mm（外参/聚类都在 ESP32，见 firmware/esp32-chassis/src/radar_obst.cpp）；
        flags bit0=本批最后一帧 bit1=多圈确认
  0x2D 雷达统计[rx_i16][ry_i16][blind_u8 ×10mm][pts_u16][rej_u16][ncls][flags]
        每次更新一帧：雷达场地位置 + 自身回波扇区剔除距离上限 + 本圈点数/剔除数/簇数；
        保留数由 pts-rej 推导（固件里恒等）；flags bit0=已标定 bit1=本批结束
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
RPT_GYRO_SCALE = 0x0B
RPT_OBST = 0x2C        # 障碍物（场地系），每条一帧
RPT_RADAR = 0x2D       # 雷达统计（雷达位姿 + 点云/剔除/簇计数），每次更新一帧

CMD_MOVE = 0x01
CMD_STOP = 0x02
CMD_ENABLE = 0x03
CMD_TURN = 0x04
CMD_CALIBRATE = 0x06
CMD_MOVE_TO = 0x07
CMD_TURN_TO = 0x08
CMD_IMU_GYRO_CALIB = 0x11
CMD_SET_GYRO_SCALE = 0x12
CMD_SET_RADAR_DUTY = 0x13
CMD_SERVO_SET = 0x21
CMD_SERVO_US = 0x2A    # 脉宽直控（舵机量程标定；绕过脉宽↔角度映射）
CMD_ARM_JOG = 0x26     # 相对点动（标定通道；不依赖软件侧绝对坐标）
CMD_ARM_POS = 0x27     # 只读遥测：电机位置/到位/故障
CMD_ARM_SOFT_HOME = 0x2B  # 软接触回零（速度模式唯一用途；同步阻塞、会顶硬限位）
CMD_ARM_TELEM = 0x2C      # 只读遥测：实时转速 + 相电流（标定堵转阈值）
CMD_ARM_CALIB_ABORT = 0x2D # 校准专用中止：**只停该轴**（≠0x02 全机急停）

RPT_ARM_POS = 0x28     # 上行：0xFE 0x28 [axis][flags][pos_i32][target_i32] 大端
RPT_SOFT_HOME = 0x2E   # 上行：0xFE 0x2E [axis][hit|reason<<1][pos_i32][ma_u16][elapsed_u24]
RPT_ARM_TELEM = 0x2F   # 上行：0xFE 0x2F [axis][ok][rpm][ma][rsv]

ARRIVED_REASON = {0: "平移到位", 1: "转向到位", 2: "看门狗超时"}


def wrap(payload):
    """加帧头与长度字节。"""
    payload = bytes(payload)
    return bytes([HEAD, len(payload)]) + payload


def pack_calibrate(x, y, heading_c=None):
    """0x06 CALIBRATE：标定当前位置，不触发移动。

    两种形态语义完全不同（固件 map.cpp:69 / map.cpp:88，别混）：

    带 heading_c（3 参数，主用）→ map_calibrate_heading()：
      位置锚点 + heading_origin_deg/world_heading_deg = heading_c
      + mecanum_reset_world_yaw_reference()（世界系 +X = 当前车头）。
      即"把车此刻的朝向定义为 heading 对应的场地方向"——航向零点就地重定义。

    不带 heading_c（2 参数）→ map_calibrate()：
      只播位置坐标 + 重置显示基准，【不重置 world_yaw0】。
      设计理由：航向零点的默认来源是"ESP32 复位瞬间车头朝向"，2 参数形态
      把该默认基准保留给 boot 语义，因此搬车/复位后只发 2 参数会留下固定航向偏差。

    ⚠️ 运动前自检：标定后必须读 /status，确认 yaw ≈ 期望朝向，再发 TURN_TO/MOVE_TO。
    实测翻车（2026-09-26）：ESP32 单独复位时车头朝东，只发了 2 参数标定，
    固件仍按"boot 车头=180°"换算 → TURN_TO(90/180/270/0) 整体偏 ~90° → 车乱转。
    """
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
    """0x11 IMU_GYRO_CALIB：IMU 官方陀螺校准（IWT603 写 GZOFFSET），车必须完全静止。

    注意：固件对该命令的 ACK 表示"后端校准命令已执行"（后端离线则回 0），
    写寄存器是否生效看 IMU 侧日志——固件会打印
    `[I] IWT603 GZOFFSET <- ...`，用 GET /rawlog 取。
    """
    return struct.pack(">BB", STREAM, CMD_IMU_GYRO_CALIB)


def pack_set_gyro_scale(cw, ccw, coarse):
    """0x12 SET_GYRO_SCALE：运行时改陀螺标度（调试台/页面微调用）。

    只写 RAM：ESP32 复位即回到编译期宏值，因此改完必须看 0x0B 回读
    （桥 /status 里的 gyro_scale 就是固件报回来的真值，不是本地缓存）。
    固件侧逐项带范围校验（cw/ccw ∈ [0.5,1.5]，coarse ∈ [1.0,4.0]），超界忽略。
    """
    def q(v):
        return max(-32768, min(32767, int(round(float(v) * 10000))))
    return struct.pack(">BBhhh", STREAM, CMD_SET_GYRO_SCALE,
                       q(cw), q(ccw), q(coarse))


def pack_set_radar_duty(pct):
    """0x13 SET_RADAR_DUTY [pct]：雷达 M_CTR 占空比 0..100（只存 RAM）。

    转速与角分辨率此消彼长（采样率恒定 ~4050 点/s）：100% → 12.3Hz/1.11°每点，
    0% → 7.4Hz/0.66°每点。现场按"单圈轮廓点数够不够"选，不是越高越好。

    ⚠ 范围由固件判定，桥不做领域校验。
    """
    pct = int(pct)
    if not 0 <= pct <= 255:
        raise ValueError("pct 超出 1 字节（0~255）")
    return struct.pack(">BBB", STREAM, CMD_SET_RADAR_DUTY, pct)


def pack_servo_us(servo_id, us):
    """0x2A SERVO_US：脉宽直控（舵机量程标定专用）。

    为什么需要：所有角度控制都建立在"脉宽↔角度"映射上，该映射需逐路实测。
    id：0=转臂 1=雷达 2=物料盘 3=夹爪。

    ⚠ **不做量程校验**：每路的脉宽边界（ARM_ROT_MIN/MAX_US 等）权威在固件
    config/manip.h。桥只做结构性校验（能否装进帧字段）。
    """
    sid = int(servo_id)
    us = int(us)
    if not 0 <= sid <= 255:
        raise ValueError("servo_id 超出 1 字节（0~255）")
    if not 0 <= us <= 65535:
        raise ValueError("us 超出 u16 可表示范围（0~65535）")
    return struct.pack(">BBBH", STREAM, CMD_SERVO_US, sid, us)


def pack_arm_jog(axis, delta, rpm):
    """0x26 ARM_JOG：相对点动。

    为什么标定要用相对模式：0x22/arm_move 是【绝对】位置模式，要求先知道电机内部坐标；
    若软件侧尚未回读位置就发绝对目标，轴可能反向猛冲。相对点动无此依赖。
    axis: 0=升降(#5) 1=伸缩(#6)；delta: 编码器计数（正负决定方向，符号待实机标定）；
    rpm: 转速。

    ⚠ **不做领域校验**：轴号合法性、rpm 上限、软限位全在固件（arm_jog 会拒绝并
    经 /rawlog 的 [A!] 行说明原因）。桥只保证能装进帧字段。
    """
    axis = int(axis)
    delta = int(delta)
    rpm = int(rpm)
    if not 0 <= axis <= 255:
        raise ValueError("axis 超出 1 字节（0~255）")
    if not -2147483648 <= delta <= 2147483647:
        raise ValueError("delta 超出 i32 可表示范围")
    if not 0 <= rpm <= 65535:
        raise ValueError("rpm 超出 u16 可表示范围")
    # payload = FE 26 axis delta_i32 rpm_u16 = 9 字节（与固件 case 0x26 的 len==9 对齐）
    return struct.pack(">BBBiH", STREAM, CMD_ARM_JOG, axis, delta, rpm)


def pack_arm_pos(axis):
    """0x27 ARM_POS：请求单轴位置/状态遥测（应答 0x28）。

    ⚠ 轴号合法性由固件判定（越界回 ACK=0），桥不做领域校验。
    """
    axis = int(axis)
    if not 0 <= axis <= 255:
        raise ValueError("axis 超出 1 字节（0~255）")
    return struct.pack(">BBB", STREAM, CMD_ARM_POS, axis)


def pack_arm_telem(axis):
    """0x2C ARM_TELEM：只读实时转速+相电流（标定堵转阈值用）。"""
    axis = int(axis)
    if not 0 <= axis <= 255:
        raise ValueError("axis 超出 1 字节（0~255）")
    return struct.pack(">BBB", STREAM, CMD_ARM_TELEM, axis)


def pack_arm_soft_home(axis, rpm, poll_ms, stall_eps_counts, stall_win,
                       aux_ma, max_travel_counts, timeout_ms, direction):
    """0x2B ARM_SOFT_HOME：软接触回零（速度模式唯一用途）。

    ⚠ 同步阻塞、会真顶住机械硬限位。调用方须确保现场安全、有人看管。
    参数必须来自实机标定基线（先 POST /arm_telem 读空载转速/电流），禁止臆填。

    判据（实测定案，见 arm.h）：
      aux_ma > 0 → **电流为主**：连续 stall_win 次相电流 > aux_ma 即命中（不看位置）。
        为什么不用位置：本机构顶到上端后传动打滑/跳齿，编码器照转（实测顶死后仍推进
        5932 counts）⇒ 位置判据等不到"停滞"，只会超时磨齿。
        实测电流：静止 ~380mA、行程/上升负载 478~1076mA、顶住 **2567mA** ⇒ 建议 1600~2000。
      aux_ma = 0 → 退回位置停滞判据（连续 stall_win 次 |Δpos| <= stall_eps_counts）。
    poll_ms：位置采样节拍；必须显著小于电机心跳保护时间（固件 ARM_HEARTBEAT_MS=2000，
      采样时的位置回读同时充当喂狗），固件侧上限 1000ms。

    ⚠ 不做领域校验（固件 arm_soft_home 会拒绝非法参数并打印原因）。
    协议只保证装得进帧字段。
    """
    axis = int(axis)
    # payload = FE 2B axis(1) rpm(2) poll(2) eps(4) win(1) aux(2) travel(4) timeout(4) dir(1) = 23
    # 与固件 case 0x2B 的 len==23 对齐（含 FE）。
    # 字段：STREAM(B) CMD(B) axis(B) rpm(H) poll(H) eps(i) win(B) aux(H) travel(i) timeout(I) dir(B)
    frame = struct.pack(">BBbHHibHiIB", STREAM, CMD_ARM_SOFT_HOME, axis,
                        int(rpm), int(poll_ms), int(stall_eps_counts),
                        int(stall_win), int(aux_ma), int(max_travel_counts),
                        int(timeout_ms), int(direction) & 0xFF)
    # 结构性自检（不是领域校验，不复制固件语义）：payload 长度必须与固件
    # case 0x2B 的 len==23 一致。曾因注释算错（把 19 记成 18）导致"桥发的帧
    # 固件永远 reject"，而两边都不报错——这种静默错位必须在这里挡死。
    if len(frame) != 23:
        raise ValueError("0x2B payload 应为 23 字节，实为 %d（协议错位）" % len(frame))
    return frame


def pack_arm_calib_abort(axis):
    """0x2D ARM_CALIB_ABORT [axis]：校准专用中止，**只停该轴**。

    ⛔ 与 0x02 STOP（全机急停：停轮+停臂+冻结取放序列）严格区分。
    一次"只想停这根轴"的校准中止不该外溢成整车动作——校准语义自包含在 arm 内。
    """
    axis = int(axis)
    if not 0 <= axis <= 255:
        raise ValueError("axis 超出 1 字节（0~255）")
    return struct.pack(">BBB", STREAM, CMD_ARM_CALIB_ABORT, axis)


def pack_servo_set(servo_id, angle_deg):
    """0x21 SERVO_SET：舵机直控（0.1°，调试通道）。

    id：0=转臂 1=雷达收放 2=物料盘 3=夹爪（引脚对应见固件 config/manip.h）。

    ⚠ **本函数不做量程校验**：各路量程（转臂 270°、夹爪 180° 等）的权威在
    固件 config/manip.h 的 *_MIN/MAX_DEG，由 servo_set_deg() 限幅 + 越界拒绝。
    桥只负责组帧与转述固件 ACK。桥若另抄一份量程，就会出现"固件改了、桥没改"
    的静默不一致（2026-10-08 实测：固件已支持转臂 270°，桥仍按 180° 拒发）。
    这里只保留**协议结构性**校验：id/ddeg 必须能装进帧字段（否则组帧即崩）。
    """
    sid = int(servo_id)
    if not 0 <= sid <= 255:
        raise ValueError("servo_id 超出 1 字节（0~255）")
    ddeg = int(round(float(angle_deg) * 10))
    if not -32768 <= ddeg <= 32767:
        raise ValueError("angle_deg 超出 i16 可表示范围（-3276.8~3276.7°）")
    return struct.pack(">BBBh", STREAM, CMD_SERVO_SET, sid, ddeg)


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
    tags = [bytes([HEAD, 0x0D, STREAM, c])
            for c in (RPT_STATUS, RPT_ARRIVED, RPT_BOOT, RPT_GYRO_SCALE,
                      RPT_OBST, RPT_RADAR, RPT_ARM_POS,
                      RPT_SOFT_HOME, RPT_ARM_TELEM)]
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
    if cmd == RPT_SOFT_HOME:
        # payload(13) = FE 2E axis [hit|reason<<1] pos_i32 ma_u16 elapsed_u24
        axis = frame[4]
        hr = frame[5]
        pos = struct.unpack(">i", frame[6:10])[0]
        ma = struct.unpack(">H", frame[10:12])[0]
        elapsed = (frame[12] << 16) | (frame[13] << 8) | frame[14]
        return {"kind": "soft_home", "axis": axis, "hit": bool(hr & 1),
                "reason": (hr >> 1) & 0x07, "pos": pos, "ma": ma,
                "elapsed_ms": elapsed}
    if cmd == RPT_ARM_TELEM:
        # payload(13) = FE 2F axis ok rpm_u16 ma_u16 ...
        axis = frame[4]
        ok = bool(frame[5])
        rpm = struct.unpack(">H", frame[6:8])[0]
        ma = struct.unpack(">H", frame[8:10])[0]
        return {"kind": "arm_telem", "axis": axis, "ok": ok, "rpm": rpm, "ma": ma}
    if cmd == RPT_ARM_POS:
        # payload(13) = FE 28 axis flags pos_i32 target_i32 rsv
        axis = frame[4]
        flags = frame[5]
        pos = struct.unpack(">i", frame[6:10])[0]
        target = struct.unpack(">i", frame[10:14])[0]
        return {"kind": "arm_pos", "axis": axis, "flags": flags,
                "present": bool(flags & 1), "busy": bool(flags & 2),
                "failed": bool(flags & 4), "pos": pos, "target": target}
    if cmd == RPT_STATUS:
        x, y = struct.unpack(">ii", frame[4:12])
        yaw_c = struct.unpack(">h", frame[12:14])[0]
        flags = frame[14]
        return {"kind": "status", "x": x, "y": y, "yaw_deg": yaw_c / 100.0,
                "moving": bool(flags & 0x01), "calibrated": bool(flags & 0x02),
                # bit2=radar_pose_ok：舵机已到确定位且不在斜坡中（雷达外参成立的前提）。
                # 2026-10-06 用户定案：舵机悬空/未确定时雷达安装角任意 ⇒ 雷达坐标不可信。
                "radar_pose_ok": bool(flags & 0x04)}
    if cmd == RPT_BOOT:
        return {"kind": "boot", "reason": frame[4],
                "seq": struct.unpack(">i", frame[5:9])[0]}
    if cmd == RPT_GYRO_SCALE:
        cw_i, ccw_i, coarse_i = struct.unpack(">hhh", frame[4:10])
        return {"kind": "gyro_scale", "cw": cw_i / 10000.0,
                "ccw": ccw_i / 10000.0, "coarse": coarse_i / 10000.0}
    if cmd == RPT_OBST:
        x, y = struct.unpack(">hh", frame[5:9])
        dist = struct.unpack(">H", frame[12:14])[0]
        return {"kind": "obstacle", "idx": frame[4], "x": x, "y": y,
                "w": frame[9] * 10, "h": frame[10] * 10, "n": frame[11],
                "dist": dist, "last": bool(frame[14] & 0x01),
                "confirmed": bool(frame[14] & 0x02)}
    if cmd == RPT_RADAR:
        rx, ry = struct.unpack(">hh", frame[4:8])
        blind = frame[8] * 10                                  # 10mm 单位
        pts, rej = struct.unpack(">HH", frame[9:13])
        return {"kind": "radar_stat", "radar_x": rx, "radar_y": ry,
                "blind_mm": blind, "points": pts, "rejected": rej,
                "kept": max(0, pts - rej), "clusters": frame[13],
                "calibrated": bool(frame[14] & 0x01), "last": bool(frame[14] & 0x02)}
    reason = frame[4]
    x, y = struct.unpack(">ii", frame[5:13])
    yaw_c = struct.unpack(">h", frame[13:15])[0]
    return {"kind": "arrived", "reason": reason, "x": x, "y": y, "yaw_deg": yaw_c / 100.0}

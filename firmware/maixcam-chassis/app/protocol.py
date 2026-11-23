# -*- coding: utf-8 -*-
"""ESP32 串口帧协议：组帧 + 切帧（与 firmware/esp32-chassis/src/main.cpp 对齐）。

线格式（与固件 link/link.cpp 逐位对齐）：
    `0xAA [len] [payload...] [crc8]`
    · len   = **len 字节之后到帧尾（含 CRC）的字节数** = payload 长度 + 1；线长 = len + 2；
    · crc8  = CRC-8/ATM（poly=0x07, init=0x00, refin/refout=False, xorout=0x00），
      覆盖 **len 字节 + 整个 payload**（即除 0xAA 与 CRC 自身外的全部字节）；
    · payload[0]=0xFE 为命令/上报帧体；payload[0]=0x01 为 ACK（见文件尾）；
    · 长度上限 MAX_PAYLOAD=64（= 固件 LINK_MAX_PAYLOAD），这里只发短帧；
    · **CRC 不通过的帧不解析**（计数 + 降频日志），绝不当有效帧；且**文本字节一个都不丢**：
      切帧是"逐字节分类"（split_stream_ex），候选形态不对时只丢 1 字节重同步，不整段吞
      —— ESP32 日志是 UTF-8，中文续字节会落在 0xAA（个=E4 B8 AA / 验=E9 AA 8C），
      整段吞会连带吃掉后面的文本行、ACK 与 ARRIVED（2026-10-28 实机回归）。
      为什么（2026-10-28 实测）：/status 读到过 (2250,43533)、(2250,11144702)、
      heading −4.5/156.2 这类垃圾值，而 ESP 侧日志里的标定值一直是 (2250,2250,180)
      —— 0x05 状态帧在串口上被错位/丢字节，旧协议没有任何校验，错帧被当成有效数据。

上报帧（线上 16 字节定长 = AA 0E FE <cmd> + 11B + crc8；payload 13 字节）：
  0x05 状态帧  [x_i32][y_i32][yaw_i16 0.01°][flags]  flags bit0=moving bit1=calibrated
                                                      bit2=radar_pose_ok（舵机确定位，雷达外参成立）
  0x09 到位事件[reason][x_i32][y_i32][yaw_i16]       reason 0=平移/连续腿 1=转向 2=无法执行（几何退化/传感器无数据）
  0x0A BOOT    [reason][seq_i32]
  0x0B 陀螺标度[scale_i16 ×10000]  单值（改完/BOOT 时上报真值；定长 16B 帧，其余字节 0）
  0x2C 障碍物  [idx][x_i16][y_i16][w_cm][h_cm][n][dist_u16][flags]  每条一帧，
        场地系 mm（外参/聚类都在 ESP32，见 firmware/esp32-chassis/src/radar_obst.cpp）；
        flags bit0=本批最后一帧 bit1=多圈确认
  0x2D 雷达统计[rx_i16][ry_i16][blind_u8 ×10mm][pts_u16][rej_u16][ncls][flags]
        每次更新一帧：雷达场地位置 + 自身回波扇区剔除距离上限 + 本圈点数/剔除数/簇数；
        保留数由 pts-rej 推导（固件里恒等）；flags bit0=已标定 bit1=本批结束
命令帧（`0xAA [len] <payload> [crc8]`，payload 首字节 0xFE）：逐条命令的字段布局见各
pack_* 的 docstring。**站间运动只有 0x1B FALLBACK_GOTO_STATION 一条通路**（保底固定走廊
路网：轴对齐 MOVE_TO + 到站 TURN_TO）。
ACK（5 字节，独立于定长帧）：0xAA 0x03 0x01 [status] [crc8]  status 1=执行 0=拒绝
"""

import struct

HEAD = 0xAA
STREAM = 0xFE
RAD2DEG = 57.29577951308232   # 原始观测（mrad）→ 度的唯一换算系数

# ── 帧完整性（与固件 link/link.h 同批维护；参数改一处必须两处同改）──────
# 帧：0xAA [len] [payload] [crc8]，len = payload + CRC = payload + 1，线长 = len + 2。
CRC_LEN = 1
FRAME_MIN_LEN = 2                        # len 字段最小值（1B payload + CRC）
MAX_PAYLOAD = 64                         # = 固件 LINK_MAX_PAYLOAD
MAX_FRAME_LEN = MAX_PAYLOAD + CRC_LEN    # len 字段上限（payload 上限 + CRC）
REPORT_PAYLOAD = 13                      # 上报帧 payload 定长：FE + cmd + 11B
REPORT_LEN_BYTE = REPORT_PAYLOAD + CRC_LEN   # 上报帧 len 字段值 = 14
REPORT_LEN = 2 + REPORT_LEN_BYTE         # 上报帧线上字节数 = 16
ACK_PAYLOAD = 2                          # ACK payload = {0x01, status}
ACK_LEN_BYTE = ACK_PAYLOAD + CRC_LEN     # ACK len 字段值 = 3
ACK_LEN = 2 + ACK_LEN_BYTE               # ACK 线上字节数 = 5
CRC8_POLY = 0x07
CRC8_INIT = 0x00


def crc8(data):
    """CRC-8/ATM：poly=0x07, init=0x00, refin/refout=False, xorout=0x00。

    与固件 src/link/crc8.h 的 link_crc8_* 逐位一致（主机回归
    tests/host/test_proto_cross.py 用真实固件帧交叉核对）。
    """
    crc = CRC8_INIT
    for b in bytes(data):
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ CRC8_POLY) & 0xFF if (crc & 0x80) else ((crc << 1) & 0xFF)
    return crc


def frame_crc8(length, payload):
    """帧 CRC：覆盖「len 字节 + payload」（成帧与校验共用这一处，不许各写一遍）。"""
    return crc8(bytes((length,)) + bytes(payload))

RPT_ACK = 0x01
RPT_STATUS = 0x05
RPT_ARRIVED = 0x09
RPT_BOOT = 0x0A
RPT_GYRO_SCALE = 0x0B
RPT_OBST = 0x2C        # 障碍物（场地系），每条一帧
RPT_RADAR = 0x2D       # 雷达统计（雷达位姿 + 点云/剔除/簇计数），每次更新一帧
RPT_ARM_SCAN = 0x39    # 连续扫描状态（发现原语）：state/reason/psi/步数/确认环数/待取观测数/耗时

CMD_MOVE = 0x01
CMD_STOP = 0x02
CMD_ENABLE = 0x03
CMD_TURN = 0x04
CMD_CALIBRATE = 0x06
CMD_MOVE_TO = 0x07
CMD_TURN_TO = 0x08
CMD_FALLBACK_GOTO_STATION = 0x1B  # 去站点（唯一站间运动通路）：固定走廊路网 → MOVE_TO/TURN_TO
CMD_STATION_ALIGN = 0x16 # 站点精定位闭环：[op] 0=启动 1=调参[param][f32] 2=中止（结果 0x3B）
CMD_STATION_HEADING = 0x17 # 站点三环线航向订正：[target_heading_cdeg_i16]；一次，完成回 ARRIVED
CMD_STATION_TURNMEAS = 0x18  # 转向误差标定：[op] 0=建参考点集 1=量测（只量测不动车；结果 0x3E）
CMD_IMU_GYRO_CALIB = 0x11
CMD_SET_GYRO_SCALE = 0x12
CMD_SET_RADAR_DUTY = 0x13
CMD_SERVO_SET = 0x21
CMD_SERVO_US = 0x2A    # 脉宽直控（舵机量程标定；绕过脉宽↔角度映射）
CMD_ARM_LIMITS = 0x2B  # 台架实测：软限位全旁路 [state] 1=旁路 0=恢复（RAM，复位恢复）
CMD_ARM_CALIBRATE = 0x25  # 唯一校准入口：升降回零→转臂舵机0→伸缩回零→双轴编码器归零
CMD_ARM_MOVE_MM = 0x26    # 臂唯一运动入口：上升/降低/伸长/收回 N mm（底层换算+软限位）
CMD_ARM_POS = 0x27        # 只读回读：位移 mm×100 + 编码器计数 + 状态位
CMD_ARM_CAM_CTL = 0x2F    # 臂端相机链路控制：sub=0 设置抓帧模式（A5 按需接入）
CMD_ARM_VISUAL_CENTER = 0x2E  # 视觉伺服对中：sub=0 启动 1 中止 2 读状态 3 带目标角启动
CMD_ARM_SCAN = 0x38           # 连续扫描（发现器）：0 启动 1 中止 2 读状态（答 0x39）
CMD_ARM_RELEASE = 0x37    # 维护态失能/恢复：[state] 1=ZDT广播松轴+舵机脉宽0 0=恢复
CMD_MANIP_ACTION = 0x20   # 取放原子动作 [action][param]（时序/安全网全在固件内闭环）
CMD_TRAY_SET = 0x23       # 物料盘到槽位：[slot] 1..3
CMD_MAST_SET = 0x24       # 雷达收放：[up|down] 0=放 1=收
CMD_CHAIN_MAP = 0x3A      # 链式取放的环→槽映射 [环1槽][环2槽][环3槽]
CMD_RAW_PALETTE = 0x3F    # 原料本批三色 palette [c1][c2][c3]（任务码颜色ID）
CMD_DISPLAY_STATE = 0x41  # 任务码显示装置整屏状态 [flags][area][state_a][state_b][任务码 ascii]
CMD_ARM_MOVE_MM_POS = 0x3C    # 位置模式到臂系绝对 mm；桥内链式 LIFT 步走此命令

RPT_ARM_POS = 0x28     # 上行：0xFE 0x28 [axis][flags][pos_mm_x100_i32][pos_counts_i32][rsv]
RPT_ACTION_RESULT = 0x29  # 上行：0xFE 0x29 [action][result]（原子动作完成/失败事件）
RPT_ARM_VIS = 0x31     # 上行：视觉伺服对中状态（0x2E sub=2 的应答，13 字节）
RPT_ARM_CALIB = 0x30   # 上行：0xFE 0x30 [flags][lift_reason][ext_reason][lift_pos_i32][ext_pos_i32]
RPT_STATION_ALIGN = 0x3B  # 站点精定位闭环结果：[code][iters][du][dv][df0_0p1mm][dr0_0p1mm]
RPT_ATTITUDE = 0x3D    # 姿态原始观测：yaw_imu_mrad_i32 / yaw_enc_mrad_i32 / rate_cdps_i16 / flags
CMD_CHASSIS_MOTOR_PID = 0x42   # 下行：ZDT 驱动内部速度环 PID（op=1 读四轮；写待实现）
RPT_MOTOR_PID = 0x45  # 四轮 ZDT 内部 PID（sub=0: idx+kp+ki；sub=1: idx+kd）
RPT_SHAKE = 0x44       # 晃动统计（IMU 加速度口径）：ah_rms_mg / ah_p2p_mg / az_rms_mg / ah_mean_mg / n / flags
RPT_TURNMEAS = 0x3E    # 三环点集误差（0x18 op=1）：dpsi_cdeg / dx_dmm / dy_dmm / rmse_dmm / flags

ARRIVED_REASON = {0: "平移到位", 1: "转向到位", 2: "无法执行（几何退化/传感器无数据）"}

# 0x3B 站点精定位结果码（与固件 chassis/Chassis.cpp 的 Chassis_AlignRing 同批维护）
# 只有两种结局：进带 / 未完成（无视觉、超时、被 STOP）。没有迭代/进度/配额判据。
STATION_ALIGN_CODE = {
    0: "已进精度带（剩余修正 ≤ tol）",
    1: "未完成（无视觉 / 动作超时 / 被 STOP；残余已在帧里）",
}


# 切帧器认的上报帧登记表（payload[1] = cmd）。⚠ 新增上报类型必须同时登记在这里
# 和 parse_report()：切帧器靠它判"这是不是上报帧"，漏登记的帧会被当非上报帧丢弃
# （症状：命令 ACK 正常，但 snapshot 里对应字段永远是 None）。
REPORT_CMDS = (RPT_STATUS, RPT_ARRIVED, RPT_BOOT, RPT_GYRO_SCALE,
               RPT_OBST, RPT_RADAR, RPT_ARM_POS, RPT_ARM_CALIB, RPT_ARM_VIS,
               RPT_ACTION_RESULT, RPT_ARM_SCAN, RPT_STATION_ALIGN,
               RPT_ATTITUDE, RPT_TURNMEAS, RPT_SHAKE, RPT_MOTOR_PID)

# 链路计数（帧完整性/字节归类）：只统计，不参与任何决策。
# bridge 每轮读差值做降频日志；/status.serial.integrity 读同一份（排障不用猜）。
LINK_STATS = {
    "rx_text_bytes": 0,  # 判为文字日志的字节数（= 送进 rawlog 的字节）
    "rx_frames": 0,      # CRC 通过且已登记的上报帧
    "ack_frames": 0,     # CRC 通过的 ACK 帧
    "crc_err": 0,        # CRC 不过且**形态就是帧** ⇒ 该帧不解析（真帧被写坏）
    "resync": 0,         # 形态不像帧的候选（文本里的偶发 0xAA）⇒ 只丢 1 字节重同步
    "bad_len": 0,        # len 字段非法（<2 或 >MAX_FRAME_LEN）⇒ 单字节重同步
    "non_report": 0,     # CRC 通过但结构不认识（丢弃）
    "unknown_report": 0, # 已登记 cmd 但长度不是定长上报帧（丢弃）
    "ack_crc_err": 0,    # extract_ack 单用时的 ACK-CRC 失败计数
}


def link_stats():
    """链路计数快照（dict 副本）。"""
    return dict(LINK_STATS)


def reset_link_stats():
    for _k in LINK_STATS:
        LINK_STATS[_k] = 0


def wrap(payload):
    """加帧头 + 长度字节 + CRC-8。

    **桥侧唯一的成帧出口**：bridge.send() 只用本函数把 payload 变线帧，
    所有 pack_* 只产出 payload ⇒ 没有任何路径能绕过 CRC（主机回归有断言）。
    len 字段 = payload 长度 + CRC(1)。
    """
    body = bytes(payload)
    if not body:
        raise ValueError("帧体不能为空（0xAA len 之后至少要有 1 字节 payload）")
    length = len(body) + CRC_LEN
    if length > MAX_FRAME_LEN:
        raise ValueError("payload %d 字节超出上限（len 上限 %d = payload %d + CRC）"
                         % (len(body), MAX_FRAME_LEN, MAX_PAYLOAD))
    return bytes([HEAD, length]) + body + bytes((frame_crc8(length, body),))


def pack_calibrate(x, y, heading_c=None):
    """0x06 CALIBRATE：标定当前位置，不触发移动。

    两种形态语义完全不同（固件 chassis/Map.cpp，别混）：

    带 heading_c（3 参数，主用）→ Map_CalibrateHeading()：
      位置锚点 + 航向基准 = "车此刻朝向 = heading"，里程计基准同步重置。
      即"把车此刻的朝向定义为 heading 对应的场地方向"——航向零点就地重定义。

    不带 heading_c（2 参数）→ Map_Calibrate()：
      只锚位置 + 重置里程计基准，【不改航向基准】。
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


def pack_move(dx_mm, dy_mm, speed_mm_s):
    """0x01 MOVE：车体系相对平移 [dx_i32][dy_i32][speed_u16]，mm。

    相对量由固件按**当前 Map 航向**分解成场地系位移后执行；与 0x07 MOVE_TO
    （场地系绝对点位）是两条独立通路。完成回 0x09 ARRIVED(reason=0)，
    几何退化/IMU 停更回 reason=2。
    """
    dx, dy, speed = int(dx_mm), int(dy_mm), int(speed_mm_s)
    if not (-2147483648 <= dx <= 2147483647 and -2147483648 <= dy <= 2147483647):
        raise ValueError("dx/dy 超出 i32 可表示范围（车体系 mm）")
    if not 0 <= speed <= 65535:
        raise ValueError("speed 超出 u16 可表示范围（0~65535 mm/s）")
    return struct.pack(">BBiiH", STREAM, CMD_MOVE, dx, dy, speed)


def pack_enable(on=True):
    """0x03 ENABLE：四轮使能 [1]。

    固件只受理 [1]（使能即进入运行态并重采一次软件零偏）；失能不是命令语义，
    要松轴走 0x37 ARM_RELEASE，要停车走 0x02 STOP。
    """
    if not on:
        raise ValueError("0x03 ENABLE 只有使能形态（固件只受理 d[2]==1）")
    return struct.pack(">BBB", STREAM, CMD_ENABLE, 1)


def pack_turn(delta_deg):
    """0x04 TURN：相对转角（整度，i32）——在固件航向目标上累加，不取实测。

    与 0x08 TURN_TO（场地系绝对航向 0.01°）不同。完成回 0x09 ARRIVED(reason=1)。
    """
    return struct.pack(">BBi", STREAM, CMD_TURN, int(delta_deg))


# 站点 ID 表：固件 route_station_id_t 站点表同批维护（唯一来源是固件）。
# 站点位的"到站航向"= 站点表给定的名义航向（启停区1/2 朝西 180、二维码朝南 90、原料区朝西 180、
# 粗加工朝东 0、暂存朝南 90）；0x1B 到站 = 轴对齐 MOVE_TO 走固定走廊路网 + 到站 TURN_TO。
GOTO_STATIONS = {
    0: "启停区1",
    1: "启停区2",
    2: "二维码",
    3: "原料区",
    4: "粗加工",
    5: "暂存区",
}


def pack_fallback_goto_station(station_id, speed_mm_s=0, flags=0):
    """0x1B FALLBACK_GOTO_STATION：去站点，只发站点 ID（**唯一站间运动通路**）。

    固件侧：固定走廊路网（站点表给定的轴对齐连线）→ 相邻节点间轴对齐 MOVE_TO +
    到站 TURN_TO；不做选路、不建通道、不碰雷达点、不做可行性分级。
    完成 ARRIVED(0)，真实失败 ARRIVED(2)（桥按失败中止）。
    """
    sid = int(station_id)
    if sid not in GOTO_STATIONS:
        raise ValueError("station_id 需为 %s 之一，得到 %r"
                         % (sorted(GOTO_STATIONS), station_id))
    speed = int(speed_mm_s)
    if not 0 <= speed <= 65535:
        raise ValueError("FALLBACK_GOTO_STATION speed 超出 u16 可表示范围")
    body = struct.pack(">BBBH", STREAM, CMD_FALLBACK_GOTO_STATION, sid, speed)
    # 可选 flags（payload 5→6 字节，固件同时接受两种长度）：
    #   bit0 = 本站在站环位姿**只认物料框**（暂存区第二批/码垛批次：环已被上一批物料压住，
    #          环类检出框在这个场景只有副作用；用户 2026-11-06 裁决）。
    f = int(flags) & 0xFF
    if f:
        body += struct.pack(">B", f)
    return body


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


def pack_gyro_scale(scale):
    """0x12 SET_GYRO_SCALE：运行时改陀螺标度（单值，调试台/页面微调用）。

    标度 = 物理转角 / 陀螺积分角，固件内部统一取一个系数（不做方向相关标度：
    逐样本非对称标度会把振动整流成航向漂）。只写 RAM：ESP32 复位即回到编译期宏值，
    因此改完必须看 0x0B 回读（桥 /status.gyro_scale 是固件报回来的真值，不是本地缓存）。
    """
    q = int(round(float(scale) * 10000))
    if not -32768 <= q <= 32767:
        raise ValueError("scale 超出 i16（×10000）可表示范围")
    return struct.pack(">BBh", STREAM, CMD_SET_GYRO_SCALE, q)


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


def pack_arm_pos(axis):
    """0x27 ARM_POS：请求单轴位置/状态遥测（应答 0x28）。

    ⚠ 轴号合法性由固件判定（越界回 ACK=0），桥不做领域校验。
    """
    axis = int(axis)
    if not 0 <= axis <= 255:
        raise ValueError("axis 超出 1 字节（0~255）")
    return struct.pack(">BBB", STREAM, CMD_ARM_POS, axis)



def pack_arm_limits(state):
    # 0x2B ARM_LIMITS：台架实测软限位全旁路开关（RAM 标志，ESP32 复位即恢复默认）。
    # state=1 旁路 升降/伸缩行程软限位 + 转臂软件上限 + 时序护栏 + 几何安全地图；
    # state=0 全部恢复。真实故障前置（未校准/维护态/离线/故障/停止未确认）不旁路。
    state = int(state)
    if state not in (0, 1):
        raise ValueError("state 只能是 0 或 1")
    return struct.pack(">BBB", STREAM, CMD_ARM_LIMITS, state)


def pack_arm_cam_ctl(sub, arg):
    """0x2F ARM_CAM_CTL [sub][arg]：sub=0 设置臂端相机抓帧模式。

    arg：0=STANDBY（默认，不取帧不检测不上行）/ 1=PERIODIC / 2=ON_DEMAND，
    语义见 docs/机械臂模块设计.md §7.8 与公理 A5。统计回读在固件的 1Hz 日志行。
    """
    sub, arg = int(sub), int(arg)
    if not 0 <= sub <= 255 or not 0 <= arg <= 255:
        raise ValueError("sub/arg 超出 1 字节")
    if sub == 0 and arg not in (0, 1, 2):
        raise ValueError("抓帧模式只能是 0/1/2")
    return struct.pack(">BBBB", STREAM, CMD_ARM_CAM_CTL, sub, arg)


def pack_arm_release(state):
    """0x37 ARM_RELEASE [state]：维护态失能/恢复（人工摆位）。

    state=1：ZDT 广播失能（#5/#6 与四轮一起松轴）+ 四路舵机脉宽归 0 ⇒ 人手可自由搬动；
    state=0：四轮重新使能 + 舵机回到失能前目标角（臂两轴仍须 0x25 校准才可信）。
    失能期间 0x21/0x25/0x26 一律被固件拒绝（命令锁，避免命令被接受但人按着机构的假象）。
    """
    state = int(state)
    if state not in (0, 1):
        raise ValueError("state 只能是 0（恢复）/1（失能）")
    return struct.pack(">BBB", STREAM, CMD_ARM_RELEASE, state)


def pack_arm_visual_center(sub, psi_target_cdeg=None, d_counts=None):
    """0x2E ARM_VISUAL_CENTER [sub]：视觉伺服对中（抓取前置动作）。

    sub：0=启动（非阻塞，用固件宏里的示教目标角）1=中止 2=读状态（应答 0x31 RPT_ARM_VIS）
         3=带参启动：payload 追加目标转臂命令角（0.01°），见 docs/机械臂连续扫描设计.md
           （扫描只负责“发现”，发现后按当前臂角把对中叫起来精定位——没有这个参数，
            固件每次都先拉回示教角，会抓错环）。
         4=带参启动 + 指定伸出距离：payload 追加目标转臂命令角（0.01°）与 d_counts（i32），
           让对中在环被看见的那个半径上就地起来（只带角会把 d 拉回示教值，环可能不在视野）。
    语义/状态机/判据全文 docs/机械臂视觉伺服对中设计.md；
    控制律与增益全部在固件里（B01 实测），桥只做转发，不参与任何计算。
    """
    sub = int(sub)
    if sub == 3:
        if psi_target_cdeg is None:
            raise ValueError("sub=3 需要 psi_target_cdeg（目标转臂命令角，0.01°）")
        return struct.pack(">BBBh", STREAM, CMD_ARM_VISUAL_CENTER, 3, int(psi_target_cdeg))
    if sub == 4:
        # 带半径启动：psi_target_cdeg_i16 + d_counts_i32。扫描“发现→交接分别对中”用它：
        # 环是在某个伸出距离上被看见的，对中必须在同半径就地起来（只带角会把 d 拉回示教值，
        # 环可能不在视野）。d_counts <= 0 ⇒ 保持当前 d。
        if psi_target_cdeg is None:
            raise ValueError("sub=4 需要 psi_target_cdeg（目标转臂命令角，0.01°）")
        return struct.pack(">BBBhi", STREAM, CMD_ARM_VISUAL_CENTER, 4,
                           int(psi_target_cdeg), int(d_counts or 0))
    if sub not in (0, 1, 2):
        raise ValueError("sub 只能是 0/1/2/3/4")
    return struct.pack(">BBB", STREAM, CMD_ARM_VISUAL_CENTER, sub)


def pack_arm_scan(sub, psi_lo_cdeg=None, psi_hi_cdeg=None, step_ddeg=None, direction=None):
    """0x38 ARM_SCAN：连续扫描（发现器，只做“发现”，不做任何 u/v 收敛）。

    sub=0 启动：payload 追加 [psi_lo 0.01°][psi_hi 0.01°][step 0.1°][dir i8][rsv]。
      区间必须由调用方按**已实测安全区间**给出；区间外固件不转。
      dir=+1 递增 / -1 递减；扫描方向必须单调（实测回程会把同一环重复计数）。
    sub=1 中止（停臂 + 相机回 STANDBY）；sub=2 读状态 ⇒ 应答 0x39。
    设计全文 docs/机械臂连续扫描设计.md。
    """
    sub = int(sub)
    if sub == 0:
        if None in (psi_lo_cdeg, psi_hi_cdeg, step_ddeg, direction):
            raise ValueError("sub=0 需要 psi_lo_cdeg/psi_hi_cdeg/step_ddeg/direction")
        # 固件要求 payload 恰 11 字节：FE/CMD/sub/lo i16/hi i16/step u16/dir i8/rsv，
        # 与 main.cpp case 0x38 的 len==11 及 d[3..10] 逐字节对齐。
        # 固件要求 payload 恰 11 字节（main.cpp case 0x38 的 len==11）:
        #   FE | CMD | sub | lo_i16 | hi_i16 | step_u16 | dir_i8 | rsv
        return struct.pack(">BBBhhHbB", STREAM, CMD_ARM_SCAN, 0,
                           int(psi_lo_cdeg), int(psi_hi_cdeg),
                           int(step_ddeg), int(direction), 0)

    if sub not in (1, 2):
        raise ValueError("sub 只能是 0/1/2")
    return struct.pack(">BBB", STREAM, CMD_ARM_SCAN, sub)


def pack_motor_pid(op, addr=0, kp=0, ki=0, kd=0):
    """0x42 CHASSIS_MOTOR_PID [op]：ZDT 驱动内部速度环 PID（op=1 读四轮）。"""
    if int(op) == 0:
        # op=0 四轮统一写并落盘（驱动器自存）
        return struct.pack(">BBBIII", STREAM, CMD_CHASSIS_MOTOR_PID, 0,
                           int(kp) & 0xFFFFFFFF, int(ki) & 0xFFFFFFFF, int(kd) & 0xFFFFFFFF)
    if int(op) == 2:
        # op=2 写单轮：[addr][kp u32][ki u32][kd u32]（大端，原样下发，不改标度）
        return struct.pack(">BBBBIII", STREAM, CMD_CHASSIS_MOTOR_PID, 2,
                           int(addr) & 0xFF, int(kp) & 0xFFFFFFFF,
                           int(ki) & 0xFFFFFFFF, int(kd) & 0xFFFFFFFF)
    return struct.pack(">BBB", STREAM, CMD_CHASSIS_MOTOR_PID, int(op) & 0xFF)


def pack_arm_move_mm(dir_id, mm):
    """0x26 ARM_MOVE_MM [dir][mm_u16]：臂唯一运动入口（0=上升 1=降低 2=伸长 3=收回）。"""
    dir_id = int(dir_id)
    mm = int(mm)
    if not 0 <= dir_id <= 3:
        raise ValueError("dir 需 0..3（上升/降低/伸长/收回）")
    if not 0 <= mm <= 65535:
        raise ValueError("mm 需 0..65535")
    return struct.pack(">BBBH", STREAM, CMD_ARM_MOVE_MM, dir_id, mm)


def pack_arm_move_mm_pos(axis, mm, rpm):
    """0x3C ARM_MOVE_MM_POS [axis][mm_x10_u16][rpm_u16]：位置模式到臂系绝对 mm。

    准入判据与 0x26 arm_move_mm 完全相同，差别只在逼近方式：本层每拍重算梯形速度
    vs 电机内部梯形规划器。只受理绝对位置——相对量会让两种模式各读一次实测位置当
    基准，基准抖动就混进对比。
    axis 0=升降 1=伸缩；mm 单位 0.1mm（u16）。
    """
    axis = int(axis)
    if axis not in (0, 1):
        raise ValueError("axis 需 0/1（0=升降 1=伸缩）")
    mm_x10 = int(round(float(mm) * 10.0))
    if not 0 <= mm_x10 <= 65535:
        raise ValueError("mm 需在 0..6553.5")
    rpm = int(rpm)
    if not 0 <= rpm <= 65535:
        raise ValueError("rpm 需 0..65535")
    return struct.pack(">BBBHH", STREAM, CMD_ARM_MOVE_MM_POS, axis, mm_x10, rpm)


def pack_station_align(op, param_id=None, value=None):
    """0x16 STATION_ALIGN：站点精定位闭环（视觉环心 → 底盘位移）。

    帧布局与固件 payload 口径对齐（固件判的是 payload 长度，CRC 由成帧层加）：
      op=0/2：FE 16 op ⇒ payload 3 字节（len 字段 4）
      op=1  ：FE 16 01 param f32(4B) ⇒ payload 8 字节（len 字段 9；参数只存 RAM，复位回固件默认）
    参数 id / 结果码语义见固件 chassis/Chassis.h 与 chassis/Chassis_Config.h：
      0..3 = J0..J3（车体系 px/mm）、4 = tol_mm、5 = speed_mm_s（只有这六个）
    """
    op = int(op)
    if op not in (0, 1, 2):
        raise ValueError("op 需 0(启动)/1(调参)/2(中止)")
    if op == 1:
        if param_id is None or value is None:
            raise ValueError("op=1 需要 param_id 与 value")
        param_id = int(param_id)
        if not 0 <= param_id <= 255:
            raise ValueError("param_id 需 0..255")
        return struct.pack(">BBBBf", STREAM, CMD_STATION_ALIGN, op, param_id, float(value))
    return struct.pack(">BBB", STREAM, CMD_STATION_ALIGN, op)


def pack_station_heading(target_heading_cdeg, ref_psi_cdeg=None):
    """0x17 STATION_HEADING：站点三环线航向订正（一次，不迭代）。

    前置：0x20 MANIP_ACTION(8) 三环批量定位已完成（三环已验证位姿在固件环表里）。
    固件流程：读三环臂系坐标 → 线角/环心距/共线残差校验 → KF heading 量测 →
    用测得的真实航向重写 odom 航向基准 → TURN_TO(target) 物理转正。
    完成回 0x09 ARRIVED(reason=1)；环不足/量测不合格/线退化/被 STOP 回 reason=2。
    """
    if ref_psi_cdeg is None:
        return struct.pack(">BBh", STREAM, CMD_STATION_HEADING, int(target_heading_cdeg))
    # payload 6 字节：顺便把参考线角标定为 ref_psi_cdeg（车按站点摆正时测得的 psi，见固件 0x17）
    return struct.pack(">BBhh", STREAM, CMD_STATION_HEADING,
                       int(target_heading_cdeg), int(ref_psi_cdeg))


def pack_station_turnmeas(op):
    """0x18 STATION_TURNMEAS：转向误差标定。

    op=0 建参考点集（连同 IMU/轮速/地图航向快照，一次实验只做一次）；
    op=1 量测相对参考的刚体变换 → 0x3E（=> snapshot["turnmeas"] / turn_history）。
    **只量测不动车、不改位姿**；前置 = 0x20 MANIP_ACTION(8) 三环定位已完成。
    实验期不得发 0x06：重播种会重置 KF 与轮速航向累加器。
    """
    op = int(op)
    if op not in (0, 1):
        raise ValueError("op 只能是 0(建参考) 或 1(量测)")
    return struct.pack(">BBB", STREAM, CMD_STATION_TURNMEAS, op)


def pack_manip_action(action, param=0):
    """0x20 MANIP_ACTION [action][param]：取放原子动作。

    动作语义与参数、以及整条时序/安全网都在固件本地闭环（设计 §二/§四），
    桥只做结构性校验、不参与任何一步计算。结果由固件 0x29 事件上报
    （=> snapshot["action_result"]），不是同步 ACK。
    """
    action = int(action)
    param = int(param)
    if not 1 <= action <= 255:
        raise ValueError("action 需 >=1（见固件 manip_action_t）")
    if not 0 <= param <= 255:
        raise ValueError("param 需 0..255")
    return struct.pack(">BBBB", STREAM, CMD_MANIP_ACTION, action, param)


def pack_tray_set(slot):
    """0x23 TRAY_SET [slot]：物料盘转到槽位 1..3（取料前置）。"""
    slot = int(slot)
    if slot not in (1, 2, 3):
        raise ValueError("slot 只能是 1/2/3")
    return struct.pack(">BBB", STREAM, CMD_TRAY_SET, slot)


def pack_mast_set(up):
    """0x24 MAST_SET [up|down]：雷达收放 0=放（工作位）1=收（收藏位）。"""
    return struct.pack(">BBB", STREAM, CMD_MAST_SET, 1 if up else 0)


def pack_raw_palette(colors):
    """0x3F ARM_RAW_PALETTE：本批三件原料的任务码颜色（1..6，互不相同）。"""
    if not isinstance(colors, (list, tuple)) or len(colors) != 3:
        raise ValueError("colors 必须是三个颜色 ID")
    if any(type(c) is not int or c not in (1, 2, 3, 4, 5, 6) for c in colors) \
            or len(set(colors)) != 3:
        raise ValueError("本批三个颜色必须是 1..6 中互不相同的三个值")
    return bytes((STREAM, CMD_RAW_PALETTE, *colors))


def pack_chain_map(ring_for_slot, ring_order=None):
    """0x3A CHAIN_MAP：环→槽映射（3B，兼容）或映射+任务环序（6B）。

    ring_for_slot[i] = **环 i+1** 使用的物料槽；ring_order = 本轮放料/回取的
    环序（任务码 B/D 或第二批同色反推序）。两项必须同为 1..3 排列。
    全流程必须发 6B 原子包；3B 只保留给旧调试脚本。
    """
    if not isinstance(ring_for_slot, (list, tuple)) or len(ring_for_slot) != 3:
        raise ValueError("ring_for_slot 必须是三个槽号的数组（按环1/环2/环3 排列）")
    if any(type(v) is not int or v not in (1, 2, 3) for v in ring_for_slot) \
            or set(ring_for_slot) != {1, 2, 3}:
        raise ValueError("环1/2/3 对应的槽号必须是 1/2/3 的排列")
    if ring_order is None:
        return bytes((STREAM, CMD_CHAIN_MAP, *ring_for_slot))
    if not isinstance(ring_order, (list, tuple)) or len(ring_order) != 3:
        raise ValueError("ring_order 必须是三个环号的数组")
    if any(type(v) is not int or v not in (1, 2, 3) for v in ring_order) \
            or set(ring_order) != {1, 2, 3}:
        raise ValueError("任务环序必须是 1/2/3 的排列")
    return bytes((STREAM, CMD_CHAIN_MAP, *(list(ring_for_slot) + list(ring_order))))


# 显示装置完成情况码（与固件 devices/tjc_hmi 同批维护）
DISPLAY_STATE = {"WAIT": 0, "RUN": 1, "DONE": 2}
DISPLAY_AREA_UNSET = 0xFF


def pack_display_state(task_code=None, area=DISPLAY_AREA_UNSET, state_a=0, state_b=0):
    """0x41 DISPLAY_STATE：任务码显示装置的一屏状态。

    固件只渲染、不做判断——"谁在第几步、哪批做完"全部由桥决定（任务链唯一来源
    是 planner/ routine）。task_code=None 表示本次不下发任务码（屏保留原值）；
    area 是 GOTO_STATIONS 的站号（当前所在/要前往的区域），0xFF 表示不改。
    """
    if type(state_a) is not int or state_a not in (0, 1, 2):
        raise ValueError("state_a 必须是 0=WAIT 1=RUN 2=DONE，得到 %r" % (state_a,))
    if type(state_b) is not int or state_b not in (0, 1, 2):
        raise ValueError("state_b 必须是 0=WAIT 1=RUN 2=DONE，得到 %r" % (state_b,))
    if area != DISPLAY_AREA_UNSET and area not in GOTO_STATIONS:
        raise ValueError("area 必须是站号 %s 或 0xFF，得到 %r"
                         % (sorted(GOTO_STATIONS), area))
    flags = 0
    text = b""
    if task_code is not None:
        text = str(task_code).strip().encode("ascii", "ignore")
        if not text or len(text) > 15:
            raise ValueError("任务码需 1..15 字符（命题格式 A+B+C+D），得到 %r" % (task_code,))
        if any(not (48 <= c <= 57 or c == 43) for c in text):  # 只允许数字与 '+'
            raise ValueError("任务码只允许数字与 '+'：%r" % (task_code,))
        flags |= 0x01
    return bytes((STREAM, CMD_DISPLAY_STATE, flags, area, state_a, state_b)) + text


def pack_arm_calibrate():
    """0x25 ARM_CALIBRATE：完整校准（升降回零→转臂舵机回0→伸缩回零→双轴编码器归零）。

    无参数：判据/阈值/行程硬上限全在固件 config/manip.h，由 arm 模块内部取用。
    ⚠ 固件侧同步阻塞（最长 ~90s），桥侧超时必须给足（params.ARM_CALIB_TIMEOUT_S）。
    """
    return struct.pack(">BB", STREAM, CMD_ARM_CALIBRATE)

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
    """提取第一个 **CRC 通过** 的 ACK 帧，返回 (status|None, 剩余缓冲)。

    ACK 线格式：`0xAA 0x03 0x01 [status] [crc8]`。
    CRC 不对的候选不算 ACK：错帧绝不能冒充"命令已执行"。半帧（字节不够）原样留着。

    ⚠ 这是**离线工具用的独立提取器**（只删这 5 字节）。桥主链路不用它：reader 必须
    用 split_stream_ex 单趟分类 —— 否则"先到处找 AA 03 01 再删 5 字节"会在撞上帧内
    字节时把上报帧切坏，且 ACK 与上报帧的切割会互相踩（2026-10-28 实机回归）。
    """
    tag = bytes([HEAD, ACK_LEN_BYTE, RPT_ACK])
    i = 0
    while True:
        i = buf.find(tag, i)
        if i < 0:
            return None, buf
        if i + ACK_LEN > len(buf):
            return None, buf
        payload = buf[i + 2:i + 2 + ACK_PAYLOAD]
        if frame_crc8(buf[i + 1], payload) != buf[i + ACK_LEN - 1]:
            LINK_STATS["ack_crc_err"] += 1
            i += 1
            continue
        return buf[i + 3], buf[:i] + buf[i + ACK_LEN:]


def _looks_like_frame(length, payload):
    """错帧的"形态判定"：决定 CRC 不过的候选是整段丢弃、还是当文本。

    背景：ESP32 日志是 UTF-8 中文，续字节可能落在 0xAA（实测 51/299 条打印字面量
    含 0xAA）⇒ 文本里也会出现"0xAA + 字节"的假候选。两种候选要区别对待：
      · 真帧被写坏：payload 首字节仍几乎必然是 0xFE（上报/命令）或 0x01（ACK）；
        UTF-8 文本里不会出现 0xFE/0x01 这类控制字节 ⇒ 可靠区分；
      · 文本里的假候选：形态对不上 ⇒ 只丢 0xAA、其余字节留给下一轮当文本。
    返回 True = 形态像帧（整段丢弃，字节是二进制，不污染 rawlog 文本）。
    """
    if length == REPORT_LEN_BYTE:                 # 16B 上报帧形态
        return len(payload) >= 2 and payload[0] == STREAM
    if length == ACK_LEN_BYTE:                    # 5B ACK 形态
        return len(payload) >= 1 and payload[0] == RPT_ACK
    return False


def split_stream_ex(buf):
    """单趟解析串口字节流：把每个字节归入「上报帧 / ACK / 文本」三类。

    返回 (frames, acks, junk, rest)：
      frames = CRC 通过且已登记的上报帧（16B）
      acks   = CRC 通过的 ACK 状态字节（按出现顺序）
      junk   = 不属于任何帧的字节 = ESP32 的文字日志（**一个字节都不丢**，交 rawlog）
      rest   = 尾部未完成的候选帧（跨读取残片，下次拼接再判）

    字节处置规则（2026-10-28 实机回归定稿：实机只剩 0x05/0x3D 活着，ACK、ARRIVED、
    rawlog 全断 —— 根因是旧写法把"候选帧"**整段吞掉**）：
      · 0xAA 后 len 非法           ⇒ 0xAA 当文本，前进 1 字节（bad_len++）
      · 0xAA 后 len 合法但 CRC 不过 ⇒ **该帧不解析**（crc_err++），0xAA 当文本，
        前进 1 字节。绝不整段吞：整段吞会把紧随其后的文本行换行符（rawlog 卡死在
        旧行）、ACK（5B）、ARRIVED（0x09）一起吃掉，而 10/50Hz 的 0x05/0x3D 因为
        密度高、总有幸存帧 ⇒ 症状就是"只有状态帧正常"。
      · CRC 通过 + payload[0]=0xFE + cmd 已登记 + len=14 ⇒ 上报帧
      · CRC 通过 + payload[0]=0x01 + len=3              ⇒ ACK（status=payload[1]）
      · CRC 通过但结构不认识                            ⇒ 丢弃 + 计数（字节不进文本）
      · 字节不够一帧                                    ⇒ rest

    为什么 ACK 也在这里判：ACK 与上报帧共用 0xAA 引导。拆成两个函数时 ACK 提取只能
    "在缓冲里到处找 AA 03 01 再删 5 字节"（撞上帧内字节就把上报帧切坏），而先跑的
    ACK 提取失败后，上报帧切割又会把 ACK 当"非上报帧"丢掉。单趟分类后每个字节
    要么属于帧、要么属于文本，不存在"从帧里挖字节"的破坏性操作。
    """
    frames = []
    acks = []
    junk = bytearray()
    n = len(buf)

    def _done(rest_bytes=b""):
        # 计数在每个出口都累加（否则 rest 提前返回的那部分文本字节不会被计入）
        if junk:
            LINK_STATS["rx_text_bytes"] += len(junk)
        return frames, acks, bytes(junk), bytes(rest_bytes)

    pos = 0
    while pos < n:
        i = buf.find(HEAD, pos)
        if i < 0:
            junk += buf[pos:]
            break
        if i > pos:
            junk += buf[pos:i]
            pos = i
        if n - i < 2:
            return _done(buf[i:])    # 只有 0xAA：等后续字节
        length = buf[i + 1]
        if length < FRAME_MIN_LEN or length > MAX_FRAME_LEN:
            # len 非法：可能是真帧头被噪声改写，也可能是文本里的偶发 0xAA
            # （ESP32 日志是 UTF-8，中文续字节会落在 0xAA）。只丢 0xAA 本身。
            LINK_STATS["bad_len"] += 1
            junk += buf[i:i + 1]
            pos = i + 1
            continue
        total = 2 + length
        if n - i < total:
            return _done(buf[i:])    # 半帧：跨读取残片
        payload = buf[i + 2:i + 1 + length]                     # 不含 CRC
        if frame_crc8(length, payload) != buf[i + 1 + length]:
            if _looks_like_frame(length, payload):
                # 形态就是上报帧/ACK ⇒ 几乎必然是"真帧被写坏"：整段丢弃（帧不解析），
                # 字节是二进制，不塞进 rawlog 文本（否则会把下一行日志糊成乱码）。
                LINK_STATS["crc_err"] += 1
                pos = i + total
            else:
                # 形态不像帧（多半是文本里的偶发 0xAA）⇒ 只丢 0xAA 本身，其余字节
                # 下一轮重新判定 ⇒ 文本行/ACK/上报帧一个都不会被吞。
                LINK_STATS["resync"] += 1
                junk += buf[i:i + 1]
                pos = i + 1
            continue
        if len(payload) == ACK_PAYLOAD and payload[0] == RPT_ACK:
            LINK_STATS["ack_frames"] += 1
            acks.append(payload[1])
        elif (len(payload) >= 2 and payload[0] == STREAM
              and payload[1] in REPORT_CMDS and length == REPORT_LEN_BYTE):
            LINK_STATS["rx_frames"] += 1
            frames.append(bytes(buf[i:i + total]))
        elif len(payload) >= 2 and payload[0] == STREAM and payload[1] in REPORT_CMDS:
            LINK_STATS["unknown_report"] += 1    # 已登记 cmd 但不是定长帧
        else:
            LINK_STATS["non_report"] += 1        # 未登记的二进制帧：丢弃
        pos = i + total
    return _done()


def split_reports_ex(buf):
    """兼容包装：只要上报帧的调用方用，返回 (frames, 剩余缓冲, junk)。

    ⚠ **ACK 会被本包装静默丢弃**。桥主链路（bridge._consume）必须用
    split_stream_ex —— 否则 ACK 就丢（2026-10-28 实机回归的形态）。
    """
    frames, _acks, junk, rest = split_stream_ex(buf)
    return frames, rest, junk


def parse_report(frame):
    """解析 16 字节上报帧（AA 0E FE <cmd> + 11B + crc8）→ dict。"""
    cmd = frame[3]
    if cmd == RPT_ARM_CALIB:
        # payload(13) = FE 30 flags lift_reason ext_reason lift_pos_i32 ext_pos_i32
        flags = frame[4]
        return {"kind": "arm_calib", "executed": bool(flags & 1),
                "lift_hit": bool(flags & 2), "rot_ok": bool(flags & 4),
                "ext_hit": bool(flags & 8), "zeroed": bool(flags & 16),
                "lift_reason": frame[5], "ext_reason": frame[6],
                "lift_pos": struct.unpack(">i", frame[7:11])[0],
                "ext_pos": struct.unpack(">i", frame[11:15])[0]}
    if cmd == RPT_ARM_POS:
        # payload(13) = FE 28 axis flags pos_mm_x100_i32 pos_counts_i32 rsv
        axis = frame[4]
        flags = frame[5]
        mm100 = struct.unpack(">i", frame[6:10])[0]
        pos = struct.unpack(">i", frame[10:14])[0]
        return {"kind": "arm_pos", "axis": axis, "flags": flags,
                "present": bool(flags & 1), "busy": bool(flags & 2),
                "failed": bool(flags & 4), "calibrated": bool(flags & 8),
                "pos_mm": mm100 / 100.0, "pos": pos}
    if cmd == RPT_ATTITUDE:
        # payload(13) = FE 3D yaw_imu_mrad_i32 yaw_enc_mrad_i32 rate_cdps_i16 flags
        # 只报原始量：度/rad 换算与标度分析都在上位机，固件不做标定判断。
        yaw_imu_mrad = struct.unpack(">i", frame[4:8])[0]
        yaw_enc_mrad = struct.unpack(">i", frame[8:12])[0]
        rate_cdps = struct.unpack(">h", frame[12:14])[0]
        return {"kind": "attitude",
                "yaw_imu_mrad": yaw_imu_mrad, "yaw_enc_mrad": yaw_enc_mrad,
                "rate_cdps": rate_cdps, "moving": bool(frame[14] & 1),
                # 度：原始量换算的唯一落点（口径单一来源，调用方不再自己换算）
                "yaw_imu_deg": yaw_imu_mrad / 1000.0 * RAD2DEG,
                "yaw_enc_deg": yaw_enc_mrad / 1000.0 * RAD2DEG,
                "rate_dps": rate_cdps / 100.0}
    if cmd == RPT_MOTOR_PID:
        # 每台电机分两帧：sub=0 带 kp/ki，sub=1 带 kd（13B 定长 payload 装不下三个 u32）
        sub = frame[4]
        idx = frame[5]
        if sub == 0:
            return {"kind": "motor_pid", "sub": 0, "idx": idx,
                    "kp": struct.unpack(">I", frame[6:10])[0],
                    "ki": struct.unpack(">I", frame[10:14])[0]}
        return {"kind": "motor_pid", "sub": 1, "idx": idx,
                "kd": struct.unpack(">I", frame[6:10])[0]}
    if cmd == RPT_SHAKE:
        # 只报统计量：mg → g 的换算在这里一次做完（口径单一来源）。
        ah_rms_mg = struct.unpack(">h", frame[4:6])[0]
        ah_p2p_mg = struct.unpack(">h", frame[6:8])[0]
        az_rms_mg = struct.unpack(">h", frame[8:10])[0]
        ah_mean_mg = struct.unpack(">h", frame[10:12])[0]
        return {"kind": "shake",
                "ah_rms_g": ah_rms_mg / 1000.0, "ah_p2p_g": ah_p2p_mg / 1000.0,
                "az_rms_g": az_rms_mg / 1000.0, "ah_mean_g": ah_mean_mg / 1000.0,
                "n": frame[12], "valid": bool(frame[13] & 1)}
    if cmd == RPT_TURNMEAS:
        # payload(13) = FE 3E dpsi_cdeg_i16 dx_dmm_i16 dy_dmm_i16 rmse_dmm_i16 flags
        dpsi_cdeg = struct.unpack(">h", frame[4:6])[0]
        dx_dmm = struct.unpack(">h", frame[6:8])[0]
        dy_dmm = struct.unpack(">h", frame[8:10])[0]
        rmse_dmm = struct.unpack(">h", frame[10:12])[0]
        return {"kind": "turnmeas",
                "dpsi_cdeg": dpsi_cdeg, "dx_dmm": dx_dmm,
                "dy_dmm": dy_dmm, "rmse_dmm": rmse_dmm,
                "valid": bool(frame[12] & 1),
                # 度/mm：原始量换算的唯一落点（见 parse_report 上方注释）
                "dpsi_deg": dpsi_cdeg / 100.0,
                "dx_mm": dx_dmm / 10.0, "dy_mm": dy_dmm / 10.0,
                "rmse_mm": rmse_dmm / 10.0}
    if cmd == RPT_ACTION_RESULT:
        # payload = FE 29 action result [grasp_ok_u16][place_ok_u16]
        # 后 4 字节 = 命题要的"抓取正确次数 / 放置正确次数"（旧帧没有这两个字段，按 0 处理）。
        out = {"kind": "action_result", "action": frame[4], "result": frame[5]}
        if len(frame) >= 8:
            out["grasp_ok"] = struct.unpack(">H", frame[6:8])[0]
            if len(frame) >= 10:
                out["place_ok"] = struct.unpack(">H", frame[8:10])[0]
        return out
    if cmd == RPT_ARM_VIS:
        # payload(13) = FE 31 state reason n_rings iters u_i16 v_i16 w_u16 ring_no
        return {"kind": "arm_vis",
                "state": frame[4], "reason": frame[5],
                "n_rings": frame[6], "iters": frame[7],
                "u_err": struct.unpack(">h", frame[8:10])[0],
                "v_err": struct.unpack(">h", frame[10:12])[0],
                "w_px": struct.unpack(">H", frame[12:14])[0],
                "ring_no": frame[14]}
    if cmd == RPT_STATION_ALIGN:
        # payload(13) = FE 3B code iters du_i16 dv_i16 df0_i16 dr0_i16 rsv
        #   du/dv   = 收尾残余像素误差（闭环已压到 tol 内，不能当走偏量看）
        #   df0/dr0 = **首次修正量**（车体系 0.1mm）= 这一程走偏量，跨轮次误差辨识用它
        return {"kind": "station_align",
                "code": frame[4], "iters": frame[5],
                "du_px": struct.unpack(">h", frame[6:8])[0] / 100.0,
                "dv_px": struct.unpack(">h", frame[8:10])[0] / 100.0,
                "df0_mm": struct.unpack(">h", frame[10:12])[0] / 10.0,
                "dr0_mm": struct.unpack(">h", frame[12:14])[0] / 10.0,
                "note": STATION_ALIGN_CODE.get(frame[4], "?")}
    if cmd == RPT_ARM_SCAN:
        # payload(11 数据) = FE 39 state reason psi steps seen hints rsv rsv rsv rsv sec
        return {"kind": "arm_scan",
                "state": frame[4], "reason": frame[5],
                "psi_cmd": frame[6], "steps": frame[7],
                "rings_seen": frame[8], "hints_pending": frame[9],
                "elapsed_s": frame[14]}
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
        # payload(13) = FE 0B [scale_i16 ×10000][9B 0]
        return {"kind": "gyro_scale",
                "scale": struct.unpack(">h", frame[4:6])[0] / 10000.0}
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
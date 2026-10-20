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
RPT_ARM_SCAN = 0x39    # 连续扫描状态（发现原语）：state/reason/psi/步数/确认环数/待取观测数/耗时

CMD_MOVE = 0x01
CMD_STOP = 0x02
CMD_ENABLE = 0x03
CMD_TURN = 0x04
CMD_CALIBRATE = 0x06
CMD_MOVE_TO = 0x07
CMD_TURN_TO = 0x08
CMD_PATH_BEGIN = 0x0C    # 点位序列：开始收点 [ver][n][flags]
CMD_PATH_POINT = 0x0D    # [ver][idx][x_i16][y_i16][flags][speed_u16]
CMD_PATH_COMMIT = 0x0E   # [ver] 编译并起步（ESP 生成执行序列）
CMD_PATH_ABORT = 0x0F    # [ver] 停车并清运行态
CMD_KF_PARAM = 0x15      # 卡尔曼滤波器运行时调参：[filter_id][param_id][f32 大端]（免烧录）
CMD_STATION_ALIGN = 0x16 # 站点精定位闭环：[op] 0=启动 1=调参[param][f32] 2=中止（结果 0x3B）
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
CMD_ONBOARD_BATCH = 0x33  # [槽1目标环][槽2目标环][槽3目标环]

RPT_ARM_POS = 0x28     # 上行：0xFE 0x28 [axis][flags][pos_mm_x100_i32][pos_counts_i32][rsv]
RPT_ACTION_RESULT = 0x29  # 上行：0xFE 0x29 [action][result]（原子动作完成/失败事件）
RPT_ARM_VIS = 0x31     # 上行：视觉伺服对中状态（0x2E sub=2 的应答，13 字节）
RPT_BATCH_PROGRESS = 0x32  # [slot][ring] 单件放置步表完成
RPT_ARM_CALIB = 0x30   # 上行：0xFE 0x30 [flags][lift_reason][ext_reason][lift_pos_i32][ext_pos_i32]
RPT_STATION_ALIGN = 0x3B  # 站点精定位闭环结果：[code][iters][du][dv][df0_0p1mm][dr0_0p1mm]
RPT_KF_STATE = 0x3C       # 卡尔曼滤波器状态（1Hz）：[fid][flags][upd_u16][x0][x1][P00]，各 0.01

ARRIVED_REASON = {0: "平移到位", 1: "转向到位", 2: "看门狗超时"}

# 0x3B 站点精定位闭环结果码（与固件 nav/station_align.h 的 SA_CODE_* 同批维护）
STATION_ALIGN_CODE = {
    0: "已进精度带（剩余修正 ≤ tol）",
    1: "无进展（执行器/量测不响应）",
    2: "无视觉（上行无帧/帧数不足）",
    3: "nav 未到目标/提交失败",
    4: "中止",
    5: "J 奇异/退化",
    6: "入站误差或累计修正超上限（不在这站/环认错）",
    7: "滤波器数值不健康",
    8: "迭代上限",
}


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


PATH_WP_STOP = 0x01     # 点位 flags bit0：到点停稳；其余为通过点


def pack_path_begin(ver, n, flags=0):
    """开始收点位序列（0x0C）。ver 0..255，n 1..16。"""
    return struct.pack(">BBBBB", STREAM, CMD_PATH_BEGIN,
                       int(ver) & 0xFF, int(n) & 0xFF, int(flags) & 0xFF)


def pack_path_point(ver, idx, x, y, flags=0, speed=0):
    """点位（0x0D）：场地系 mm + STOP/VIA + 该点限速（0=不限）。"""
    return struct.pack(">BBBBhhBH", STREAM, CMD_PATH_POINT,
                       int(ver) & 0xFF, int(idx) & 0xFF,
                       int(x), int(y), int(flags) & 0xFF, int(speed))


def pack_path_commit(ver):
    """提交并起步（0x0E）：ESP 用当前位姿编译点位序列。"""
    return struct.pack(">BBB", STREAM, CMD_PATH_COMMIT, int(ver) & 0xFF)


def pack_path_abort(ver):
    """中止路径（0x0F）：停车并清运行态（不发 ARRIVED）。"""
    return struct.pack(">BBB", STREAM, CMD_PATH_ABORT, int(ver) & 0xFF)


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


def pack_imu_vib(ms):
    """0x14 IMU_VIB [ms/100 u8]：启动 ms 毫秒的 IMU 振动分桶统计。

    固件按 250ms 分桶累计垂直轴角速度 rms，窗口结束打 1 行 [IV]（不逐样本打印）。
    """
    n = int(ms) // 100
    if not 1 <= n <= 255:
        raise ValueError("ms 需在 100..25500")
    return struct.pack(">BBB", STREAM, 0x14, n)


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
        raise ValueError("sub 只能是 0/1/2/4")
    return struct.pack(">BBB", STREAM, CMD_ARM_VISUAL_CENTER, sub)


def pack_arm_scan(sub, psi_lo_cdeg=None, psi_hi_cdeg=None, step_ddeg=None, direction=None,
                  d_counts=None, seed_psi_cdeg=None):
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

    if sub == 3:
        # 一趟走完（边扫边对中）：payload 恰 16 字节
        #   FE | CMD | 03 | lo_i16 | hi_i16 | step_u16 | dir_i8 | d_scan_i32 | seed_psi_i16
        # d_scan = 入口角对中得到的伸出距离（扫描半径），<=0 等价普通扫描；
        # seed_psi = 入口角已经对过的环的方位角（0.01°），避免重复对中；不传 = -1（无）。
        if None in (psi_lo_cdeg, psi_hi_cdeg, step_ddeg, direction):
            raise ValueError("sub=3 需要 psi_lo_cdeg/psi_hi_cdeg/step_ddeg/direction")
        seed = -1 if seed_psi_cdeg is None else int(seed_psi_cdeg)
        return struct.pack(">BBBhhHbih", STREAM, CMD_ARM_SCAN, 3,
                           int(psi_lo_cdeg), int(psi_hi_cdeg),
                           int(step_ddeg), int(direction), int(d_counts or 0), seed)

    if sub not in (1, 2):
        raise ValueError("sub 只能是 0/1/2")
    return struct.pack(">BBB", STREAM, CMD_ARM_SCAN, sub)


def pack_arm_move_mm(dir_id, mm):
    """0x26 ARM_MOVE_MM [dir][mm_u16]：臂唯一运动入口（0=上升 1=降低 2=伸长 3=收回）。"""
    dir_id = int(dir_id)
    mm = int(mm)
    if not 0 <= dir_id <= 3:
        raise ValueError("dir 需 0..3（上升/降低/伸长/收回）")
    if not 0 <= mm <= 65535:
        raise ValueError("mm 需 0..65535")
    return struct.pack(">BBBH", STREAM, CMD_ARM_MOVE_MM, dir_id, mm)


def pack_kf_param(filter_id, param_id, value):
    """0x15 KF_PARAM [filter_id][param_id][f32]：滤波器运行时调参（免烧录）。

    帧布局与固件 len 口径对齐：FE 15 filter param f32(4B) ⇒ len=8。
    filter_id/param_id 由固件 est/ 注册表定义（1=station_align）。
    """
    filter_id = int(filter_id)
    param_id = int(param_id)
    if not 0 <= filter_id <= 255:
        raise ValueError("filter_id 需 0..255")
    if not 0 <= param_id <= 255:
        raise ValueError("param_id 需 0..255")
    return struct.pack(">BBBBf", STREAM, CMD_KF_PARAM, filter_id, param_id, float(value))


def pack_station_align(op, param_id=None, value=None):
    """0x16 STATION_ALIGN：站点精定位闭环（视觉环心 → 底盘位移）。

    帧布局与固件 len 口径对齐：
      op=0/2：FE 16 op ⇒ len=3
      op=1  ：FE 16 01 param f32(4B) ⇒ len=8（参数只存 RAM，复位回固件默认）
    参数 id / 结果码语义见固件 nav/station_align.h 与 config/align.h：
      0..3=J0..J3（车体系 px/mm） 4=tol_mm 5=speed_mm_s 6=max_corr_mm
      7=min_updates 8=max_iter 9=恢复默认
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


def pack_onboard_batch(ring_for_slot):
    """每槽对应环号1..3，必须互不重复；ESP32本地逐件执行。"""
    if not isinstance(ring_for_slot, (list, tuple)) or len(ring_for_slot) != 3:
        raise ValueError("ring_for_slot必须是三个环号的数组")
    if any(type(v) is not int or v not in (1, 2, 3) for v in ring_for_slot) or set(ring_for_slot) != {1, 2, 3}:
        raise ValueError("槽1/2/3对应的环号必须是1/2/3的排列")
    return bytes((STREAM, CMD_ONBOARD_BATCH, *ring_for_slot))


CMD_CHAIN_MAP = 0x3A   # 链式取放的环→槽映射 [环1槽][环2槽][环3槽]


def pack_chain_map(ring_for_slot):
    """0x3A CHAIN_MAP [环1槽][环2槽][环3槽]：链式取放的环→物料槽映射。

    语义：ring_for_slot[i] = **环 i+1** 使用的物料槽（1..3），必须是 1..3 的排列。
    为什么必须运行时下发：命题里物料按任务码的颜色/顺序摆放，环号与物料槽的
    对应关系由任务码决定，不是常量（固件默认占位 1→1 / 2→2 / 3→3）。
    """
    if not isinstance(ring_for_slot, (list, tuple)) or len(ring_for_slot) != 3:
        raise ValueError("ring_for_slot 必须是三个槽号的数组（按环1/环2/环3 排列）")
    if any(type(v) is not int or v not in (1, 2, 3) for v in ring_for_slot) \
            or set(ring_for_slot) != {1, 2, 3}:
        raise ValueError("环1/2/3 对应的槽号必须是 1/2/3 的排列")
    return bytes((STREAM, CMD_CHAIN_MAP, *ring_for_slot))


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
    # ⚠ 新增上报类型必须同时登记在这里和 parse_report()：本函数按**硬编码帧头
    #   白名单**切帧，漏登记的帧不会被当帧，而是被当文字日志丢进 junk（症状：
    #   命令 ACK 正常，但 snapshot 里对应字段永远是 None）。
    tags = [bytes([HEAD, 0x0D, STREAM, c])
            for c in (RPT_STATUS, RPT_ARRIVED, RPT_BOOT, RPT_GYRO_SCALE,
                      RPT_OBST, RPT_RADAR, RPT_ARM_POS,
                      RPT_ARM_CALIB, RPT_ARM_VIS, RPT_ACTION_RESULT, RPT_BATCH_PROGRESS,
                      RPT_ARM_SCAN, RPT_STATION_ALIGN, RPT_KF_STATE)]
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
    if cmd == RPT_BATCH_PROGRESS:
        return {"kind": "batch_progress", "slot": frame[4], "ring": frame[5]}
    if cmd == RPT_ACTION_RESULT:
        # payload(4) = FE 29 action result（见 app/chassis_events.cpp）
        return {"kind": "action_result", "action": frame[4], "result": frame[5]}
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
    if cmd == RPT_KF_STATE:
        # payload(13) = FE 3C fid flags upd_u16 x0_i16 x1_i16 P00_u16 rsv
        # x 单位 px、P 单位 px²，均按 0.01 上报（固件 est/kf_registry.cpp 的 kf_send_report）
        return {"kind": "kf_state", "filter": frame[4],
                "healthy": bool(frame[5] & 0x01),
                "updates": struct.unpack(">H", frame[6:8])[0],
                "x": [struct.unpack(">h", frame[8:10])[0] / 100.0,
                      struct.unpack(">h", frame[10:12])[0] / 100.0],
                "p_diag": struct.unpack(">H", frame[12:14])[0] / 100.0}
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
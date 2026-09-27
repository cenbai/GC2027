#ifndef CHASSIS_CONFIG_H
#define CHASSIS_CONFIG_H

// ═══════════════════════════════════════════════════════════
// 底盘全局配置：所有可调参数集中在此。
// 全部用 #ifndef 保护，可在 platformio.ini 的 build_flags 里用
// -D 覆盖（例：-DMECANUM_WHEEL_DIAMETER_MM=95），不改源码即可调参。
// ═══════════════════════════════════════════════════════════

// ── 机械几何（实测量得，整车约束 300×300×400mm 见 docs/02）────
#ifndef MECANUM_WHEEL_DIAMETER_MM
#define MECANUM_WHEEL_DIAMETER_MM 100.0f
#endif
#ifndef MECANUM_TRACK_WIDTH_MM
#define MECANUM_TRACK_WIDTH_MM 227.0f  // 实测量得左右轮中心距 22.7cm
#endif
#ifndef MECANUM_WHEELBASE_MM
#define MECANUM_WHEELBASE_MM 185.0f  // 实测量得前后轮中心距 18.5cm
#endif
#ifndef MECANUM_PULSES_PER_REV
#define MECANUM_PULSES_PER_REV 3200.0f
#endif
#ifndef MECANUM_MAX_RPM
#define MECANUM_MAX_RPM 3000.0f
#endif

// 麦轮原地旋转半径 = 对角轮心距：sqrt((轴距/2)²+(轮距/2)²) = sqrt(92.5²+113.5²) ≈ 146.4mm。
// 实机标定：TURN_TO(90°) 实测只转 61°（68%，三次恒定非打滑）→ 实际半径 = 146.4/0.68 ≈ 215mm。
// 若更换轮系或再次标定，直接覆盖此宏校准（平移距离实测准确，轮径不受影响）。
#ifndef MECANUM_TURN_RADIUS_MM
#define MECANUM_TURN_RADIUS_MM 216.0f
#endif

// 旋转上限由电机物理极限推导：轮缘线速度 = RPM/60 × π × 轮径，角速度 = 线速度 / 转向半径。
// 3000RPM → 15708mm/s → 105.3rad/s ≈ 6032°/s。
#ifndef MECANUM_MAX_TURN_DEG_S
#define MECANUM_MAX_TURN_DEG_S \
    (MECANUM_MAX_RPM / 60.0f * 3.14159265358979f * MECANUM_WHEEL_DIAMETER_MM \
     / MECANUM_TURN_RADIUS_MM * 57.29577951308232f)
#endif

// ── 电机命令参数（ZDT X42S Emm 固件）─────────────────────────
#ifndef MECANUM_ACCELERATION
#define MECANUM_ACCELERATION 50  // ZDT 加速度档：0=直接启动, 50=缓加速, 255=最缓
#endif
#ifndef MECANUM_MIN_RPM
#define MECANUM_MIN_RPM 1  // 最低可用转速：速度模式低速时维持方向，避免四轮停止不同步
#endif
// ── 残留速度防护（2026-09-27 实测事故：A3 丢停止帧 → 该轮永久巡航）────
// ZDT 速度模式会保持最后速度直到收到独立的停止帧，而 can_send 在 TX 超时
// (50ms) 时丢帧不重传 —— 丢一条停止帧就等于该轮一直转，软件却以为已停。
// 三层：L1 电机心跳保护（失联即急停）/ L2 停止帧重试 / L3 空闲编码器自愈。
#ifndef ZDT_HEARTBEAT_MS
#define ZDT_HEARTBEAT_MS 500        // L1：心跳保护时间(ms)，0=关闭（手册 3.8/5.6.25）
#endif
#ifndef ZDT_STOP_RETRY
#define ZDT_STOP_RETRY 3            // L2：停止帧重发次数（最多 3 次）
#endif
#ifndef ZDT_RESIDUAL_COUNT_TH
#define ZDT_RESIDUAL_COUNT_TH 20    // L3：空闲时 100ms 内该轮编码器增量判残留阈值(counts)
#endif
#ifndef ZDT_RESIDUAL_CYCLES
#define ZDT_RESIDUAL_CYCLES 5       // L3：连续 N 个 100ms 周期都在动 → 判残留并补停
#endif
#ifndef ZDT_RESIDUAL_GRACE_MS
#define ZDT_RESIDUAL_GRACE_MS 1000  // L3：停车后宽限时间(ms)，避开正常减速尾段误判
#endif
#ifndef MECANUM_TURN_SPEED_DEG_S
#define MECANUM_TURN_SPEED_DEG_S 60.0f  // 位置模式原地旋转角速度上限
#endif

// ── Xbox 手柄（蓝牙）────────────────────────────────────────
// 总开关：比赛不选手柄，默认禁用（禁用后不初始化 BLE，避免扫描日志风暴
// 灌 USB + 连接失败触发整机重启，实测拖垮 odom 反馈链路）。调试时
// -DXBOX_ENABLE=1 打开。
#ifndef XBOX_ENABLE
#define XBOX_ENABLE 0
#endif
#ifndef XBOX_CONTROLLER_MAC
#define XBOX_CONTROLLER_MAC "3c:fa:06:22:4a:00"
#endif
#ifndef STICK_DEADZONE
#define STICK_DEADZONE 4096  // 摇杆死区（raw 值，中心 ±4096）
#endif
#ifndef MAX_VELOCITY_MM_S
#define MAX_VELOCITY_MM_S 500  // RT 速度模式平移上限 mm/s
#endif
#ifndef COMMAND_PERIOD_MS
#define COMMAND_PERIOD_MS 50
#endif
#ifndef MAX_INTEGRATION_MS
#define MAX_INTEGRATION_MS 100
#endif
#ifndef XBOX_SCAN_STATUS_MS
#define XBOX_SCAN_STATUS_MS 2000  // 未连接时扫描状态打印周期
#endif
#ifndef XBOX_FAIL_RESTART_THRESHOLD
#define XBOX_FAIL_RESTART_THRESHOLD 3  // 连续连接失败次数，超过则整机重启重建 BLE 栈
#endif

// ── CAN 帧转发 UART1（备用链路镜像）───────────────────────────
// 默认关闭：每帧应答都转发 UART1 + Serial1.flush() 会在 UART1 无接收者时
// FIFO 满阻塞 can_rx_task，0x36/3A 应答丢失 → odom 永不积分 → 位置环开环
// 冲出（实测 200mm 目标冲出 2m+）。需要 UART1 看 CAN 原始帧时开。
#ifndef UART_CAN_FWD
#define UART_CAN_FWD 0
#endif

// 速度斜坡；单位 mm/s²、deg/s²。
#ifndef TRANSLATION_ACCEL
#define TRANSLATION_ACCEL 600
#endif
#ifndef TRANSLATION_DECEL
#define TRANSLATION_DECEL 1000
#endif
#ifndef TURN_ACCEL
#define TURN_ACCEL 3000  // 旋转斜坡，对应 MECANUM_MAX_TURN_DEG_S（≈6032°/s）上限
#endif
#ifndef TURN_DECEL
#define TURN_DECEL 4000
#endif

// ── 扳机键 / LT 位置模式 ────────────────────────────────────
#ifndef TRIG_MAX
#define TRIG_MAX 1023  // 扳机键满量程
#endif
#ifndef TRIG_THRESHOLD
#define TRIG_THRESHOLD 100  // 扳机按下阈值（静止也有微小读数）
#endif
#ifndef LT_CHARGE_RATE_MM_S
#define LT_CHARGE_RATE_MM_S 250  // LT 平移充能速率 mm/s（上限 1000mm，4 秒充满）
#endif
#ifndef LT_CHARGE_MAX_MM
#define LT_CHARGE_MAX_MM 1000  // LT 平移充能上限 mm
#endif
#ifndef MAX_LT_TURN_DEG
#define MAX_LT_TURN_DEG 180  // LT 旋转最大角度（右摇杆推满）
#endif
#ifndef LT_MOVE_SPEED_MM_S
#define LT_MOVE_SPEED_MM_S 300  // LT 触发的位置移动速度上限 mm/s
#endif

// ── IMU 航向保持（速度方向保持，mecanum 私有使用）────────────
// 速度模式下行驶时，几何旋转 vx/vy 速度向量让底盘全局移动方向
// 保持起始航向（轨迹直线）。视觉标定实测不可靠（光照/反光），
// IMU 为长期主力，漂移由场地/任务容忍度决定。
#ifndef HEADING_KP
#define HEADING_KP 1.0f  // 修正增益：1.0=全几何修正，<1 渐进修正（实机标定）
#endif
#ifndef HEADING_MAX_COMP_DEG
#define HEADING_MAX_COMP_DEG 15.0f  // 修正角限幅（防暴走）
#endif
#ifndef HEADING_SMOOTH
#define HEADING_SMOOTH 0.3f  // 航向误差低通系数（0-1，防抖动）
#endif
#ifndef HEADING_ACTIVE_VTHETA_DEG_S
#define HEADING_ACTIVE_VTHETA_DEG_S 5  // 用户旋转意图阈值：|vtheta| 低于此值才修正
#endif
#ifndef HEADING_LOG_MS
#define HEADING_LOG_MS 1000  // 航向保持调试打印周期
#endif
#ifndef HEADING_IMU_TIMEOUT_MS
#define HEADING_IMU_TIMEOUT_MS 200  // IMU 数据超时阈值：超时冻结修正
#endif

// ── 跑图到位确认（map 导航状态机，见 docs/06-跑图方案.md §4.3）─
#ifndef MAP_NAV_SETTLE_MS
#define MAP_NAV_SETTLE_MS 150  // 四轮全部 REACHED 后再静止确认的时间（等机械/惯性停稳）
#endif
#ifndef MAP_NAV_WATCHDOG_MS
#define MAP_NAV_WATCHDOG_MS 15000  // 位置命令到位看门狗：超时发 ARRIVED(timeout)，禁止宿主永久等待
#endif
#ifndef NAV_STALL_TIMEOUT_MS
#define NAV_STALL_TIMEOUT_MS 2000  // 停滞检测：位置/航向连续无变化超时即停（堵转/odom失效）
#endif
#ifndef NAV_STALL_MOVE_MM2
#define NAV_STALL_MOVE_MM2 16      // MOVE 停滞判定：位置变化 <4mm 视为无变化（4²）
#endif
#ifndef NAV_STALL_YAW_CDEG
#define NAV_STALL_YAW_CDEG 50      // TURN 停滞判定：航向变化 <0.5° 视为无变化（0.01°）
#endif

// ── 导航速度闭环（MOVE_TO/TURN_TO 执行内核，参考 hh169874 轮速PID+位置环）──
// 位置模式（ZDT 闭环步进）无中途航向修正能力，直线偏航只能靠"每段对正"或
// 速度闭环。本组参数控制速度模式执行：位置环（距离→速度）+ 航向环（yaw→ω）。
// 全部需实机标定（docs/06 §七 误差表）。
#ifndef NAV_CTRL_PERIOD_MS
#define NAV_CTRL_PERIOD_MS 50      // 导航控制周期（IMU 25Hz 上报，取 20Hz 控制）
#endif
#ifndef NAV_POS_KP
#define NAV_POS_KP 1.2f             // 位置环比例：速度 = KP × 距离误差（mm/s per mm）
#endif
#ifndef NAV_POS_DEAD_MM
#define NAV_POS_DEAD_MM 5           // 到位死区（mm）：误差进入后停车确认（定量精度核心，实机标定）
#endif
#ifndef NAV_MAX_SPEED_MM_S
#define NAV_MAX_SPEED_MM_S 400      // 移动速度上限（mm/s）
#endif
#ifndef NAV_MIN_SPEED_MM_S
#define NAV_MIN_SPEED_MM_S 20       // 接近段最低速度（防 PID 输出过小爬行/失步）
#endif
#ifndef NAV_SLOW_DIST_MM
#define NAV_SLOW_DIST_MM 120        // 减速距离：误差小于此值按比例降速
#endif
#ifndef NAV_YAW_KP
#define NAV_YAW_KP 1.5f             // 航向环比例：ω = KP × yaw误差（deg/s per deg）
#endif
#ifndef NAV_YAW_DEAD_CDEG
// 航向到位死区（0.01°）：0.5°(50) 时每次 90° 转向欠转 ~0.65° 停在死区边，
// 每圈累积 2.6°、5 圈 15°（实测跑圈偏航根因，2026-08-16，见 docs/07 四·五）。
// 收紧到 0.2°(20) 后 8 次 90° 转向欠转均值 0.64° → 0.14°（↓78%），
// 5 圈口字形朝向差 -0.20°（原 15° 级别），位置精度不受影响。
#define NAV_YAW_DEAD_CDEG 20        // 航向到位死区（0.01°，即 0.2°）
#endif
#ifndef NAV_YAW_MAX_DEG_S
#define NAV_YAW_MAX_DEG_S 40        // 转向角速度上限（deg/s）
// 2026-08-16 实测：90°/s 转向时麦轮打滑 ~1.8°/次（编码器 vs 陀螺仪交叉验证），
// 多次转向累积 15°。降到 40°/s 减少打滑（打滑与角速度正相关）。待实测验证。
#endif
#ifndef NAV_YAW_POS_KP
// 航向环→位置环耦合增益（mm/s per 度航向误差，2026-08-21 走不直修复）：
// 航向误差 ε≠0 时航向环正把车转回目标方向（ω∝ε），旋转中的路径向旋转侧
// 弯曲 → 叠加反向横向修正让全局路径保持直线。
// 【实测结论 2026-08-21】当前置 0（关闭）：1) 稳态收益已被位置环逐轴独立
// 修正覆盖（投影用实时航向，本身就是耦合）；2) 突发扰动时（实测 22° 陀螺
// 尖峰/打滑）ε 骤增会把横向命令放大 +210mm/s 加剧过冲。若实机发现持续性
// 路径弯曲且逐轴修正不足，再从小到大试此系数（正负符号见 map.cpp 注释）。
#define NAV_YAW_POS_KP 0.0f
#endif
#ifndef NAV_POS_AXIS_INDEP
// 位置环结构选择（2026-08-21 A/B 对照）：1=逐轴独立比例（修弓形，
// 但运动轮廓含连续横向修正，待验证是否增加打滑）；0=旧总速按误差比例
// 分配（弓形 ~26mm 但运动轮廓平滑）。当前烧 0 做对照实验（卷尺 1980
// 问题定位），确认后置 1 并复测。
#define NAV_POS_AXIS_INDEP 0
#endif
#ifndef NAV_ARRIVE_SETTLE_MS
#define NAV_ARRIVE_SETTLE_MS 200    // 到位稳定确认时间（位置/航向同时进死区后计时）
#endif

// ── 里程计与状态回报（USB CDC 0xAA 帧）──────────────────────
#ifndef ODOM_PERIOD_MS
#define ODOM_PERIOD_MS 100  // 编码器读数 + 状态帧发送周期
#endif
#ifndef ODOM_STATE_EN
#define ODOM_STATE_EN 1  // 状态帧使能（0=关闭，调试时可省 USB 流量）
#endif
#ifndef ODOM_MM_PER_COUNT
#define ODOM_MM_PER_COUNT (3.14159265358979f * MECANUM_WHEEL_DIAMETER_MM / 65536.0f)  // 65536 counts/rev
#endif
// ── 里程计方向标定系数（2026-08-21 四向 2000mm 卷尺实测标定）──────
// 编码器读数系统性短报/超报为纯比例误差：物理距离 = 编码器读数 × 系数。
// 纵向（车体系 +X 前后）与横向（车体系 +Y 左右）必须分开标定——麦轮侧向
// 由滚筒滚动实现，等效半径与轮径不同（实测横向短报 ~5.5% vs 纵向 ~2%）。
// 标定样本（指令 2000mm）：前进 1997/1997→卷尺 1950/1960，后退 1996/1996
// →卷尺 1960/1965，左移 1997→1895，右移 1996→1885（2026-08-21）。
// 换轮子/换地面/换麦轮滚筒后必须重新标定。
#ifndef ODOM_SCALE_KX
#define ODOM_SCALE_KX 0.9802f  // 纵向系数 = 卷尺实测/编码器读数
#endif
#ifndef ODOM_SCALE_KY
#define ODOM_SCALE_KY 0.9450f  // 横向系数 = 卷尺实测/编码器读数
#endif
#ifndef MAP_HEADING_DEG
#define MAP_HEADING_DEG 180  // 启动时车头在场地系（x 右 y 下）的朝向角
// 实机标定（2026-08-15）：本车启动时刻车头恒朝西（暂存区方向，场地系 180°）。
// 此值必须与"上电瞬间的车头朝向"一致，否则地图显示整体镜像（实测显示东=实际西）。
#endif

// ── 启动默认标定（上电自动建立坐标系，docs/06 §2.2 启停区1 发车）──
// 上电后 IMU 稳定（≈2s）且未收到外部 CALIBRATE 时，自动把当前点标定为
// 默认位置（启停区1 中心），配合 MAP_HEADING_DEG 默认发车朝向，无需手动标定。
// 若比赛改从启停区2 发车，改 MAP_DEFAULT_CALIB_Y=2250；外部标定优先（覆盖默认）。
#ifndef MAP_DEFAULT_CALIB_EN
#define MAP_DEFAULT_CALIB_EN 1  // 1=上电自动标定默认位置 0=关闭（保持旧行为：必须外部标定）
#endif
#ifndef MAP_DEFAULT_CALIB_X
#define MAP_DEFAULT_CALIB_X 2250  // 启停区1 中心 x（docs/06 §2.2）
#endif
#ifndef MAP_DEFAULT_CALIB_Y
#define MAP_DEFAULT_CALIB_Y 150   // 启停区1 中心 y
#endif

#endif // CHASSIS_CONFIG_H

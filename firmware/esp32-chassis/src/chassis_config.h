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
#ifndef MECANUM_TURN_SPEED_DEG_S
#define MECANUM_TURN_SPEED_DEG_S 60.0f  // 位置模式原地旋转角速度上限
#endif

// ── Xbox 手柄（蓝牙）────────────────────────────────────────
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
#ifndef MAP_HEADING_DEG
#define MAP_HEADING_DEG 180  // 启动时车头在场地系（x 右 y 下）的朝向角
// 实机标定（2026-08-15）：本车启动时刻车头恒朝西（暂存区方向，场地系 180°）。
// 此值必须与"上电瞬间的车头朝向"一致，否则地图显示整体镜像（实测显示东=实际西）。
#endif

#endif // CHASSIS_CONFIG_H

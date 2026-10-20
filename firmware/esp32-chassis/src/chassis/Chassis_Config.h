#ifndef CHASSIS_CHASSIS_CONFIG_H
#define CHASSIS_CHASSIS_CONFIG_H

// ══ 底盘全部物理/控制常数：唯一来源 ═══════════════════════════════════
// 单位写进名字：_MM / _MM_S / _DEG / _DPS / _MS / _RPM / _PX。
// 纪律：一次一变量；改完必须实机验证并在 docs/实测/ 留记录；运行时调参走协议 RAM。
// 坐标系/角度约定见 docs/底盘固件架构与编码规范.md §五。

// ── 机械几何（实测 2026-09）────────────────────────────────
#define WHEEL_DIAMETER_MM   100.0f
#define WHEEL_TRACK_MM      227.0f   // 左右轮中心距
#define WHEEL_BASE_MM       185.0f   // 前后轮中心距
#define TURN_RADIUS_MM      216.0f   // 原地转向等效半径（90° 命令实测 61° 反解，2026-09-30）
#define WHEEL_MAX_RPM       3000.0f  // ZDT X42S 物理上限（速度模式命令限幅用）

// ── 速度标定：命令与里程计同源（卷尺 A/B 定标 2026-10-05 / 2026-10-01）──
#define MOVE_GAIN_F         0.9790f  // 前进方向：实际位移/编码器读数
#define MOVE_GAIN_L         0.9627f  // 横向（车体左）

// ── ZDT 驱动器参数 ────────────────────────────────────────
#define MOTOR_ACCEL         200      // ZDT 加减速档（手册 §5.3.7；200 ≈ 1870mm/s²）
#define ENCODER_COUNTS_PER_REV 65536.0f  // ZDT 0x36 位置计数（16 位细分整圈）

// ── IMU 安装/采样 ─────────────────────────────────────────
#define IMU_VERT_SIGN       (+1.0f)  // 垂直轴投影符号（实机 8.6 教训：显式定符号，勿自动猜）
#define IMU_MOUNT_G         0.5f     // 安装方向判定阈值（|acc.z| g）

// ── 节拍 ──────────────────────────────────────────────────
#define CTRL_PERIOD_MS      2        // 控制任务周期（参考 zpclyn 2ms 一拍）
#define MOTOR_REFRESH_MS    10       // 四轮帧刷新周期（参考 TIM6 1.5ms×6 槽 ≈ 9ms）
#define ODOM_PERIOD_MS      20       // 编码器轮询/位姿积分周期
#define STATUS_PERIOD_MS    100      // 0x05 状态帧周期
#define ENCODER_READ_PERIOD_MS 20    // 0x36 位置轮询周期

// ── 航向环（参考 zpclyn Chassis_PID：Kp4/Ki0/Kd3，死区 0.5°，限幅 200）──
#define YAW_KP              4.0f     // deg/s per deg
#define YAW_KI              0.0f
#define YAW_KD              3.0f
#define YAW_DEADBAND_DEG    0.5f
#define YAW_MAX_DPS         180.0f   // ω 限幅（deg/s）
#define YAW_SETTLE_TICKS    2        // 误差连续进带拍数（参考"连续两拍误差为 0"）

// ── 动作时间参数（参考 zpclyn MoveOnce/GuiWei）──────────────
#define MOVE_RAMP_MS        200      // 加/减速时长（正弦剖面）
#define MOVE_SETTLE_MS      100      // 动作末端归位（参考 GuiWei 50 拍×2ms）
#define MOVE_DEFAULT_MM_S   300      // 协议速度缺省
#define MOVE_MAX_MM_S       1200     // 命令速度上限（物理换算后另按 WHEEL_MAX_RPM 限幅）
#define MOVE_MIN_MM_S       20

// ── 超时（只用于"硬件没有数据"时如实中止，不做调参兜底）──────
#define TURN_TIMEOUT_MS     15000    // IMU 无数据 → 航向环不可能收敛
#define ALIGN_TIMEOUT_MS    2500     // 视觉无帧 → 精定位不可能测量

// ── 站点精定位（0x16；参考 zpclyn Chassis_SeHuanOrientate 的"测→动→再测"）──
// J = 车体系 px/mm：Δe(px) = J·(Δf, Δr)ᵀ，f=车头前，r=车体右。
// 实机标定 2026-10-20（臂 ψ=180°、伸缩 80mm、升降 100mm 观测位姿）。
#define ALIGN_J0            2.054f   // ∂u/∂f
#define ALIGN_J1            0.094f   // ∂u/∂r
#define ALIGN_J2            0.079f   // ∂v/∂f
#define ALIGN_J3            1.832f   // ∂v/∂r
#define ALIGN_REF_U_PX      133.0f   // 环心参考像素 u
#define ALIGN_REF_V_PX      174.0f   // 环心参考像素 v
#define ALIGN_TOL_MM        8.0f     // 收手量（验收 1cm，留 2mm 余量）
#define ALIGN_SPEED_MM_S    80       // 修正移动限速
#define ALIGN_FRAME_MIN     30       // 每阶段最少有效帧（~59fps ⇒ 0.5s）
#define ALIGN_MAX_ITER      8        // 修正移动次数上限（不是失败判据：超了如实报残余）

// ── 航向/IMU ──────────────────────────────────────────────
#define IMU_GYRO_SCALE      1.0f     // 陀螺标度初值（0x12 运行时改，0x0B 回读真值）
#define IMU_BIAS_MS         1500     // 开机静止零偏采样窗口
#define IMU_BIAS_MIN_N      100      // 最少样本数
#define IMU_RATE_PERIOD_MS  2        // IMU 采样/积分任务周期

// ── 地图 ──────────────────────────────────────────────────
#define MAP_BOOT_X_MM       2250.0f  // 上电默认播种启停区1（docs：复位默认位姿）
#define MAP_BOOT_Y_MM       150.0f
#define MAP_BOOT_HEADING_DEG 180.0f  // 上电车头朝西
#define MAP_FIELD_MIN_MM    0.0f     // 场地系范围（仅用于雷达/障碍换算判别，不做运动拦截）
#define MAP_FIELD_MAX_MM    2400.0f

#endif // CHASSIS_CHASSIS_CONFIG_H
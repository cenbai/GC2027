#ifndef CONFIG_MECH_H
#define CONFIG_MECH_H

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
// ZDT 加速度档（手册 §5.3.7）：曲线加减速，每 1RPM 间隔 (256−acc)×50µs，
// acc 越大加减速越快（旧注释"255=最缓"语义相反，勿改回）。120 → 800mm/s
// 需 1.0s 是起步肉的主因；200 → 约 2.8ms/RPM（~1870mm/s²），跟得上 NAV
// 剖面 a=800 且起步干脆。不用 0/255：0=无曲线直接启动（冲击/打滑），实际
// 需求 a≈800 远低于 200 档的能力上限。
#define MECANUM_ACCELERATION 200
#endif
#ifndef MECANUM_MIN_RPM
#define MECANUM_MIN_RPM 1  // 最低可用转速：速度模式低速时维持方向，避免四轮停止不同步
#endif

#endif // CONFIG_MECH_H

#ifndef CONFIG_MANIP_H
#define CONFIG_MANIP_H

// ── 操纵子系统配置：舵机 4 路 + 臂 ZDT 电机（机械臂/物料盘/雷达收放）────
// 设计全文见 docs/操纵子系统设计.md。
// 引脚按 GC2027PCB-v260921 原理图登记（舵机模块未插、未经电学验证，
// 上电前先万用表核对，见 app/pins.h 警告）。

// ── 舵机引脚（LEDC 通道 0-3，50Hz）──────────────────────────────
#ifndef SERVO_PIN_ARM_ROTATE
#define SERVO_PIN_ARM_ROTATE 11   // 机械臂 SIG：转臂舵机
#endif
#ifndef SERVO_PIN_MAST
#define SERVO_PIN_MAST 12         // 雷达 SIG：雷达收放舵机
#endif
#ifndef SERVO_PIN_TRAY
#define SERVO_PIN_TRAY 13         // 物料 SIG：物料盘舵机
#endif
#ifndef SERVO_PIN_GRIPPER
#define SERVO_PIN_GRIPPER 14      // 夹爪 SIG：夹爪舵机
#endif

// ── 舵机脉宽/角度区间（实机标定后按路覆盖）──────────────────────
#ifndef SERVO_MIN_US
#define SERVO_MIN_US 500
#endif
#ifndef SERVO_MAX_US
#define SERVO_MAX_US 2500
#endif
#ifndef SERVO_MIN_DEG
#define SERVO_MIN_DEG 0.0f
#endif
#ifndef SERVO_MAX_DEG
#define SERVO_MAX_DEG 180.0f
#endif
// 回中角：上电后建议首条命令先给此值（舵机无位置反馈，首令必跳变，见设计 §六）
#ifndef SERVO_HOME_DEG
#define SERVO_HOME_DEG 90.0f
#endif

// 斜坡限速（°/s）：防多路同时满速启动的电流冲击（供电脆弱前科，见 docs/02）。
#ifndef SERVO_SLEW_DPS
#define SERVO_SLEW_DPS 180.0f
#endif
// 斜坡推进节拍（ms）：50Hz 与舵机 PWM 周期对齐。
#ifndef SERVO_TICK_MS
#define SERVO_TICK_MS 20
#endif

// ── 臂 ZDT 电机（CAN 地址 5/6；P2 用，先登记）────────────────────
#ifndef ARM_ZDT_ADDR_LIFT
#define ARM_ZDT_ADDR_LIFT 5    // 抬臂（Z 升降）
#endif
#ifndef ARM_ZDT_ADDR_EXTEND
#define ARM_ZDT_ADDR_EXTEND 6  // 臂伸缩（伸出夹爪）
#endif
// 心跳策略与轮电机不同（docs/操纵子系统设计.md §五）：位置模式到位后长时间
// 无命令，轮式 500ms 心跳会误急停；放宽心跳 + arm 模块周期位置回读喂狗。
#ifndef ARM_HEARTBEAT_MS
#define ARM_HEARTBEAT_MS 2000
#endif
#ifndef ARM_POLL_MS
#define ARM_POLL_MS 200        // 位置回读周期：喂心跳 + 到位跟踪
#endif

// ── 臂运动参数 ───────────────────────────────────────────────
// 速度/超时为起步值，待实机整定；软限位为宽松占位（见下方行程宏），标定后收窄。
#ifndef ARM_MOVE_RPM
#define ARM_MOVE_RPM 300       // 单轴位置模式转速
#endif
#ifndef ARM_MOVE_ACCEL
#define ARM_MOVE_ACCEL 5       // 加速度档（ZDT 协议参数）
#endif
#ifndef ARM_HOME_RPM
#define ARM_HOME_RPM 100       // 回零/预摆位转速
#endif
#ifndef ARM_AXIS_TIMEOUT_MS
#define ARM_AXIS_TIMEOUT_MS 15000  // 单轴命令到位超时（无 REACHED 判失败）
#endif
#ifndef ARM_OFFLINE_MS
#define ARM_OFFLINE_MS 3000      // 超过该时长无任何应答判离线（轮询 200ms 一次，3s=15 拍全丢）
#endif
#ifndef ARM_HB_READBACK_MS
#define ARM_HB_READBACK_MS 5000    // 臂电机心跳保护时间周期回读（与轮 1-4 巡检互补）
#endif

// ── 臂行程软限位（ZDT 脉冲，65536/转；占位值，待实机标定收窄）────────
// 零点语义：arm_home() 以当前位置重定零点（操作员预摆收拢位），后续全部走绝对位置。
// 负值方向（下降/下探）的物理正负待实机确认，标定后修正符号与数值。
#ifndef ARM_LIFT_MIN_PULSES
#define ARM_LIFT_MIN_PULSES -300000
#endif
#ifndef ARM_LIFT_MAX_PULSES
#define ARM_LIFT_MAX_PULSES 300000
#endif
#ifndef ARM_EXTEND_MIN_PULSES
#define ARM_EXTEND_MIN_PULSES 0
#endif
#ifndef ARM_EXTEND_MAX_PULSES
#define ARM_EXTEND_MAX_PULSES 400000
#endif

// ── 取放序列关键位（脉冲，占位值，待实机标定）────────────────────
#ifndef ARM_LIFT_STOW_PULSES
#define ARM_LIFT_STOW_PULSES 0          // 收拢高度
#endif
#ifndef ARM_LIFT_PREPICK_PULSES
#define ARM_LIFT_PREPICK_PULSES -100000 // 取料预降（环/料上方）
#endif
#ifndef ARM_LIFT_PICK_PULSES
#define ARM_LIFT_PICK_PULSES -140000    // 取料下探位
#endif
#ifndef ARM_LIFT_CARRY_PULSES
#define ARM_LIFT_CARRY_PULSES -60000    // 持料运输高度
#endif
#ifndef ARM_LIFT_RING_BASE_PULSES
#define ARM_LIFT_RING_BASE_PULSES -80000  // 放圆环基础高度
#endif
#ifndef ARM_LIFT_STACK_STEP_PULSES
#define ARM_LIFT_STACK_STEP_PULSES -25000 // 码垛每加一层的高度增量（可负）
#endif
#ifndef ARM_EXTEND_HOME_PULSES
#define ARM_EXTEND_HOME_PULSES 0        // 伸缩收拢
#endif
#ifndef ARM_EXTEND_PICK_PULSES
#define ARM_EXTEND_PICK_PULSES 150000   // 伸出取料位
#endif
#ifndef ARM_EXTEND_PLACE_PULSES
#define ARM_EXTEND_PLACE_PULSES 120000  // 伸出放料位
#endif

// ── 舵机标定角（占位值，全部待实机标定；单位 °）──────────────────
#ifndef SERVO_GRIPPER_OPEN_DEG
#define SERVO_GRIPPER_OPEN_DEG 30.0f
#endif
#ifndef SERVO_GRIPPER_CLOSE_DEG
#define SERVO_GRIPPER_CLOSE_DEG 120.0f
#endif
#ifndef ARM_ROT_HOME_DEG
#define ARM_ROT_HOME_DEG 90.0f     // 转臂收拢（运输/收拢姿态）
#endif
#ifndef ARM_ROT_TURNTABLE_DEG
#define ARM_ROT_TURNTABLE_DEG 10.0f  // 转臂对准转盘取料位
#endif
#ifndef ARM_ROT_RING_DEG
#define ARM_ROT_RING_DEG 170.0f    // 转臂对准圆环/码垛位
#endif
#ifndef TRAY_SLOT1_DEG
#define TRAY_SLOT1_DEG 30.0f
#endif
#ifndef TRAY_SLOT2_DEG
#define TRAY_SLOT2_DEG 90.0f
#endif
#ifndef TRAY_SLOT3_DEG
#define TRAY_SLOT3_DEG 150.0f
#endif
#ifndef MAST_UP_DEG
#define MAST_UP_DEG 90.0f
#endif
#ifndef MAST_DOWN_DEG
#define MAST_DOWN_DEG 0.0f
#endif

// ── 取放序列时序参数 ─────────────────────────────────────────
#ifndef GRIP_SETTLE_MS
#define GRIP_SETTLE_MS 400       // 夹爪闭合后稳定等待
#endif
#ifndef MANIP_MAX_STEPS
#define MANIP_MAX_STEPS 16       // 单条原子动作的最大步数（含运行时展开的参数步）
#endif

// ── 互锁总开关（exec 层，docs/操纵子系统设计.md §三）────────────
// 默认 1（硬规则开启）。纯底盘调试（操纵机构未装/未插）时用
// -DMANIP_INTERLOCK_EN=0 编参旁路"臂未收拢/操纵忙"运动拒绝；
// 正式固件必须保持开启。
#ifndef MANIP_INTERLOCK_EN
#define MANIP_INTERLOCK_EN 1
#endif

#endif // CONFIG_MANIP_H

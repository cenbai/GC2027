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

#endif // CONFIG_MANIP_H

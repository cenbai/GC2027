#ifndef CHASSIS_CONFIG_H
#define CHASSIS_CONFIG_H

// ═══════════════════════════════════════════════════════════
// 底盘全局配置：所有可调参数集中在此（按域拆分在 config/ 分片，此处为统一入口）。
// 全部用 #ifndef 保护，可在 platformio.ini 的 build_flags 里用
// -D 覆盖（例：-DMECANUM_WHEEL_DIAMETER_MM=95），不改源码即可调参。
//
// 分片地图：
//   config/mech.h    机械几何 + 电机命令参数（轮径/轮距/转速/加速度）
//   config/safety.h  残留速度三层防护（心跳/停止帧重试/空闲自愈）
//   config/nav.h     导航速度闭环 + 到位确认 + 里程计标定 + 启动默认标定
//   config/link.h    CAN 帧转发 UART1 开关
//   config/manip.h   操纵子系统（舵机 4 路 + 臂 ZDT 电机，docs/操纵子系统设计.md）
// ═══════════════════════════════════════════════════════════

#include "config/mech.h"
#include "config/safety.h"
#include "config/nav.h"
#include "config/link.h"
#include "config/manip.h"

#endif // CHASSIS_CONFIG_H

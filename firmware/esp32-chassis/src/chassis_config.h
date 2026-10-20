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
//   config/manip.h   操纵子系统（舵机 4 路 + 臂 ZDT 电机，docs/机械臂模块设计.md）
//   config/lidar.h   雷达外参（雷达在车体上的安装位姿；驱动配置在 devices/x3_lidar/）
//   config/radar_obst.h 雷达障碍物识别（场地系聚类 + 近场剔除）
//   config/imu.h     IMU 数据泵双核开关（core0 泵任务；默认 core1 直接 poll）
// ═══════════════════════════════════════════════════════════

#include "config/mech.h"
#include "config/safety.h"
#include "config/nav.h"
#include "config/manip.h"
#include "config/lidar.h"
#include "config/radar_obst.h"
#include "config/imu.h"

#endif // CHASSIS_CONFIG_H

#ifndef CHASSIS_CONFIG_H
#define CHASSIS_CONFIG_H

// ══ 全局配置统一入口 ═══════════════════════════════════════════════════
// 参数按域分片在各自模块头文件，此处只做聚合；不要在聚合文件里定义新参数。
//   chassis/Chassis_Config.h  底盘机械/控制/节拍/标定参数（唯一来源）
//   config/manip.h            机械臂 + 舵机（docs/机械臂模块设计.md）
//   config/lidar.h            雷达外参（雷达在车体的安装位姿）
//   config/radar_obst.h       雷达障碍聚类/过滤参数
// ═══════════════════════════════════════════════════════════════════════
#include "chassis/Chassis_Config.h"
#include "config/manip.h"
#include "config/lidar.h"
#include "config/radar_obst.h"

#endif // CHASSIS_CONFIG_H

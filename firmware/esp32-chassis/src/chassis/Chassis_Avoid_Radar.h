#ifndef CHASSIS_CHASSIS_AVOID_RADAR_H
#define CHASSIS_CHASSIS_AVOID_RADAR_H

#include <stdbool.h>
#include <stdint.h>

#include "Chassis_Avoid.h"

// ══ Avoid 的雷达适配层（模块内唯一消费 radar_obst 的文件）══════════════════════
// 为什么单独一个文件：
//   1) 雷达点的**唯一消费者是 Avoid**（用户 2026-10-29 裁决）：其他模块一律不得 include
//      radar_obst.h、不得取点、不得做雷达几何；本文件是该约束的唯一落点；
//   2) Chassis_Avoid.cpp 保持"只 stdint/stdbool + math"的纯逻辑核，主机回归可直接编译它；
//      本文件不在主机回归构建里（它要 radar_obst）。
// 用法（命令任务，core1）：
//   Chassis_Avoid_RadarCapture();            // 取一次点快照（唯一取点处）
//   → 再调 BuildChannelRadar / PlanRouteRadar（core0 规划任务读同一份快照）
// 快照一致性：Capture 在投递规划请求之前、下一次 Capture 在上一次规划取结果之后
// （命令任务串行），所以规划任务读快照时不会被改写。
#define AVOID_RADAR_MAX_OBS 16

// 取一次雷达点快照（命令任务调用；内部只读 radar_obst 的点表）。
void Chassis_Avoid_RadarCapture(void);

// 规划集点数（只增不减并集；诊断与断言用）。
uint8_t Chassis_Avoid_RadarCount(void);

// 最近一次雷达发布表的原始点数（诊断用：与本层并集点数不同 ⇒ 说明去重/并集在起作用）。
uint8_t Chassis_Avoid_RadarBatchCount(void);

// 清空规划集（只在地图基准确实换场地时调用；赛时障碍不变 ⇒ 正常不调用）。
void Chassis_Avoid_RadarClear(void);

// 可通行通道（0x1B 的节点序列由它决定）：用当前快照的点调纯核。
bool Chassis_Avoid_BuildChannelRadar(float sx_mm, float sy_mm, float gx_mm, float gy_mm,
                                     avoid_channel_t *out);

// 站点行驶序列（选路）：用当前快照的点调纯核。
bool Chassis_Avoid_PlanRouteRadar(uint8_t start_node, uint8_t goal_node, avoid_route_t *out);

#endif // CHASSIS_CHASSIS_AVOID_RADAR_H

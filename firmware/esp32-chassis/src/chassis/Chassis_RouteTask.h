#ifndef CHASSIS_CHASSIS_ROUTETASK_H
#define CHASSIS_CHASSIS_ROUTETASK_H

#include <stdbool.h>
#include <stdint.h>

#include "Chassis_Path.h"    // chassis_path_plan_t（Path 最终裁定结果）

// ══ 规划任务（core0）：Avoid（可通行通道）→ Route（腿级可执行路径）→ Path（逐腿编译/复核）══
// 命令任务（core1）投递请求 → core0 规划任务后台算 → 命令任务取结果。
// **雷达点只有 Avoid 消费**（用户 2026-10-29 裁决）：本 API 与 Route/Path 的签名里都**没有
// 雷达参数**；取点只在 chassis/Chassis_Avoid_Radar.cpp 一处（命令任务先
// Chassis_Avoid_RadarCapture()，core0 规划任务读同一份快照）——由"签名消失"保证不传雷达，
// 不靠"调用方自觉传 NULL"。
// 只做投递/取结果，不做运动、不碰串口；等待方忙询 + vTaskDelay(1)，**无超时判据**
// （规划是有限次搜索，必然返回；失败由返回值如实上报，调用方回 ARRIVED(2)）。
bool Chassis_RouteTask_Start(void);
bool Chassis_RouteTask_Plan(uint8_t station_id, float sx_mm, float sy_mm, float sh_deg,
                            uint16_t speed_mm_s, chassis_path_plan_t *out);

#endif // CHASSIS_CHASSIS_ROUTETASK_H

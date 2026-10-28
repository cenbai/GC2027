#ifndef CHASSIS_CHASSIS_ROUTETASK_H
#define CHASSIS_CHASSIS_ROUTETASK_H

#include <stdbool.h>
#include <stdint.h>

#include "Chassis_Avoid.h"   // avoid_obst_t（雷达点：只喂 ① Avoid）
#include "Chassis_Path.h"    // chassis_path_plan_t（Path 最终裁定结果）

// ══ 规划任务（core0）：Avoid（可通行通道）→ Route（腿级可执行路径）→ Path（逐腿编译/复核）══
// 命令任务（core1）投递请求 → core0 规划任务后台算 → 命令任务取结果。
// **雷达点唯一入口就是本 API**（用户架构裁决：雷达只由 Avoid 消费，其他模块无权使用）：
//   obs/n_obs 只喂 ① Avoid；Route/Path 的签名里没有 obs —— 由"签名消失"保证不传雷达，
//   不靠"调用方自觉传 NULL"。
// 只做投递/取结果，不做运动、不碰串口；等待方忙询 + vTaskDelay(1)，**无超时判据**
// （规划是有限次搜索，必然返回；失败由返回值如实上报，调用方回 ARRIVED(2)）。
bool Chassis_RouteTask_Start(void);
bool Chassis_RouteTask_Plan(uint8_t station_id, float sx_mm, float sy_mm, float sh_deg,
                            const avoid_obst_t *obs, uint8_t n_obs,
                            uint16_t speed_mm_s, chassis_path_plan_t *out);

#endif // CHASSIS_CHASSIS_ROUTETASK_H

#ifndef MANIP_ARM_TASK_CHAIN_H
#define MANIP_ARM_TASK_CHAIN_H

// ── chain：三环链式取放（定位一环 → 取料 → 放料 → 下一环）────────────────
// 职责：按定位顺序（环3→环2→环1）逐环取放；每环步表在定位交付后按该环位姿与
//       环→槽映射运行时构建，步序固定、按序下发。
// 单位：步表只用 mm / 度 / ms（config/manip.h 的计数宏在展开步表时换算一次）。
// 依赖：ctrl（唯一运动入口）、getring（逐环交付的已验证位姿）、effector（夹爪/物料盘）、
//       task（逐槽取料参数唯一来源）。
// 禁止：碰像素或几何换算（定位全归 getring）；做安全判定（安全在 ctrl/device 边界）；
//       直接调 device / 舵机 / CAN。
//
// 轨迹连续：每环只在"物料盘取料位 ↔ 该环放料位"之间往返，放料结束停在该环精确位姿
// （环深度/半径/角）；下一环搜索从当前位姿继续（扫弧/预测），不回 HOME、不回扫描入口。

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// 启动链式取放（param 忽略）。false = 正忙 / 未校准 / 轴离线 / 定位流程未清干净。
bool chain_start(void);
// 推进一拍（由 task_tick 调用；内部状态机只作逐环取放的迭代节拍，非对外接口）。
void chain_tick(void);
// 是否在跑（供 arm_is_busy 汇总）。
bool chain_busy(void);
// 0x02 STOP：冻结（不再推进、不上报，与 task 的冻结语义一致）。
void chain_freeze(void);

// 运行时环→槽映射：map[i] = 环 i+1 使用的物料槽，必须是 1..3 的排列。
// 默认值在 config/manip.h（ARM_CHAIN_SLOT_OF_RING*）；下发入口 0x3A CHAIN_MAP。
// false = 映射非法（重复/越界），不改变现有值。
bool chain_set_map(const uint8_t map[3]);
bool chain_get_map(uint8_t out[3]);

// 取走本轮结果（供 0x29 上报）：true = 本次消费掉一次完成/失败事件，*result 为
// task_result_t 码；被 0x02 STOP 冻结的不交付（冻结不上报）。
bool chain_take_result(uint8_t *result);

#ifdef __cplusplus
}
#endif

#endif

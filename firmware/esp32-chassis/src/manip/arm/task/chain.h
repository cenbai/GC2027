#ifndef MANIP_ARM_TASK_CHAIN_H
#define MANIP_ARM_TASK_CHAIN_H

// ── chain：三环批量作业（收齐位姿 → 按任务环序 放置/回取）────────────────
// 职责：先按几何链收齐环3→环2→环1 位姿，再按 0x3A 任务环序逐件构建步表；
//       支持车载槽→环（放置/码垛）与环→车载槽（回取）两种 13 步序列。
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

// 启动三环批量作业：mode=0 车载槽→环放置，mode=1 环→车载槽回取；
// level=码垛层数（0 底层 / 1 第二层…）；stow_after=本批末件是否在动作内收臂。
// 收臂只在"本批之后要离开本站"时才需要：放料批次后面紧跟同站回取时收臂是空走。
bool chain_start(uint8_t mode, uint8_t level, bool stow_after);
// 推进一拍（由 task_tick 调用；内部状态机只作逐环取放的迭代节拍，非对外接口）。
void chain_tick(void);
// 是否在跑（供 arm_is_busy 汇总）。
bool chain_busy(void);
// 0x02 STOP：冻结（不再推进、不上报，与 task 的冻结语义一致）。
void chain_freeze(void);

// 运行时环→槽映射：map[i] = 环 i+1 使用的物料槽，必须是 1..3 的排列。
// order[i] = 第 i 个作业/回取的物理环号（任务码 B/D 或第二批同色反推序）。
// 默认值在 config/manip.h；下发入口 0x3A CHAIN_MAP（6B 为映射+环序原子包）。
// false = 映射非法（重复/越界），不改变现有值。
bool chain_set_plan(const uint8_t map[3], const uint8_t order[3]);
bool chain_set_map(const uint8_t map[3]);
bool chain_get_map(uint8_t out[3]);

// 取走本轮结果（供 0x29 上报）：true = 本次消费掉一次完成/失败事件，*result 为
// task_result_t 码；被 0x02 STOP 冻结的不交付（冻结不上报）。
bool chain_take_result(uint8_t *result);

#ifdef __cplusplus
}
#endif

#endif

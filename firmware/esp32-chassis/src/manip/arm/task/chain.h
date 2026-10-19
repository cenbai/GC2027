#ifndef MANIP_ARM_TASK_CHAIN_H
#define MANIP_ARM_TASK_CHAIN_H

// ── chain：三环链式取放（定位一环 → 取料 → 放料 → 下一环）─────────────
// 与 task 的静态步表（PICK_TURNTABLE / PICK_ONBOARD）分开：
//   链式流程每一环的目标位姿都是**运行时**从视觉定位拿到的，环与物料槽的
//   对应关系也是运行时下发的（命题：物料按任务码颜色/顺序摆放、转盘停位随机），
//   静态步表表达不了，且上一版把它硬塞进步表下标里，越界写坏了步表导致卡死。
//
// 分工（红线）：
//   · 定位（扫描/扫弧/预测/对中）全部由 getring 负责，本模块**不碰像素也不碰几何**，
//     只消费 getring 交付的可执行位姿（arm_ring_pose_result_t）；
//   · 运动只经 ctrl（mm/度）；夹爪/物料盘只经 effector；
//   · 本模块只做"动作编排 + 每步到位核对 + 失败如实上报"，不做安全判定。
//
// 轨迹连续性（提速的主要来源）：
//   每环只在 物料盘取料位 ↔ 该环放料位 之间往返，**不回 HOME、不回扫描入口**；
//   下一环的搜索由 getring 从当前臂位姿按几何预测继续（扫弧/预测），
//   省掉"回 135° 再摆回"的往返。

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// 启动链式取放（param 忽略）。false = 正忙 / 未校准 / 轴故障 / 定位流程未就绪。
bool chain_start(void);

// 主循环周期推进（由 arm_task_tick 调用，非阻塞）。
void chain_tick(void);

// 是否在跑（供 arm_is_busy / exec 互锁使用）。
bool chain_busy(void);

// 0x02 STOP：冻结（不再推进、不回报，与 task 的冻结语义一致）。
void chain_freeze(void);

// 运行时环→槽映射（map[i] = 环 i+1 使用的物料槽，必须 1..3 的排列）。
// 默认 1→1 / 2→2 / 3→3（占位）。下发入口 0x3A CHAIN_MAP / 桥 POST /chain_map。
bool chain_set_map(const uint8_t map[3]);
bool chain_get_map(uint8_t out[3]);

// 最近一轮的进度（诊断/上报用）：已完成的环数、当前环号、结果码。
typedef struct {
    uint8_t  state;          // 0=空闲 1=运行 2=完成 3=失败（被冻结时仍为 3，但不上报）
    uint8_t  round;          // 已完成（取放到位）的环数 0..3
    uint8_t  ring_no;        // 当前处理的环号（0=未开始）
    uint8_t  reason;         // 0=OK，其余见 arm_task_result_t
    uint32_t elapsed_ms;     // 只作统计，不作失败判据
} chain_status_t;
void chain_get_status(chain_status_t *out);

// 取走"刚刚结束"的结果（只为 0x29 上报用）：返回 true 表示本次调用消费掉一次
// 完成/失败事件，*result 为 arm_task_result_t 码。被 0x02 STOP 冻结时**不**交付
// （与 task 的冻结语义一致：冻结不发结果）。
bool chain_take_result(uint8_t *result);

// 是否被 STOP 冻结（冻结的任务不再回报结果）。
bool chain_frozen(void);

#ifdef __cplusplus
}
#endif

#endif

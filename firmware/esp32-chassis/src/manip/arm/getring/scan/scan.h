#ifndef MANIP_ARM_NEXT_SCAN_H
#define MANIP_ARM_NEXT_SCAN_H

// ── scan：快速发现（只给粗略方向，不做精确对齐）─────────────────────
// 定位（新设计 §四，方案一）：扫描只回答"有哪些环、大概在哪个转臂方向"，
// 一次扫完再按需要逐个交给 align。扫描过程中【不】调用完整对中，
// 【不】因为发现候选就停下、对完再回扫描半径——那正是旧路径耗时失控的原因。
//
// 扫描期间只改变转臂命令角：lower_mm / retract_mm 由调用方给定并保持，
//    升降与伸缩不参与扫描（扫掠体积 = 固定构型下的一段回转）。
// 扫描不下断言"这就是目标环"：它输出的是提示（hint），判定在 align。

#include <stdbool.h>
#include <stdint.h>
#include "manip/arm/arm_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float    rotate_start_deg;      // 扫描区间起点（命令角，度）
    float    rotate_end_deg;        // 扫描区间终点（必须 > 起点）
    float    step_deg;              // 单向步进（度）
    float    lower_mm;              // 扫描期间固定的升降绝对位置
    float    retract_mm;            // 扫描期间固定的伸缩绝对位置
    uint8_t  expected_ring_count;   // 期望环数（供上层判断是否还需继续）
    uint32_t max_hints;             // 提示队列上限（当前实现固定 8 槽）
} arm_next_scan_config_t;

typedef enum {
    SCAN_IDLE = 0,
    SCAN_MOVING,      // 已下发一步转臂命令，正在等它停
    SCAN_OBSERVING,   // 已停稳，正在消费新帧并记录提示
    SCAN_DONE,        // 走到区间终点（正常结束）
    SCAN_FAILED,      // 转臂命令被拒 / 被中止
} arm_next_scan_state_t;

typedef struct {
    arm_next_scan_state_t state;
    uint8_t  reason;                  // 失败/结束原因（迁移期暂未细分）
    uint8_t  hint_count;              // 当前队列内提示数
    uint8_t  confirmed_count;         // 已确认提示数（当前与 hint_count 同源）
    float    current_rotate_cmd_deg;  // 当前转臂命令角
    uint32_t steps;                   // 已走步数
    uint32_t elapsed_ms;              // 真实耗时（只作统计，不作失败判据）
} arm_next_scan_status_t;

bool arm_next_scan_init(void);
void arm_next_scan_tick(void);

// 启动（非阻塞）：先到 rotate_start_deg 并摆到给定 lower/retract，再单向步进。
// false = 配置非法或首个目标位姿被安全校验拒（未校准/离线/越限）。
bool arm_next_scan_start(const arm_next_scan_config_t *config);
void arm_next_scan_abort(void);
bool arm_next_scan_busy(void);
bool arm_next_scan_get_status(arm_next_scan_status_t *out);

// 提示队列：先进先出，弹出即消费（队列小、不覆盖，满了就不再记录新提示）。
bool arm_next_scan_hint_available(void);
bool arm_next_scan_pop_hint(arm_ring_hint_t *out);

#ifdef __cplusplus
}
#endif

#endif

#ifndef MANIP_ARM_GETRING_SCAN_H
#define MANIP_ARM_GETRING_SCAN_H

// ── scan：快速发现（只给粗略方位，不做精确对齐）─────────────────────
// 新设计定位：扫描只回答"有哪些环、大概在哪个转臂方向"，扫完把结果交给
// getring → align 按需逐个精确定位。
//
// 与旧"一趟走完"路径的根本差别（这是重构要消除的耗时结构）：
//   · 扫描过程中【不】启动精确对齐，也【不】因为发现候选就停下、对完再回到扫描半径；
//   · 扫描耗时因此与"有几个环"解耦——每发现一个环不再付一次完整对中的代价。
//
// 扫描期间只改变转臂命令角：lower_mm / retract_mm 由调用方给定并保持。
// 所有运动经 ctrl 下发（唯一运动入口），本模块不碰器件、不碰像素到 mm 的换算。
//
// 实测依据（2026-10-13 实机 998 帧）：
//   · 单向 ψ220→145 记录剔除后得 3 个不同环；含回程会数成 4 个 ⇒ 方向必须单调；
//   · 同一命令角重复经过时，同一环回到同一像素位置。
// 安全约束（不从视觉推断）：只在调用方给定的 [lo, hi] 内单向步进，区间外一律不发
// 转臂命令；任一步轴故障/离线即保护性停止并如实上报剩余步骤。

#include <stdbool.h>
#include <stdint.h>

#include "manip/arm/arm_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    SCAN_IDLE = 0,
    SCAN_STEP = 1,     // 决策点：判几何 / 发下一步
    SCAN_SETTLE = 2,   // 等转臂走完 + 停稳窗 + 取帧窗
    SCAN_DONE = 3,     // 三环判据成立（reason=0）或走到边界
    SCAN_FAIL = 4,
    SCAN_PREPARE = 5, // 建立安全横移高度，等待升降轴停止
    SCAN_RADIUS = 6,  // 高位先设置扫描半径，等待伸缩轴停止
    SCAN_ROTATE_START = 7, // 再转到扫描起点并等待舵机估算到位
    SCAN_LOWER_LAST = 8,  // 安全角下到工作高度后才开相机取帧
} arm_scan_state_t;

typedef enum {
    ARM_SCAN_R_OK = 0,
    ARM_SCAN_R_BOUNDARY,        // 扫到区间端点，未凑齐三环
    ARM_SCAN_R_NOT_CALIBRATED,
    ARM_SCAN_R_BUSY,
    ARM_SCAN_R_BAD_RANGE,       // 区间/步长非法
    ARM_SCAN_R_OFFLINE,
    ARM_SCAN_R_MOVE_FAIL,       // 转臂命令被拒/轴故障
    ARM_SCAN_R_ABORTED
} arm_scan_reason_t;

typedef struct {
    float    rotate_start_deg;      // 扫描区间起点（命令角，度）
    float    rotate_end_deg;        // 扫描区间终点（必须 > 起点）
    float    step_deg;              // 单向步进（度）
    float    lower_mm;              // 扫描期间固定的升降绝对位置
    float    retract_mm;            // 扫描期间固定的伸缩绝对位置
    uint8_t  expected_ring_count;   // 期望环数（供上层判断是否还需继续）
    uint32_t max_hints;             // 提示队列上限（当前实现固定 8 槽）
} scan_config_t;

typedef struct {
    uint8_t  state;         // arm_scan_state_t
    uint8_t  reason;        // arm_scan_reason_t
    float    psi_cmd;       // 当前转臂命令角
    float    psi_lo, psi_hi;
    float    step_deg;
    uint8_t  steps;         // 已走步数
    uint8_t  rings_seen;    // 记录到的不同环数
    uint8_t  rings_ok;      // 通过近似共线等间距判据的环数（0 或 3）
    float    rel_dev;       // 相对对称残差（判据输出）
    float    ring_psi[3];   // 三个环确认时的观测命令角
    int32_t  z_counts, d_counts;
    uint32_t elapsed_ms;
} arm_scan_status_t;

bool arm_scan_init(void);
void arm_scan_tick(void);

bool arm_scan_start(const scan_config_t *config);
void arm_scan_abort(void);
bool arm_scan_busy(void);
bool arm_scan_get_status(arm_scan_status_t *out);

// 扫描结果：FIFO 弹出即消费。队列小、不覆盖——满了就不再记录新提示
// （宁可少记，也不丢已经看到的观测）。
bool arm_scan_hint_available(void);
bool arm_scan_pop_hint(arm_ring_hint_t *out);

#ifdef __cplusplus
}
#endif

#endif

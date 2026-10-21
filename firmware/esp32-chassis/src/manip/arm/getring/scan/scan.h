#ifndef MANIP_ARM_GETRING_SCAN_H
#define MANIP_ARM_GETRING_SCAN_H

// ── scan：扫描策略（入口姿态 + 一次开环粗定位）────────────────────────
// 本模块**只放扫描策略代码**，职责：把机械臂放到扫描入口姿态，然后做一次
// 开环粗定位移动；不产出观测、不做精对齐。
//
// ⚠ 红线：**不允许任何安全限制侵入本模块**。以下一律不属于这里，禁止在本文件
// 增加：轴离线/故障检查、校准门、ψ/升降/伸缩范围与限幅、几何包络/深度分档、
// 超时/重试/次数门等。安全由 ctrl / device / exec 负责（器件边界与几何地图），
// 本模块只按调用方给定的目标下发动作。

#include <stdbool.h>
#include <stdint.h>

#include "link/arm_cam.h"        // arm_cam_item_t（粗定位入参）
#include "manip/arm/arm_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    SCAN_IDLE = 0,
    SCAN_DONE = 3,     // 已到扫描入口姿态
    SCAN_FAIL = 4,
    SCAN_POSITION = 5, // 正在去扫描入口姿态
} arm_scan_state_t;

typedef enum {
    ARM_SCAN_R_OK = 0,      // 已到入口姿态
    ARM_SCAN_R_BOUNDARY,    // 保留（未使用）
    ARM_SCAN_R_NOT_CALIBRATED,
    ARM_SCAN_R_BUSY,
    ARM_SCAN_R_BAD_RANGE,
    ARM_SCAN_R_OFFLINE,
    ARM_SCAN_R_MOVE_FAIL,
    ARM_SCAN_R_ABORTED
} arm_scan_reason_t;

typedef struct {
    float    rotate_start_deg;      // 入口转臂命令角（度）
    float    rotate_end_deg;        // 保留（当前不用）
    float    step_deg;              // 保留（当前不用）
    float    lower_mm;              // 入口升降绝对位置
    float    retract_mm;            // 入口伸缩绝对位置
    // 期望平面半径（mm；<=0 = 不约束，保持"按面积取最大"的旧行为）。
    // 语义 = 选框时**优先选半径最接近它的那个框**，用来解决"两个 ~150px 环框
    // 面积只差 0.3%、按面积择优等于抛硬币"的问题：同理面积下，半径能分开环3 与环2。
    // ⚠ 这是**择优倾向**，不是闸门：找不到接近的框时退回按面积取最大并继续，
    // 绝不因此拒绝/失败。历史上在 scan 里加"带外就否决"曾把搜索锁成死锁。
    float    expected_r_mm;
} scan_config_t;

typedef struct {
    uint8_t  state;         // arm_scan_state_t
    uint8_t  reason;        // arm_scan_reason_t
    float    psi_cmd;       // 入口转臂命令角
    float    psi_lo, psi_hi;   // 保留
    float    step_deg;         // 保留
    uint8_t  steps;         // 0（当前不扫掠）
    uint8_t  rings_seen;    // 0（当前不观测）
    uint8_t  hints_pending; // 0（当前不产观测）
    int32_t  z_counts, d_counts;
    uint32_t elapsed_ms;
} arm_scan_status_t;

bool arm_scan_init(void);
void arm_scan_tick(void);

bool arm_scan_start(const scan_config_t *config);
void arm_scan_abort(void);
bool arm_scan_busy(void);
bool arm_scan_get_status(arm_scan_status_t *out);

// 观测队列接口保留为空骨架（新策略接入观测时再实现）。
bool arm_scan_hint_available(void);
bool arm_scan_pop_hint(arm_ring_hint_t *out);

// 一次开环粗定位：把给定框中心移到画面中心（只算一次，只动伸缩+转臂）。
// getring 的扫弧在"站点看到环2"时用它先把环2 拉进画面中心，再交给 align 精修。
// 为什么必须先粗定位：扫弧站的框常常贴在画面边缘（实测 v=73px 贴下边），
// align 收到横向/纵向都贴边的候选会一路做纵向回收直到伸缩软限位才失败。
void arm_scan_center_box(const arm_cam_item_t *box);

#ifdef __cplusplus
}
#endif

#endif

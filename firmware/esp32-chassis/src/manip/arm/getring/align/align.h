#ifndef MANIP_ARM_NEXT_ALIGN_H
#define MANIP_ARM_NEXT_ALIGN_H

// ── align：视觉观测 → 可执行位姿的【唯一】换算点 ─────────────────────
// 输入一条扫描提示（arm_ring_hint_t），输出一个可执行绝对位姿
// （arm_pose_t），并负责"到位 + 视觉确认"这一步。
//
// 全景只允许这里把像素/方位角换成 mm/度：
//    task 不得再用像素误差或 bearing_deg 重算位姿，否则同一目标会出现两套
//    坐标口径（重复换算＝口径偏差，这是重构要消除的问题之一）。
// 运行期只经 ctrl 下发运动，不直接碰 device / 舵机 / CAN。

#include <stdbool.h>
#include <stdint.h>
#include "manip/arm/arm_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    arm_ring_hint_t hint;               // 扫描给来的粗略目标（含观测时的机构位姿）
    // 三个自由度是否允许 align 自行修正。false = 该维保持 hint 的观测值不动，
    // 用于"只准横移不许改高度"这类受限场景。
    bool allow_lower_adjust;
    bool allow_retract_adjust;
    bool allow_rotate_adjust;
} arm_next_align_request_t;

typedef enum {
    ALIGN_IDLE = 0,
    ALIGN_APPROACH,   // 已下发预测位姿，等机械到位
    ALIGN_OBSERVE,    // 到位后取一帧确认
    ALIGN_CORRECT,    // 残差超带，按残差修正后回到 APPROACH
    ALIGN_VERIFY,     // （预留）多帧复核
    ALIGN_DONE,       // 到位且通过确认，结果可交付
    ALIGN_FAILED,     // 失败（转臂被拒/中止等）
} arm_next_align_state_t;

typedef struct {
    arm_next_align_state_t state;
    uint8_t   reason;
    arm_pose_t predicted_pose;   // 本轮预测/修正后的目标位姿
    arm_pose_t final_pose;       // 确认通过时的位姿
    float     residual_u_px;     // 最近一帧水平残差（正 = 目标偏右）
    float     residual_v_px;     // 最近一帧垂直残差
    uint16_t  width_px;
    uint16_t  height_px;
    uint8_t   ring_count;        // 当前判为 1（迁移期简化，未做多环排他）
    uint32_t  elapsed_ms;
} arm_next_align_status_t;

bool arm_next_align_init(void);
void arm_next_align_tick(void);

// 启动（非阻塞）。false = 参数非法 / 已在运行 / 预测位姿被安全校验拒。
bool arm_next_align_start(const arm_next_align_request_t *request);
void arm_next_align_abort(void);
bool arm_next_align_busy(void);
bool arm_next_align_get_status(arm_next_align_status_t *out);

bool arm_next_align_result_available(void);
bool arm_next_align_take_result(arm_ring_pose_result_t *out);

#ifdef __cplusplus
}
#endif

#endif

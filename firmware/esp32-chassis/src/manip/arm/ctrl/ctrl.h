#ifndef MANIP_ARM_NEXT_CTRL_H
#define MANIP_ARM_NEXT_CTRL_H

// ── ctrl：臂域【唯一】运动控制入口 ────────────────────────────────
// 依赖方向固定：调用方 → ctrl → safe（判） → device（发）。
// scan / align / task 都不得绕过本层直接调 device 或舵机/CAN。
// 本层不解释视觉语义：它只认 arm_pose_t（mm/度），不认像素、bearing 或环号。
//    视觉观测到可执行位姿的换算只在 align 里做一次，避免同一目标出现两套坐标口径。

#include <stdbool.h>
#include <stdint.h>
#include "manip/arm/arm_types.h"
#include "manip/arm/ctrl/safe.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    CTRL_IDLE = 0,   // 无目标，轴停止
    CTRL_MOVING,     // 已下发目标，至少一根轴仍未确认停止
    CTRL_HOLDING,    // 目标已到（或已停车），保持位姿
    CTRL_STOPPING,   // 正在执行停止（等待停止 ACK）
    CTRL_FAILED,     // 上一条命令被安全校验拒绝或下发失败，error 里有原因
} arm_next_ctrl_state_t;

typedef struct {
    arm_next_ctrl_state_t state;
    arm_pose_t        target_pose;   // 最近一次成功下发的目标位姿
    arm_state_t       arm_state;     // 最近一次刷新的机构状态快照
    arm_safe_error_t  error;         // 最近一次安全拒绝原因（ARM_SAFE_OK = 未被拒）
} arm_next_ctrl_status_t;

bool arm_next_ctrl_init(void);
void arm_next_ctrl_tick(void);     // 刷新器件状态并推进 MOVING → HOLDING

// ── 绝对目标位姿：一次提交三轴 ────────────────────────────────────
// 语义：lower_mm / retract_mm / rotate_cmd_deg 都是【绝对目标】，三轴各自闭环。
// 本层不做"先动谁再动谁"的阶段编排（那是 align/task 的职责）。
// 返回 false 且 state=CTRL_FAILED 时，error 给出被拒原因（行程/未校准/离线…）。
bool arm_next_ctrl_pose_start(const arm_pose_t *pose);
bool arm_next_ctrl_pose_busy(void);
bool arm_next_ctrl_pose_get_status(arm_next_ctrl_status_t *out);

// ── 单轴绝对目标（其余两轴沿用上一次目标）──────────────────────────
bool arm_next_ctrl_lower_to_mm(float lower_mm);
bool arm_next_ctrl_retract_to_mm(float retract_mm);
bool arm_next_ctrl_rotate_to_deg(float rotate_cmd_deg);

// ── 相对动作（语义即机构动作，正数就是该方向）──────────────────────
// lower_by：下降；raise_by：上升；retract_by：回缩；extend_by：伸出。
// 基准取【实测位置】：连续相对动作必须逐步累积真实位移，
// 否则一次失败会让后续动作叠在错误基准上。
bool arm_next_ctrl_lower_by_mm(float delta_mm);
bool arm_next_ctrl_raise_by_mm(float delta_mm);
bool arm_next_ctrl_retract_by_mm(float delta_mm);
bool arm_next_ctrl_extend_by_mm(float delta_mm);

// ── 末端与物料盘（任务动作，不参与视觉闭环）────────────────────────
bool arm_next_ctrl_gripper_open(void);
bool arm_next_ctrl_gripper_close(void);
bool arm_next_ctrl_tray_select(uint8_t slot);

// 停止：发两轴停止并进入 STOPPING/HOLDING。成功与否如实返回。
bool arm_next_ctrl_stop(void);

#ifdef __cplusplus
}
#endif

#endif

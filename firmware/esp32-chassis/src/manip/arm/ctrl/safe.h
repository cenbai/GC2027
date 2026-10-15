#ifndef MANIP_ARM_NEXT_SAFE_H
#define MANIP_ARM_NEXT_SAFE_H

// ── safe：臂域【局部】安全判断（只判不发）─────────────────────────
// 判断内容：校准可信、维护态、轴在线/故障、停止未确认、两轴行程、转臂角度、
// 以及夹爪/物料盘的局部条件。
//
// 边界：全机级互锁（导航忙/操纵忙/全机急停）不在这里，仍归 exec/exec.cpp；
//    本文件只回答"这一条臂动作本身能不能做"。两者都过才允许真的下发。
// 集中判定的目的：安全靠"所有下发路径都必然过同一道判据"来保证，
//    而不是靠每个调用点各自记得检查（分散的校验门早晚会漏一处）。

#include <stdbool.h>
#include <stdint.h>
#include "manip/arm/arm_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    ARM_SAFE_OK = 0,
    ARM_SAFE_NOT_CALIBRATED,   // 本次上电未完成校准 ⇒ 零点不可信
    ARM_SAFE_RELEASED,         // 维护态失能中（人工摆位）
    ARM_SAFE_LOWER_RANGE,      // 升降目标越行程
    ARM_SAFE_RETRACT_RANGE,    // 伸缩目标越行程（槽号非法也暂用此码，见 .cpp 注）
    ARM_SAFE_ROTATE_RANGE,     // 转臂角越量程
    ARM_SAFE_AXIS_OFFLINE,     // 轴离线（响应级判据）
    ARM_SAFE_AXIS_FAULT,       // 轴故障锁存
    ARM_SAFE_STOP_PENDING,     // 停止帧未 ACK
    ARM_SAFE_MECHANICAL_GUARD, // 机构护栏（转臂—升降几何约束）
    ARM_SAFE_BUSY,             // 状态不可判（未取到快照等）
} arm_safe_error_t;

// 整条位姿校验：三轴逐个查，且额外覆盖"三轴组合"的机构护栏。
// 返回 false 时 *error 给出首个不通过的原因。
// ⚠ pose 为 NULL 时返回 false 但【不写 error】（与旧实现一致，调用方按返回值处理）。
bool arm_next_safe_validate_pose(const arm_pose_t *pose, const arm_state_t *state,
                                 arm_safe_error_t *error);

// 单轴校验（不写 error 之外的状态，不产生任何副作用）
bool arm_next_safe_validate_lower(float lower_mm, const arm_state_t *state,
                                  arm_safe_error_t *error);
bool arm_next_safe_validate_retract(float retract_mm, const arm_state_t *state,
                                    arm_safe_error_t *error);
bool arm_next_safe_validate_rotate(float rotate_cmd_deg, const arm_state_t *state,
                                   arm_safe_error_t *error);

// 末端与物料盘：夹爪 close=true 表示要闭合（当前判据与开合无关，仅查基础条件）
bool arm_next_safe_validate_gripper(bool close, const arm_state_t *state,
                                    arm_safe_error_t *error);
bool arm_next_safe_validate_tray(uint8_t slot, const arm_state_t *state,
                                 arm_safe_error_t *error);

#ifdef __cplusplus
}
#endif

#endif

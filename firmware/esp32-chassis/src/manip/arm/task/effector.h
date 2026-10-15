#ifndef MANIP_ARM_TASK_EFFECTOR_H
#define MANIP_ARM_TASK_EFFECTOR_H

// ── effector：末端与车载物料盘（**任务动作**，不参与视觉闭环）──────────
// 为什么放在 task 下而不是 ctrl 下：
//   ctrl 是"轴运动控制（mm/度）"层，它的权能是**位姿**——把三轴目标一次提交；
//   夹爪开合与物料盘选槽不是轴位姿，而是**任务动作**（"夹紧/松开/换到哪个槽"），
//   语义层级比 ctrl 高一层，因此归编排层。历史它挂在 ctrl 上，导致 ctrl 同时拥有
//   "运动控制"和"末端任务动作"两种权能，职责边界被混。
//
// 依赖方向：effector → ctrl → device（器件强判）。effector 只做"参数合法性 + 语义
//   命名"，不重复器件安全判定，也不接触 counts/脉宽等器件单位。
//
// ⚠ 语义约定：
//   · 夹爪角度语义（量程 180°）：张开 = SERVO_GRIPPER_OPEN_DEG(90°，安全位，
//     退出臂端相机视野)、闭合 = SERVO_GRIPPER_CLOSE_DEG(10°，仅夹取时闭合)。
//     软件角度不等于夹持力：齿轮相位/松紧改变后必须重新逐档试夹。上电必须去张开侧。
//   · 物料盘槽号 1..3，槽位角表在 device 内部，本层只认槽号。
//   · 转臂（ARM_SERVO_ROTATE）不属于末端：它有校准闸门与软件上限，走 ctrl_rotate_to_deg。

#include <stdbool.h>
#include <stdint.h>

#include "manip/arm/arm_types.h"

#ifdef __cplusplus
extern "C" {
#endif

// ── 夹爪 ────────────────────────────────────────────────────────
// 张/闭为语义入口（角度常量在 config/manip.h）；set_deg 为通用入口（序列中间角）。
bool effector_gripper_open(void);
bool effector_gripper_close(void);
bool effector_gripper_set_deg(float deg);     // GRIPPER_MIN_DEG..GRIPPER_MAX_DEG，越界拒绝

// ── 车载物料盘 ──────────────────────────────────────────────────
// select 按槽号（1..3，越界拒绝并且不下发）；set_deg 直接给已标定的槽位角。
bool  effector_tray_select(uint8_t slot);
bool  effector_tray_set_deg(float deg);
float effector_tray_slot_deg(uint8_t slot);   // 槽号→角（越界 -1）

#ifdef __cplusplus
}
#endif

#endif

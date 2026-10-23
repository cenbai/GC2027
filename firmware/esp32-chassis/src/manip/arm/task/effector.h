#ifndef MANIP_ARM_TASK_EFFECTOR_H
#define MANIP_ARM_TASK_EFFECTOR_H

// ── effector：夹爪与车载物料盘的任务动作 ────────────────────────────────
// 职责：把"夹爪开合 / 物料盘选槽"包成语义入口，并判参数合法性。
// 单位：角度一律度（_deg）；槽号无量纲（1..ARM_TRAY_SLOT_COUNT）。
// 依赖：只经 ctrl 的对外面访问机构（ctrl.h）；不 include device.h，不碰 counts/脉宽。
// 禁止：重复器件安全判定（校准/维护态/离线由 ctrl→device 在下发前强制）；
//       把夹爪/物料盘当成轴位姿（那不是 ctrl 的位姿权能）。
//
// 为什么放在 task 而不是 ctrl：ctrl 的权能是轴位姿（三轴一次提交）；夹爪开合与
// 物料盘选槽是任务动作（"夹紧/松开/换到哪个槽"），语义层级更高一层。
//
// 语义约定（量程/槽位角见 config/manip.h 与 device 内部槽位表）：
//   · 夹爪 90° = 张开安全位（爪片退出臂端相机视野），10° = 夹取位；
//     软件角度不等于夹持力，齿轮相位/松紧改变后必须重新逐档试夹。
//   · 物料盘槽号 1..3；本层只认槽号或已标定的槽位角，槽位表在 device 内部。
//   · 转臂不属于末端（有校准闸门与软件上限），走 ctrl_rotate_to_deg。

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// 夹爪：下发目标角（非阻塞；是否走完用 ctrl_servo_busy 查询）。
// false = 角度越 GRIPPER_MIN_DEG..GRIPPER_MAX_DEG，或被器件边界拒绝（未校准/维护态等）。
bool effector_gripper_set_deg(float angle_deg);

// ── 车载物料盘 ──────────────────────────────────────────────────
// 按槽号选槽（1..ARM_TRAY_SLOT_COUNT）；越界拒绝且不下发。false = 槽号非法/被拒。
bool effector_tray_select(uint8_t slot);
// 直接给已标定的槽位角（序列模板里的中间角）。false = 被器件边界拒绝。
bool effector_tray_set_deg(float angle_deg);
// 槽号 → 槽位角（度）；越界返回 -1。
float effector_tray_slot_deg(uint8_t slot);

#ifdef __cplusplus
}
#endif

#endif

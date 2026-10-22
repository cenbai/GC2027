// ── effector：夹爪与车载物料盘的任务动作 ────────────────────────────────
// 职责：把"夹爪开合 / 物料盘选槽"包成语义入口，并判参数合法性。
// 单位：角度一律度（_deg）；槽号无量纲（1..ARM_TRAY_SLOT_COUNT）。
// 依赖：只经 ctrl 的对外面访问机构（ctrl.h）；不 include device.h，不碰 counts/脉宽。
// 禁止：重复器件安全判定（校准/维护态/离线由 ctrl→device 在下发前强制）；
//       把夹爪/物料盘当成轴位姿（那不是 ctrl 的位姿权能）。

#include "manip/arm/task/effector.h"

#include "chassis_config.h"
// 依赖边界：只经 ctrl 的对外面（ctrl.h）访问机构；不得 include device.h——
// 器件层是 ctrl 的私有下游，跨层直连会把树状依赖变成网。
#include "manip/arm/ctrl/ctrl.h"

bool effector_gripper_set_deg(float angle_deg) {
    // 角度合法性是任务参数问题，在这里判；器件边界（校准/维护态/离线）在 ctrl→device 判。
    if (!(angle_deg >= GRIPPER_MIN_DEG && angle_deg <= GRIPPER_MAX_DEG)) return false;
    return ctrl_gripper_set_deg(angle_deg);
}

bool effector_tray_select(uint8_t slot) {
    if (slot < 1 || slot > ARM_TRAY_SLOT_COUNT) return false;
    return ctrl_tray_select(slot);
}
bool effector_tray_set_deg(float angle_deg) { return ctrl_tray_set_deg(angle_deg); }
float effector_tray_slot_deg(uint8_t slot) { return ctrl_tray_slot_deg(slot); }

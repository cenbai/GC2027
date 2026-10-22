// ── effector 实现：末端与车载物料盘的任务动作入口 ────────────────────
// 语义与归属理由见 effector.h。本层只做参数合法性 + 语义命名，
// 器件安全（校准/维护态/离线）由 device 层在真正下发前强制；轴故障锁存只上报不拦。
//
// 夹爪角度语义（量程 180°，见 config/manip.h 与设备层同源注释）：
//   张开 = SERVO_GRIPPER_OPEN_DEG(90°，安全位，退出相机视野)、
//   闭合 = SERVO_GRIPPER_CLOSE_DEG(10°，仅夹取时闭合)。
//   ⚠ 软件角度不等于夹持力：齿轮相位/松紧改变后必须重新逐档试夹。
//   上电必须去张开侧；去闭合会持续堵转。

#include "manip/arm/task/effector.h"

#include "chassis_config.h"
// ⚠ 依赖边界：本模块只经 ctrl 的对外面访问机构（ctrl.h），不得直接 include
//    device.h —— 器件层是 ctrl 的私有下游，跨层直连会把树状依赖变成网（历史问题）。
#include "manip/arm/ctrl/ctrl.h"

bool effector_gripper_open(void)  { return ctrl_gripper_open(); }
bool effector_gripper_close(void) { return ctrl_gripper_close(); }

bool effector_gripper_set_deg(float deg) {
    // 角度合法性在这里判（任务参数问题），器件边界（校准/维护态/离线）在 ctrl → device 判。
    if (!(deg >= GRIPPER_MIN_DEG && deg <= GRIPPER_MAX_DEG)) return false;
    return ctrl_gripper_set_deg(deg);
}

bool effector_tray_select(uint8_t slot) {
    if (slot < 1 || slot > ARM_TRAY_SLOT_COUNT) return false;
    return ctrl_tray_select(slot);
}
bool effector_tray_set_deg(float deg) { return ctrl_tray_set_deg(deg); }
float effector_tray_slot_deg(uint8_t slot) { return ctrl_tray_slot_deg(slot); }

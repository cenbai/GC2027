// ── device_effector：末端执行器（夹爪 / 车载物料盘 / 舵机直控）────────────
// 职责：夹爪开合、物料盘槽位选择/命令角、舵机直控分派的器件层实现。
// 单位：角度一律为舵机命令角（度），槽号 1..ARM_TRAY_SLOT_COUNT 是业务语义；
//       脉宽等驱动细节留给 devices/servo。
// 依赖：devices/servo（驱动）、config/manip.h（槽位角与开度参数）。
// 禁止：本文件不做任务动作编排（那是 task/effector）；转臂那一路不得绕过
//       device_rotate_to_deg 的校准闸门与软件上限。

#include "manip/arm/ctrl/device_internal.h"

#include <Arduino.h>
#include "link/usb_tx.h"

#include "chassis_config.h"
#include "devices/servo/servo.h"

// 物料盘槽位角表：槽号是业务语义，角度是本层实现细节（参数唯一来源 manip.h）。
static const float s_tray_deg[ARM_TRAY_SLOT_COUNT] = {
    TRAY_SLOT1_DEG, TRAY_SLOT2_DEG, TRAY_SLOT3_DEG,
};

// ── 夹爪 ────────────────────────────────────────────────────────
// 角度语义以宏为准：90° = 张开/安全位（且退出相机视野）、10° = 夹取位；
// 上电必须去张开侧，去闭合会持续堵转。齿轮重装/物料变化后必须逐档试夹。
bool device_gripper_set_deg(float deg) { return servo_set_deg(SERVO_GRIPPER, deg); }
bool device_gripper_open(void)  { return device_gripper_set_deg(SERVO_GRIPPER_OPEN_DEG); }
bool device_gripper_close(void) { return device_gripper_set_deg(SERVO_GRIPPER_CLOSE_DEG); }

// ── 车载物料盘 ──────────────────────────────────────────────────
float device_tray_slot_deg(uint8_t slot) {
    if (slot < 1 || slot > ARM_TRAY_SLOT_COUNT) return -1.0f;
    return s_tray_deg[slot - 1];
}

bool device_tray_select(uint8_t slot) {
    const float deg = device_tray_slot_deg(slot);
    return deg >= 0.0f && servo_set_deg(SERVO_TRAY, deg);
}

// 直接给命令角：与 device_tray_select 的区别只是"不经槽号表"。
// 序列模板里的槽位角本来就是这批已标定的角度，走这条避免再建一份槽号映射。
bool device_tray_set_deg(float deg) { return servo_set_deg(SERVO_TRAY, deg); }

// ── 舵机直控（0x21 调试通道）─────────────────────────────────────
// 只认本 arm 域的三路（转臂 / 物料盘 / 夹爪）；雷达收放归 mast 子系统。
// 转臂必须走 device_rotate_to_deg（校准闸门 + 软件上限），不得绕过。
bool device_servo_set_deg(uint8_t servo_id, float deg) {
    switch (servo_id) {
    case ARM_SERVO_ROTATE:  return device_rotate_to_deg(deg);
    case ARM_SERVO_GRIPPER: return device_gripper_set_deg(deg);
    case ARM_SERVO_TRAY:    return device_tray_set_deg(deg);
    default:                return false;
    }
}

bool device_servo_busy(uint8_t servo_id) {
    return servo_id < ARM_SERVO_COUNT && servo_busy((servo_id_t)servo_id);
}

// ── device 实现：机构语义 ↔ 协议单位的唯一转换点 ─────────────────────
// 迁移期说明：底层仍复用已验证的旧臂实现（arm_move / arm_servo_velocity /
// arm_rot_set_deg）与通用舵机驱动，本层只做"命名 + 单位 + 状态缓存"三件事，
// 不改变任何运动判据、限速或安全兜底（那些仍由旧 arm 层持有）。

#include "manip/arm/ctrl/device.h"

#include "manip/arm/arm_types.h"
#include "manip/arm.h"          // 迁移后端：旧臂实现（目标点/连续速度/置零）
#include "manip/tray.h"         // 槽位角表（车载物料盘）
#include "devices/servo/servo.h"
#include "chassis_config.h"     // ARM_*_COUNTS_PER_MM / ARM_MOVE_RPM / 舵机角宏
#include <math.h>

// 器件状态缓存：device_tick / get_state 时刷新，供 ctrl 与 safe 使用。
static arm_state_t s_state = {};

// ── 单位换算（本层唯一允许出现 counts 的地方）────────────────────────
// 对外是 mm，对内是编码器计数（65536/圈，= 0x36 回读单位）。
// 不要在这里引入"命令脉冲"（3200/圈）：那是下发 0xFD 位置命令时的单位，
//    两者差 20.48 倍，混用会直接把行程放大或缩小一个量级。
static inline int32_t lower_counts(float mm) {
    return (int32_t)lroundf(mm * ARM_LIFT_COUNTS_PER_MM);
}
static inline int32_t retract_counts(float mm) {
    return (int32_t)lroundf(mm * ARM_EXTEND_COUNTS_PER_MM);
}

// ── 状态刷新 ────────────────────────────────────────────────────
// commanded_pose 取"最近目标"，measured_pose 取"最近回读"；
// 转臂两处都只能是命令角（该路无位置反馈）。
static void refresh(void) {
    s_state.commanded_pose.lower_mm       = arm_get_target(ARM_AXIS_LIFT) / ARM_LIFT_COUNTS_PER_MM;
    s_state.commanded_pose.retract_mm     = arm_get_target(ARM_AXIS_EXTEND) / ARM_EXTEND_COUNTS_PER_MM;
    s_state.commanded_pose.rotate_cmd_deg = arm_rot_command_deg();

    s_state.measured_pose.lower_mm        = arm_get_pos_mm(ARM_AXIS_LIFT);
    s_state.measured_pose.retract_mm      = arm_get_pos_mm(ARM_AXIS_EXTEND);
    s_state.measured_pose.rotate_cmd_deg  = arm_rot_command_deg();

    s_state.lower_feedback_valid   = arm_axis_present(ARM_AXIS_LIFT);
    s_state.retract_feedback_valid = arm_axis_present(ARM_AXIS_EXTEND);
    // 舵机从未出过命令时命令角为 -1（未知）⇒ 视为无有效命令角。
    s_state.rotate_command_valid   = s_state.commanded_pose.rotate_cmd_deg >= 0.0f;

    s_state.rotate_busy            = arm_rot_busy();
    s_state.lower_busy             = arm_axis_busy(ARM_AXIS_LIFT);
    s_state.retract_busy           = arm_axis_busy(ARM_AXIS_EXTEND);
    s_state.lower_present          = arm_axis_present(ARM_AXIS_LIFT);
    s_state.retract_present        = arm_axis_present(ARM_AXIS_EXTEND);
    s_state.lower_fault            = arm_axis_failed(ARM_AXIS_LIFT);
    s_state.retract_fault          = arm_axis_failed(ARM_AXIS_EXTEND);
    s_state.calibrated             = arm_is_calibrated();
    s_state.released               = arm_is_released();
}

bool arm_next_device_init(void) {
    refresh();
    return true;
}

void arm_next_device_tick(void) {
    refresh();
}

// CAN 事件已由旧 arm 层消费（位置跟踪/故障锁存）；本层只需在事件后刷新缓存，
// 让紧随其后的 safe 校验看到最新在线/故障位。
void arm_next_device_handle_zdt_event(const zdt_event_t *event) {
    (void)event;
    refresh();
}

// ── 绝对目标 ────────────────────────────────────────────────────
// 三轴都走旧臂的绝对目标闭环：越限由 arm_move/servo_begin 拒绝（不钳位），
// 未校准/离线/停止未 ACK 同样在那里被拒。
bool arm_next_device_lower_to_mm(float mm) {
    return arm_move(ARM_AXIS_LIFT, lower_counts(mm), ARM_MOVE_RPM);
}
bool arm_next_device_retract_to_mm(float mm) {
    return arm_move(ARM_AXIS_EXTEND, retract_counts(mm), ARM_MOVE_RPM);
}
bool arm_next_device_rotate_to_deg(float deg) {
    return arm_rot_set_deg(deg);
}

// ── 连续速度 ────────────────────────────────────────────────────
bool arm_next_device_lower_velocity(float mm_s) {
    return arm_servo_velocity(ARM_AXIS_LIFT, mm_s);
}
bool arm_next_device_retract_velocity(float mm_s) {
    return arm_servo_velocity(ARM_AXIS_EXTEND, mm_s);
}
bool arm_next_device_release_lower_velocity(void) {
    arm_servo_release(ARM_AXIS_LIFT);
    return true;
}
bool arm_next_device_release_retract_velocity(void) {
    arm_servo_release(ARM_AXIS_EXTEND);
    return true;
}

// ── 末端与物料盘 ────────────────────────────────────────────────
// ⚠ 夹爪角度语义（2026-10-10 齿轮重装后）：0°=闭合、60°=张开；
//   上电必须去张开侧，去闭合会持续堵转（见 config/manip.h）。
bool arm_next_device_gripper_open(void) {
    return servo_set_deg(SERVO_GRIPPER, SERVO_GRIPPER_OPEN_DEG);
}
bool arm_next_device_gripper_close(void) {
    return servo_set_deg(SERVO_GRIPPER, SERVO_GRIPPER_CLOSE_DEG);
}

// 槽号 → 角度由 tray 槽位表负责；越界槽号 tray_slot_deg 返回 -1，
// 这里不再对舵机下发，避免把非法槽号映射成某个具体角度。
bool arm_next_device_tray_select(uint8_t slot) {
    const float deg = tray_slot_deg(slot);
    return deg >= 0.0f && servo_set_deg(SERVO_TRAY, deg);
}

bool arm_next_device_stop_all(void) {
    arm_stop_all();
    return true;
}

bool arm_next_device_get_state(arm_state_t *out) {
    refresh();
    if (out) *out = s_state;
    return true;
}

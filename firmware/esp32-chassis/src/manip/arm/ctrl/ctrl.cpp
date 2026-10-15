// ── ctrl 实现：安全校验 → 器件下发 → 状态跟踪 ────────────────────────
// 本层刻意保持"薄"：不做阶段编排、不做视觉解释、不做单位换算。
// 单位换算的唯一落点在 device.cpp，视觉换算的唯一落点在 align。

#include "manip/arm/ctrl/ctrl.h"
#include "manip/arm/ctrl/device.h"

static arm_next_ctrl_status_t s = {};

bool arm_next_ctrl_init(void) {
    s.state = CTRL_IDLE;
    arm_next_device_init();
    return true;
}

void arm_next_ctrl_tick(void) {
    arm_next_device_tick();
    arm_next_device_get_state(&s.arm_state);

    // MOVING → HOLDING 的判据是"三轴都不再忙"。
    // 注意 busy 含"停止未 ACK"：轴未确认停止前不算到位（与旧实现口径一致，
    // 否则会出现"软件说到位了、其实还在动"的假到位）。
    if (s.state == CTRL_MOVING &&
        !s.arm_state.lower_busy && !s.arm_state.retract_busy && !s.arm_state.rotate_busy) {
        s.state = CTRL_HOLDING;
    }
}

bool arm_next_ctrl_pose_start(const arm_pose_t *pose) {
    if (!pose) return false;

    // 先取一份状态快照做安全校验（device_get_state 会刷新，避免用陈旧在线/故障位）。
    arm_state_t st;
    arm_safe_error_t err;
    arm_next_device_get_state(&st);
    if (!arm_next_safe_validate_pose(pose, &st, &err)) {
        s.error = err;
        s.state = CTRL_FAILED;
        return false;
    }

    // 三轴按 升降 → 伸缩 → 转臂 顺序下发，&& 短路：任一轴被拒即不再动后面的轴，
    // 避免"半条命令"把机构留在未知构型。轴级拒绝原因由 device/旧 arm 层打印。
    const bool ok = arm_next_device_lower_to_mm(pose->lower_mm)
                 && arm_next_device_retract_to_mm(pose->retract_mm)
                 && arm_next_device_rotate_to_deg(pose->rotate_cmd_deg);
    if (ok) {
        s.target_pose = *pose;
        s.state = CTRL_MOVING;
        s.error = ARM_SAFE_OK;
    } else {
        s.state = CTRL_FAILED;
    }
    return ok;
}

bool arm_next_ctrl_pose_busy(void) {
    return s.state == CTRL_MOVING || s.state == CTRL_STOPPING;
}

bool arm_next_ctrl_pose_get_status(arm_next_ctrl_status_t *out) {
    arm_next_device_get_state(&s.arm_state);
    if (out) *out = s;
    return true;
}

// ── 单轴绝对目标 ────────────────────────────────────────────────
// 只改一维，另外两维沿用 s.target_pose（首次调用时是零值 ⇒ 会被安全校验挡下，
// 这是刻意的：不给完整基准就不允许单轴乱走）。
bool arm_next_ctrl_lower_to_mm(float v) {
    arm_pose_t p = s.target_pose;
    p.lower_mm = v;
    return arm_next_ctrl_pose_start(&p);
}

bool arm_next_ctrl_retract_to_mm(float v) {
    arm_pose_t p = s.target_pose;
    p.retract_mm = v;
    return arm_next_ctrl_pose_start(&p);
}

bool arm_next_ctrl_rotate_to_deg(float v) {
    arm_pose_t p = s.target_pose;
    p.rotate_cmd_deg = v;
    return arm_next_ctrl_pose_start(&p);
}

// ── 相对动作 ────────────────────────────────────────────────────
bool arm_next_ctrl_lower_by_mm(float delta_mm) {
    arm_state_t st;
    arm_next_device_get_state(&st);
    return arm_next_ctrl_lower_to_mm(st.measured_pose.lower_mm + delta_mm);
}

bool arm_next_ctrl_raise_by_mm(float delta_mm) {
    arm_state_t st;
    arm_next_device_get_state(&st);
    return arm_next_ctrl_lower_to_mm(st.measured_pose.lower_mm - delta_mm);
}

bool arm_next_ctrl_retract_by_mm(float delta_mm) {
    arm_state_t st;
    arm_next_device_get_state(&st);
    return arm_next_ctrl_retract_to_mm(st.measured_pose.retract_mm + delta_mm);
}

bool arm_next_ctrl_extend_by_mm(float delta_mm) {
    arm_state_t st;
    arm_next_device_get_state(&st);
    return arm_next_ctrl_retract_to_mm(st.measured_pose.retract_mm - delta_mm);
}

// ── 末端与物料盘 ────────────────────────────────────────────────
// 这三条各自过一遍 safe 的局部条件（未校准/离线/故障/维护态一律拒绝），
// 但不动轴目标，因此不影响 s.target_pose。
bool arm_next_ctrl_gripper_open(void) {
    arm_state_t st;
    arm_next_device_get_state(&st);
    arm_safe_error_t err;
    if (!arm_next_safe_validate_gripper(false, &st, &err)) {
        s.error = err;
        return false;
    }
    return arm_next_device_gripper_open();
}

bool arm_next_ctrl_gripper_close(void) {
    arm_state_t st;
    arm_next_device_get_state(&st);
    arm_safe_error_t err;
    if (!arm_next_safe_validate_gripper(true, &st, &err)) {
        s.error = err;
        return false;
    }
    return arm_next_device_gripper_close();
}

bool arm_next_ctrl_tray_select(uint8_t slot) {
    arm_state_t st;
    arm_next_device_get_state(&st);
    arm_safe_error_t err;
    if (!arm_next_safe_validate_tray(slot, &st, &err)) {
        s.error = err;
        return false;
    }
    return arm_next_device_tray_select(slot);
}

bool arm_next_ctrl_stop(void) {
    s.state = CTRL_STOPPING;
    const bool ok = arm_next_device_stop_all();
    // 停止是安全动作：即使 stop_all 报告失败也切到 HOLDING/FAILED，
    // 由轴级"停止未 ACK ⇒ busy"继续兜住，不让上层误以为还能发新运动。
    s.state = ok ? CTRL_HOLDING : CTRL_FAILED;
    return ok;
}

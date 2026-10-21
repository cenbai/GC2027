// ── ctrl：准入判定 → 器件下发 → 状态跟踪 ────────────────────────────
// 本层刻意保持"薄"：不做阶段编排、不做视觉解释、不做单位换算。
// 单位换算的唯一落点在 device，视觉换算的唯一落点在 align。

#include "manip/arm/ctrl/ctrl.h"

#include "manip/arm/ctrl/device.h"
#include "manip/arm/ctrl/device_internal.h"   // 闭环推进（device_servo_tick）
#include "manip/arm/ctrl/safe_geometry.h"     // 几何地图（本层私有，不外露）
#include "chassis_config.h"                   // GRIPPER_MIN/MAX_DEG 等参数范围宏
// ⚠ 依赖边界（树状，不得越层）：本目录内的 safe_geometry 是**私有**实现细节，
//   只允许 ctrl/ 内部包含；外部模块一律只能经 ctrl.h。ctrl 对外只有 ctrl.h 一个面。


static ctrl_status_t s = {};

bool ctrl_init(void) {
    s.state = CTRL_IDLE;
    s.error = ARM_SAFE_OK;
    return device_init();
}

void ctrl_tick(void) {
    // 顺序：先器件巡检（内部按 ARM_POLL_MS 节流：位置/状态回读喂心跳 + 离线判定），
    // 再推闭环（内部按 20ms 节流：含停止补发）。两者都幂等，可被下层重复调用。
    device_tick();
    device_servo_tick();
    if (s.state == CTRL_MOVING) {
        arm_state_t st;
        device_get_state(&st);
        // 到位判据是"三轴都不再忙"。busy 含"停止未 ACK"：轴未确认停止前不算到位，
        // 否则会出现"软件说到位了、其实还在动"的假到位。
        if (!st.lower_busy && !st.retract_busy && !st.rotate_busy) s.state = CTRL_HOLDING;
    }
}

void ctrl_handle_zdt_event(const zdt_event_t *event) {
    device_handle_zdt_event(event);
}

// ── 几何安全查询：ctrl 对外唯一的安全判据入口（内部走私有 safe_geometry）──
// 语义见 ctrl.h 声明处。返回原因文本便于上层如实打印，不静默放行。
bool ctrl_geometry_ok(float lower_mm, float retract_mm, float rotate_cmd_deg,
                      const char **reason) {
    arm_geo_result_t why = ARM_GEO_OK;
    if (safe_geometry_check_pose(lower_mm, retract_mm, rotate_cmd_deg, &why)) return true;
    if (reason) {
        *reason = (why == ARM_GEO_SWEEP_ENVELOPE)
                      ? "收回读数超出该转臂角的安全包络（末端进入底盘投影区）"
                      : "下降深度超过该构型上限（底盘投影内 72mm / 底盘外 170mm）";
    }
    return false;
}

bool ctrl_sweep_geometry_ok(float lower_mm, float retract_mm,
                            float psi_lo, float psi_hi, const char **reason) {
    // ① 固定半径扫掠：先按区间最紧点判包络（r <= 该区间最小实测包络）。
    const float rm = safe_geometry_envelope_over_range(psi_lo, psi_hi);
    if (rm > 0.0f && retract_mm > rm) {
        if (reason) *reason = "扫描半径超出该区间最紧安全包络";
        return false;
    }
    // ② 两端构型各过一次地图（深度分档 + 端点包络）。
    arm_geo_result_t why = ARM_GEO_OK;
    if (!safe_geometry_check_pose(lower_mm, retract_mm, psi_lo, &why) ||
        !safe_geometry_check_pose(lower_mm, retract_mm, psi_hi, &why)) {
        if (reason) {
            *reason = (why == ARM_GEO_SWEEP_ENVELOPE)
                          ? "扫掠端点超出安全包络"
                          : "扫描高度超过该构型允许的下降深度";
        }
        return false;
    }
    return true;
}

bool ctrl_pose_start(const arm_pose_t *pose) {
    if (!pose) return false;

    // 准入判定：整条位姿一次判完。任一维不通过就完全不发命令，
    // 避免"升降已下发、伸缩被拒"这种半条命令把机构留在未知构型。
    arm_state_t st;
    device_get_state(&st);
    arm_safe_error_t err = ARM_SAFE_OK;
    (void)st;
    // 下发预检（device 层）：器件安全 + 单轴范围 + 组合时序 + 几何安全地图一次判完。
    if (!device_check_pose(pose, &err)) {
        s.error = err;
        s.state = CTRL_FAILED;
        return false;
    }

    // 三轴下发顺序：升降 → 伸缩 → 转臂。器件层各自还会做校准/行程/离线的边界强判
    // （那是机械安全的最终落点，与上面的准入判定互补，不是重复）。
    const bool ok = device_lower_to_mm(pose->lower_mm)
                 && device_retract_to_mm(pose->retract_mm)
                 && device_rotate_to_deg(pose->rotate_cmd_deg);
    if (!ok) device_stop_all();  // 任何下发失败都不得留下半条继续运行的目标
    if (ok) {
        s.target_pose = *pose;
        s.state = CTRL_MOVING;
        s.error = ARM_SAFE_OK;
    } else {
        s.state = CTRL_FAILED;
    }
    return ok;
}

bool ctrl_pose_busy(void) {
    return s.state == CTRL_MOVING || s.state == CTRL_STOPPING;
}

bool ctrl_pose_get_status(ctrl_status_t *out) {
    device_get_state(&s.arm_state);
    if (out) *out = s;
    return true;
}

// ── 单轴绝对目标 ────────────────────────────────────────────────
// 语义：**只动这一根轴**，其余轴一概不下发。这是分阶段控制器（扫描逐度转臂、
// 对中先摆构型再修）需要的能力：三轴各自闭环、互不打断，已经在下发中的轴
// 不会被"顺手重发"顶掉（器件层对进行中的闭环会拒绝新命令，重发即失败）。
// 需要"三轴作为一次意图一起提交"用 ctrl_pose_start。
bool ctrl_lower_to_mm(float lower_mm, arm_settle_t settle) {
    arm_state_t st;
    device_get_state(&st);
    arm_safe_error_t err = ARM_SAFE_OK;
    if (!device_check_lower(lower_mm, &err)) {
        s.error = err;
        s.state = CTRL_FAILED;
        return false;
    }
    const bool ok = device_lower_to_mm(lower_mm, settle);
    if (ok) {
        s.target_pose.lower_mm = lower_mm;
        s.state = CTRL_MOVING;
        s.error = ARM_SAFE_OK;
    } else {
        s.state = CTRL_FAILED;
    }
    return ok;
}

bool ctrl_retract_to_mm(float retract_mm, arm_settle_t settle) {
    arm_state_t st;
    device_get_state(&st);
    arm_safe_error_t err = ARM_SAFE_OK;
    if (!device_check_retract(retract_mm, &err)) {
        s.error = err;
        s.state = CTRL_FAILED;
        return false;
    }
    const bool ok = device_retract_to_mm(retract_mm, settle);
    if (ok) {
        s.target_pose.retract_mm = retract_mm;
        s.state = CTRL_MOVING;
        s.error = ARM_SAFE_OK;
    } else {
        s.state = CTRL_FAILED;
    }
    return ok;
}

// ── 位置模式（阶段 0 A/B 测量）────────────────────────────────────
// 准入与几何判据**复用**同一批 device_check_*，不新写任何判据：
// 若这里另立一套，A/B 对比就会混进判据差异，测不出逼近层本身的差别。
bool ctrl_lower_to_mm_pos(float lower_mm, uint16_t rpm, arm_settle_t settle) {
    arm_state_t st;
    device_get_state(&st);
    arm_safe_error_t err = ARM_SAFE_OK;
    if (!device_check_lower(lower_mm, &err)) {
        s.error = err;
        s.state = CTRL_FAILED;
        return false;
    }
    const bool ok = device_lower_to_mm_pos(lower_mm, rpm, settle);
    if (ok) {
        s.target_pose.lower_mm = lower_mm;
        s.state = CTRL_MOVING;
        s.error = ARM_SAFE_OK;
    } else {
        s.state = CTRL_FAILED;
    }
    return ok;
}

bool ctrl_retract_to_mm_pos(float retract_mm, uint16_t rpm, arm_settle_t settle) {
    arm_state_t st;
    device_get_state(&st);
    arm_safe_error_t err = ARM_SAFE_OK;
    if (!device_check_retract(retract_mm, &err)) {
        s.error = err;
        s.state = CTRL_FAILED;
        return false;
    }
    const bool ok = device_retract_to_mm_pos(retract_mm, rpm, settle);
    if (ok) {
        s.target_pose.retract_mm = retract_mm;
        s.state = CTRL_MOVING;
        s.error = ARM_SAFE_OK;
    } else {
        s.state = CTRL_FAILED;
    }
    return ok;
}

bool ctrl_rotate_to_deg(float rotate_cmd_deg) {
    arm_state_t st;
    device_get_state(&st);
    arm_safe_error_t err = ARM_SAFE_OK;
    if (!device_check_rotate(rotate_cmd_deg, &err)) {
        s.error = err;
        s.state = CTRL_FAILED;
        return false;
    }
    const bool ok = device_rotate_to_deg(rotate_cmd_deg);
    if (ok) {
        s.target_pose.rotate_cmd_deg = rotate_cmd_deg;
        s.state = CTRL_MOVING;
        s.error = ARM_SAFE_OK;
    } else {
        s.state = CTRL_FAILED;
    }
    return ok;
}

// ── 相对动作 ────────────────────────────────────────────────────
bool ctrl_lower_by_mm(float delta_mm) {
    arm_state_t st;
    device_get_state(&st);
    return ctrl_lower_to_mm(st.measured_pose.lower_mm + delta_mm);
}
bool ctrl_raise_by_mm(float delta_mm) {
    arm_state_t st;
    device_get_state(&st);
    return ctrl_lower_to_mm(st.measured_pose.lower_mm - delta_mm);
}
bool ctrl_retract_by_mm(float delta_mm) {
    arm_state_t st;
    device_get_state(&st);
    return ctrl_retract_to_mm(st.measured_pose.retract_mm + delta_mm);
}
bool ctrl_extend_by_mm(float delta_mm) {
    arm_state_t st;
    device_get_state(&st);
    return ctrl_retract_to_mm(st.measured_pose.retract_mm - delta_mm);
}

// ── 连续速度 ────────────────────────────────────────────────────
bool ctrl_lower_velocity(float mm_s)   { return device_lower_velocity(mm_s); }
bool ctrl_retract_velocity(float mm_s) { return device_retract_velocity(mm_s); }
bool ctrl_velocity_active(uint8_t axis) {
    // 连续速度模式没有目标位置，轴是否"在动"要用闭环的 vel_mode 判，
    // 不能用 busy（busy 含目标位置闭环与停止未 ACK）。视觉闭环收尾判据用它。
    return axis < ARM_AXIS_COUNT ? device_axis_velocity_active(axis) : false;
}
void ctrl_release_lower_velocity(void)   { device_release_lower_velocity(); }
void ctrl_release_retract_velocity(void) { device_release_retract_velocity(); }
void ctrl_release_velocities(void) {
    device_release_retract_velocity();
    device_release_lower_velocity();
}

// ── 末端与物料盘 ────────────────────────────────────────────────
// 语义编排（"夹紧/松开/换槽"）在 task/effector；本层只提供**机构入口**：
// 参数合法性在这里判，器件细节（槽位角表、脉宽、校准闸门）仍留在 device。
// 这样 effector 不必跨层直连 device，"ctrl 是唯一机构入口"的边界得以保持。
bool ctrl_gripper_open(void)  { return device_gripper_open(); }
bool ctrl_gripper_close(void) { return device_gripper_close(); }
bool ctrl_gripper_set_deg(float deg) {
    if (!(deg >= GRIPPER_MIN_DEG && deg <= GRIPPER_MAX_DEG)) return false;
    return device_gripper_set_deg(deg);
}
bool ctrl_tray_select(uint8_t slot) {
    if (slot < 1 || slot > ARM_TRAY_SLOT_COUNT) return false;
    return device_tray_select(slot);
}
bool ctrl_tray_set_deg(float deg) { return device_tray_set_deg(deg); }
float ctrl_tray_slot_deg(uint8_t slot) { return device_tray_slot_deg(slot); }

bool ctrl_servo_busy(uint8_t servo_id) { return device_servo_busy(servo_id); }

// 舵机直控（0x21 调试通道）：经 device 按 arm_servo_id_t 分派，
// 转臂那一路必然过校准闸门与软件上限（与 ctrl_rotate_to_deg 同一条路径）。
bool ctrl_servo_set_deg(uint8_t servo_id, float deg) {
    return device_servo_set_deg(servo_id, deg);
}

// ── 转臂只读 ────────────────────────────────────────────────────
float ctrl_rotate_command_deg(void)   { return device_rotate_command_deg(); }
float ctrl_rotate_quantized_deg(float deg) { return device_rotate_quantized_deg(deg); }
bool  ctrl_rotate_busy(void)          { return device_rotate_busy(); }

// ── 轴只读 ──────────────────────────────────────────────────────
int32_t ctrl_axis_counts(uint8_t axis)  { return device_axis_counts(axis); }
float   ctrl_axis_mm(uint8_t axis)      { return device_axis_mm(axis); }
bool    ctrl_axis_present(uint8_t axis) { return device_axis_present(axis); }
bool    ctrl_axis_busy(uint8_t axis)    { return device_axis_busy(axis); }
bool    ctrl_axis_failed(uint8_t axis)  { return device_axis_failed(axis); }

// ── 校准、维护态与总状态 ────────────────────────────────────────
bool ctrl_calibrate(arm_calib_result_t *out) { return device_calibrate(out); }
bool ctrl_set_released(bool released)        { return device_set_released(released); }
bool ctrl_is_released(void)                  { return device_is_released(); }
// 台架实测：软限位全旁路（透传 device；RAM 开关，复位恢复默认）。
bool ctrl_set_soft_limit_bypass(bool on)     { return device_set_soft_limit_bypass(on); }
bool ctrl_soft_limit_bypassed(void)          { return device_soft_limit_bypassed(); }
bool ctrl_is_calibrated(void)                { return device_is_calibrated(); }
bool ctrl_is_present(void)                   { return device_is_present(); }
bool ctrl_is_busy(void)                      { return device_is_busy(); }
bool ctrl_is_faulted(void) {
    return device_axis_failed(ARM_AXIS_LIFT) || device_axis_failed(ARM_AXIS_EXTEND);
}
// 显式清除（0x3B）。本层只转发：判据与日志都在 device（有轴未停/停止未确认/
// 轴离线一律拒绝），这样"哪些锁存能清"只有一处口径，不会和 device 分叉。
bool ctrl_fault_clear(bool force) { return device_fault_clear(force); }
bool ctrl_get_arm_state(arm_state_t *out)    { return device_get_state(out); }

bool ctrl_stop(void) {
    s.state = CTRL_STOPPING;
    const bool ok = device_stop_all();
    // 停止是安全动作：即使 stop_all 报告失败也切到 HOLDING/FAILED，
    // 由"停止未 ACK ⇒ busy"继续兜住，不让上层误以为还能发新运动。
    s.state = ok ? CTRL_HOLDING : CTRL_FAILED;
    return ok;
}

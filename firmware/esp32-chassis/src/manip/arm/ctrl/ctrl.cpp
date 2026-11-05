// ── ctrl：准入判定 → 器件下发 → 几何查询（薄层，不含控制律）───────────────
// 职责：① 位姿/单轴/相对/连续速度等运动入口；② 几何安全查询（对外唯一判据入口）；
//       ③ 末端与只读遥测的转发；④ 创建并驱动独立控制拍任务。
// 单位：全部对外 mm / 度 / mm/s；counts 与 rpm 只在本层之下出现。
// 依赖：device（器件边界，私有头）、safe_geometry（几何地图，私有头）。
//       本头不 include 它们，外部只能经 ctrl.h。
// 禁止：本层不做阶段编排（align/task/chain 的职责）、不做视觉换算、不维护控制状态机；
//       不为任何"运行时兜底"新增状态（安全由结构与判据位置保证）。

#include "manip/arm/ctrl/ctrl.h"

#include <Arduino.h>
#include "link/usb_tx.h"

#include "manip/arm/ctrl/device.h"
#include "manip/arm/ctrl/device_internal.h"   // 控制拍入口（device_tick/device_servo_tick）
#include "manip/arm/ctrl/safe_geometry.h"     // 几何地图（本层私有，不外露）
#include "chassis_config.h"                   // GRIPPER_MIN/MAX_DEG 等参数范围宏

// ── 控制拍：独立 FreeRTOS 任务 ─────────────────────────────────────
// 为什么独立：命令任务会阻塞执行动作（等视觉帧、等整条取放序列），20ms 轴闭环
// 不能跟着停。任务结构照底盘 2ms 控制任务（xTaskCreatePinnedToCore + vTaskDelayUntil）。
// 一拍 = 器件巡检（按 ARM_POLL_MS 内部节流）+ 轴闭环推进（按 ARM_SERVO_TICK_MS
// 内部节流并下发待发帧）。两个内部函数都幂等，重复调用无害。
void ctrl_control_step(void) {
    device_tick();
    device_servo_tick();
}

static void ctrl_control_task(void *arg) {
    (void)arg;
    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        ctrl_control_step();
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(ARM_CTRL_TASK_PERIOD_MS));
    }
}

static bool s_task_started = false;

bool ctrl_init(void) {
    // 器件初始化先于控制拍任务：心跳保护写入/首轮回读期间不能有第二个上下文读总线。
    const bool hw_ok = device_init();
    if (!s_task_started) {
        s_task_started =
            xTaskCreatePinnedToCore(ctrl_control_task, "arm_ctrl", ARM_CTRL_TASK_STACK_BYTES,
                                    NULL, ARM_CTRL_TASK_PRIORITY, NULL,
                                    ARM_CTRL_TASK_CORE) == pdPASS;
        if (!s_task_started) LOG.println("[A!] 控制拍任务创建失败（闭环不会推进）");
    }
    return hw_ok && s_task_started;
}

void ctrl_handle_zdt_event(const zdt_event_t *event) {
    device_handle_zdt_event(event);
}

// ── 几何安全查询：ctrl 对外唯一的安全判据入口（内部走私有 safe_geometry）──
// 返回原因文本便于上层如实打印，不静默放行。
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

// ── 绝对目标位姿：一次提交三轴（全有或全无）──────────────────────
bool ctrl_pose_start(const arm_pose_t *pose) {
    if (!pose) return false;
    // 准入判定：整条位姿一次判完；任一维不通过就完全不发命令，
    // 避免"升降已下发、伸缩被拒"这种半条命令把机构留在未知构型。
    arm_safe_error_t err = ARM_SAFE_OK;
    if (!device_check_pose(pose, &err)) return false;

    // 三轴下发顺序：升降 → 伸缩 → 转臂。器件层各自还会做边界强判（校准/行程/离线），
    // 与上面的准入判定互补，不是重复。
    if (!(device_lower_to_mm(pose->lower_mm) &&
          device_retract_to_mm(pose->retract_mm) &&
          device_rotate_to_deg(pose->rotate_cmd_deg))) {
        // 任一维下发失败：把已接受的那一维停掉，不留半条命令在跑。
        device_stop_all();
        return false;
    }
    return true;
}

// 同 ctrl_pose_start，但升降/伸缩走**位置模式**（0xFD，交给驱动器内部规划器）。
// 位置模式把速度闭环的收尾（20ms 拍量化 + rpm 整数化 + 回读滞后 + 提前收速带）从
// 实测"升降固定 460ms / 伸缩固定 371ms"压到 176ms / 251ms，落点也更准
// （残差 0.36/1.28mm vs 0.82/2.33mm）。采信依据：链式取放两轴 n=10 轮 result=0，
// 以及 docs/实测/2026-10-31-臂指令冗余削减与限速上调实测.md（整链 18.1s vs 19.1~20.6s）。
bool ctrl_pose_start_pos(const arm_pose_t *pose, uint16_t rpm, arm_settle_t settle) {
    if (!pose) return false;
    arm_safe_error_t err = ARM_SAFE_OK;
    if (!device_check_pose(pose, &err)) return false;
    if (!(device_lower_to_mm_pos(pose->lower_mm, rpm, settle) &&
          device_retract_to_mm_pos(pose->retract_mm, rpm, settle) &&
          device_rotate_to_deg(pose->rotate_cmd_deg))) {
        device_stop_all();
        return false;
    }
    return true;
}

// ── 单轴绝对目标（只动这一根轴，其余轴不下发）────────────────────
// 语义：三轴各自闭环、互不打断；已在下发中的轴不会被"顺手重发"顶掉
// （器件层对进行中的闭环会拒绝新命令）。准入与拒绝原因由 device 在内部判并打印。
bool ctrl_lower_to_mm(float lower_mm, arm_settle_t settle) {
    return device_lower_to_mm(lower_mm, settle);
}
bool ctrl_retract_to_mm(float retract_mm, arm_settle_t settle) {
    return device_retract_to_mm(retract_mm, settle);
}
bool ctrl_lower_to_mm_pos(float lower_mm, uint16_t rpm, arm_settle_t settle) {
    return device_lower_to_mm_pos(lower_mm, rpm, settle);
}
bool ctrl_retract_to_mm_pos(float retract_mm, uint16_t rpm, arm_settle_t settle) {
    return device_retract_to_mm_pos(retract_mm, rpm, settle);
}
bool ctrl_rotate_to_deg(float rotate_cmd_deg) {
    arm_safe_error_t err = ARM_SAFE_OK;
    if (!device_check_rotate(rotate_cmd_deg, &err)) return false;
    return device_rotate_to_deg(rotate_cmd_deg);
}

// ── 相对动作：基准取【实测位置】────────────────────────────────────
// 连续相对动作必须逐步累积真实位移，否则一次失败会让后续动作叠在错误基准上。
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

// ── 连续速度（视觉闭环专用）─────────────────────────────────────
bool ctrl_lower_velocity(float mm_s)   { return device_lower_velocity(mm_s); }
bool ctrl_retract_velocity(float mm_s) { return device_retract_velocity(mm_s); }
bool ctrl_velocity_active(uint8_t axis) {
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
    // 两道判据必须分开：GRIPPER_MAX_DEG(180) 是脉宽映射量程，GRIPPER_SOFT_MAX_DEG(95) 是
    // 命令安全上限（舵机能转 180，但不许顶到那头）。越限**拒绝**、不静默钳位。
    if (!(deg >= GRIPPER_MIN_DEG && deg <= GRIPPER_MAX_DEG)) return false;
    if (deg > GRIPPER_SOFT_MAX_DEG) return false;
    return device_gripper_set_deg(deg);
}
bool ctrl_tray_select(uint8_t slot) {
    if (slot < 1 || slot > ARM_TRAY_SLOT_COUNT) return false;
    return device_tray_select(slot);
}
bool ctrl_tray_set_deg(float deg) { return device_tray_set_deg(deg); }
float ctrl_tray_slot_deg(uint8_t slot) { return device_tray_slot_deg(slot); }

bool ctrl_servo_busy(uint8_t servo_id) { return device_servo_busy(servo_id); }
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
bool ctrl_set_soft_limit_bypass(bool on)     { return device_set_soft_limit_bypass(on); }
bool ctrl_soft_limit_bypassed(void)          { return device_soft_limit_bypassed(); }
bool ctrl_is_calibrated(void)                { return device_is_calibrated(); }
bool ctrl_is_present(void)                   { return device_is_present(); }
bool ctrl_wait_present(uint32_t timeout_ms) {
    const uint32_t t0 = millis();
    while (!device_is_present()) {
        if (ctrl_stop_requested()) return false;
        if ((uint32_t)(millis() - t0) >= timeout_ms) return false;
        delay(2);   // 让出命令任务：控制拍与 200ms 巡检照常跑，恢复由巡检置回 present
    }
    return true;
}
bool ctrl_is_busy(void)                      { return device_is_busy(); }
bool ctrl_get_arm_state(arm_state_t *out)    { return device_get_state(out); }

// ── 中止请求（0x02 STOP 语义；可由 USB RX 任务上下文直接调用）──────────
// 完整校准是同步阻塞（最长 ~90s），只有这个标志能让它在 1 个采样周期内退出；
// 设计为"只置位、不做事"：不改闭环状态、不发帧，收尾由命令任务负责。
void ctrl_request_abort(void) {
    s_soft_home_abort = true;
}

// ── 0x02 STOP 请求位（唯一来源；见 ctrl.h 的说明）──────────────────────
// 只置位/清零，不做事；读取方是各阻塞动作的等待循环（arm 门面、task 原料看色等）。
// volatile：置位方是 USB RX 任务，读取方是命令任务。
static volatile bool s_stop_req = false;
void ctrl_request_stop(void)       { s_stop_req = true; }
bool ctrl_stop_requested(void)     { return s_stop_req; }
void ctrl_clear_stop_request(void) { s_stop_req = false; }

// 停止：置两轴待发停止帧（控制拍下发，每轴一帧，不补发、不等待确认），
// 同时置校准中止标志（STOP 语义一致：校准期间 0x02 也要能停下）。
// 返回 true = 停止意图已接受；真正的下发与失败由控制拍负责并打印。
bool ctrl_stop(void) {
    s_soft_home_abort = true;
    return device_stop_all();
}

// 立即打印控制拍攒下的轴收尾摘要（含异常原因）。
// 只在命令任务上下文调用：控制拍不直接写 USB 出口是硬约束，本函数不打破它。
void ctrl_flush_axis_reports(void) {
    device_flush_reports();
}

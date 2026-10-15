// ── arm_next 顶层实现：只做组合与转发，不拥有任何控制律 ────────────────
// 设计全文 docs/new/机械臂模块重构设计_arm_next.md。
//
// 本文件在迁移期扮演两个角色，务必分清：
//   ① 新架构的"组合根"：初始化并持有 ctrl / getring / task 三个子系统；
//   ② 协议与调试调用的收口点：main/exec 只认 arm.h，旧符号的调用都从这里转发。
//
// 迁移期纪律（不是设计目标，是过渡手段）：
//   · arm_next_tick() 目前只推进【旧已验证执行链】，行为与切换前逐字一致；
//     新子模块 tick 不在此自动调用，避免旧视觉/扫描状态机与新模块抢同一根轴。
//   · 下面所有 "门面转发" 函数只允许换名，不允许顺手改判据、改符号、改单位。
//     要改行为必须走新模块（ctrl/getring/task）并单独验证，不在转发里做。

#include "manip/arm/arm.h"

#include "chassis_config.h"            // ARM_LIFT/EXTEND_COUNTS_PER_MM 等标定比
#include "manip/arm/ctrl/ctrl.h"       // 新控制层（当前仅被新模块使用）
#include "manip/arm/ctrl/device.h"     // 新器件适配层
#include "manip/arm/getring/getring.h"
#include "manip/arm/getring/scan/scan.h"
#include "manip/arm/task/task.h"
#include "manip/arm.h"                 // 迁移后端：旧臂/视觉
#include "manip/arm_scan.h"            // 迁移后端：旧扫描
#include "manip/manip.h"               // 迁移后端：旧取放序列
#include "manip/tray.h"                // 迁移后端：物料盘槽位表
#include "devices/servo/servo.h"       // 迁移后端：舵机驱动
#include <string.h>

static bool s_inited = false;

// ── 生命周期 ────────────────────────────────────────────────────
bool arm_next_init(void) {
    // 旧后端初始化失败（心跳写入 TX 失败，通常是臂电机没上总线）不阻塞启动：
    // 如实由返回值与日志暴露，上层可继续用底盘，只是臂运动都会被拒。
    s_inited = arm_init();

    arm_next_scan_init();
    arm_next_align_init();
    arm_next_getring_init();
    arm_next_task_init();
    return s_inited;
}

void arm_next_tick(void) {
    if (!s_inited) return;
    // 迁移期：轴反馈/心跳/离线判定、视觉伺服状态机、连续扫描状态机都在旧
    // arm_tick() 内；取放序列在旧 manip_tick() 内。两者顺序与切换前一致。
    arm_tick();
    manip_tick();
}

void arm_next_handle_zdt_event(const zdt_event_t *event) {
    arm_handle_zdt_event(event);
}

// ── 校准 ────────────────────────────────────────────────────────
// 只做结果字段搬迁：调用方（0x25 / 上电自动校准）看到的语义不变。
bool arm_next_calibrate(arm_next_calib_result_t *out) {
    arm_calib_result_t old = {};
    const bool ok = arm_calibrate(&old);
    if (out) {
        out->lift_hit    = old.lift_hit;
        out->lift_reason = old.lift_reason;
        out->rot_ok      = old.rot_ok;
        out->ext_hit     = old.ext_hit;
        out->ext_reason  = old.ext_reason;
        out->zeroed      = old.zeroed;
        out->elapsed_ms  = old.elapsed_ms;
    }
    return ok;
}

// ── 停止与汇总状态 ───────────────────────────────────────────────
// 停臂：两轴电机 + 停止补发。底盘与取放冻结由 exec / manip 各自负责，
// 本函数不越界去停别的东西（历史红线：校准/停止只影响自己那根轴）。
bool arm_next_stop(void) {
    arm_stop_all();
    return true;
}

// busy 的口径要覆盖三条链：轴在动、旧取放序列在跑、视觉对中活跃。
// 少算任何一条，exec 互锁就会放行一次并发动作。
bool arm_next_is_busy(void) {
    return arm_is_busy() || manip_is_busy() || arm_vis_active();
}

bool arm_next_is_faulted(void) {
    return arm_axis_failed(ARM_AXIS_LIFT) || arm_axis_failed(ARM_AXIS_EXTEND);
}

bool arm_next_is_calibrated(void) {
    return arm_is_calibrated();
}

// 状态快照：两轴是编码器回读，转臂只是命令角（无位置反馈）。
// ⚠ commanded_pose 用 arm_get_target()（最近目标）换算，不是实测；
//    measured_pose 用 arm_get_pos_mm()（回读）换算。两者不可混用。
bool arm_next_get_status(arm_state_t *out) {
    if (!out) return false;
    memset(out, 0, sizeof(*out));

    out->commanded_pose.lower_mm       = arm_get_target(ARM_AXIS_LIFT) / ARM_LIFT_COUNTS_PER_MM;
    out->commanded_pose.retract_mm     = arm_get_target(ARM_AXIS_EXTEND) / ARM_EXTEND_COUNTS_PER_MM;
    out->commanded_pose.rotate_cmd_deg = arm_rot_command_deg();

    out->measured_pose.lower_mm        = arm_get_pos_mm(ARM_AXIS_LIFT);
    out->measured_pose.retract_mm      = arm_get_pos_mm(ARM_AXIS_EXTEND);
    out->measured_pose.rotate_cmd_deg  = arm_rot_command_deg();

    out->lower_feedback_valid   = arm_axis_present(ARM_AXIS_LIFT);
    out->retract_feedback_valid = arm_axis_present(ARM_AXIS_EXTEND);
    out->lower_busy             = arm_axis_busy(ARM_AXIS_LIFT);
    out->retract_busy           = arm_axis_busy(ARM_AXIS_EXTEND);
    out->rotate_busy            = arm_rot_busy();
    out->lower_present          = arm_axis_present(ARM_AXIS_LIFT);
    out->retract_present        = arm_axis_present(ARM_AXIS_EXTEND);
    out->lower_fault            = arm_axis_failed(ARM_AXIS_LIFT);
    out->retract_fault          = arm_axis_failed(ARM_AXIS_EXTEND);
    out->calibrated             = arm_is_calibrated();
    return true;
}

// ── 新子系统转发（getring / task）────────────────────────────────
bool arm_next_locate_start(const arm_next_getring_request_t *request) {
    return arm_next_getring_start(request);
}
void arm_next_locate_abort(void) {
    arm_next_getring_abort();
}
bool arm_next_locate_busy(void) {
    return arm_next_getring_busy();
}
bool arm_next_locate_take_result(arm_ring_pose_result_t *out) {
    return arm_next_getring_take_result(out);
}
bool arm_next_action_start(const arm_task_request_t *request) {
    return arm_next_task_start(request);
}
void arm_next_action_abort_freeze(void) {
    arm_next_task_abort_freeze();
}
bool arm_next_action_busy(void) {
    return arm_next_task_busy();
}
bool arm_next_action_get_status(arm_next_task_status_t *out) {
    return arm_next_task_get_status(out);
}

// ── 迁移期门面：视觉伺服 ─────────────────────────────────────────
// 对中状态机仍由旧实现持有（已实机验证），这里只换调用名。
bool arm_next_visual_start(float rotate_cmd_deg) {
    return arm_vis_start(rotate_cmd_deg);
}
bool arm_next_visual_start_at(float rotate_cmd_deg, int32_t retract_counts) {
    return arm_vis_start_at(rotate_cmd_deg, retract_counts);
}
void arm_next_visual_abort(void) {
    arm_vis_abort();
}
bool arm_next_visual_active(void) {
    return arm_vis_active();
}

// ── 迁移期门面：连续扫描 ─────────────────────────────────────────
// legacy_center 是旧"边扫边完整对中"路径，新设计不使用；保留仅为兼容 0x38 sub=3。
bool arm_next_scan_legacy_start(float lo_deg, float hi_deg, float step_deg, int8_t dir) {
    return arm_scan_start(lo_deg, hi_deg, step_deg, dir);
}
bool arm_next_scan_legacy_start_center(float lo_deg, float hi_deg, float step_deg, int8_t dir,
                                       int32_t retract_counts, float seed_deg) {
    return arm_scan_start_center(lo_deg, hi_deg, step_deg, dir, retract_counts, seed_deg);
}
void arm_next_scan_legacy_abort(void) {
    arm_scan_abort();
}

// ── 迁移期门面：调试直控 ─────────────────────────────────────────
// 转臂（id 0）必须先过 arm_rot_set_deg 的校准闸门与软件上限，再落到舵机驱动；
// 其余三路直接走通用舵机驱动。顺序不可颠倒。
bool arm_next_servo_set_deg(uint8_t id, float deg) {
    return (id < SERVO_COUNT)
         ? ((id == SERVO_ARM_ROTATE) ? arm_rot_set_deg(deg)
                                     : servo_set_deg((servo_id_t)id, deg))
         : false;
}

// dir: 0=上升 1=降低 2=伸长 3=收回（旧 arm_move_dir_t 编码）。
// 越界方向直接为 false，交由调用方 ACK=0 上报。
bool arm_next_move_mm(uint8_t dir, uint16_t mm) {
    return dir < 4 && arm_move_mm((arm_move_dir_t)dir, mm);
}

bool arm_next_release(bool released) {
    return arm_release(released);
}
bool arm_next_tray_select(uint8_t slot) {
    return tray_set_slot(slot);
}
bool arm_next_calibrate_wire(arm_next_calib_result_t *out) {
    return arm_next_calibrate(out);
}

// 轴只读回读：轴号先做范围校验再解引用，越界返回中性值而不是 0 号轴的数据。
int32_t arm_next_axis_counts(uint8_t axis) {
    return axis < ARM_AXIS_COUNT ? arm_get_pos((arm_axis_t)axis) : 0;
}
float arm_next_axis_mm(uint8_t axis) {
    return axis < ARM_AXIS_COUNT ? arm_get_pos_mm((arm_axis_t)axis) : 0.0f;
}
bool arm_next_axis_present(uint8_t axis) {
    return axis < ARM_AXIS_COUNT && arm_axis_present((arm_axis_t)axis);
}
bool arm_next_axis_busy(uint8_t axis) {
    return axis < ARM_AXIS_COUNT && arm_axis_busy((arm_axis_t)axis);
}
bool arm_next_axis_failed(uint8_t axis) {
    return axis < ARM_AXIS_COUNT && arm_axis_failed((arm_axis_t)axis);
}

// 旧状态机只读快照（0x31 / 0x39 上报专用；不参与任何控制计算）。
const arm_vis_status_t *arm_next_visual_status(void) {
    return arm_vis_status();
}
const arm_scan_status_t *arm_next_scan_status(void) {
    return arm_scan_status();
}

// ── 迁移期门面：取放原子动作（0x20 协议路径）──────────────────────
bool arm_next_action_start_wire(uint8_t action, uint8_t param) {
    return manip_start(action, param);
}
bool arm_next_action_busy_wire(void) {
    return manip_is_busy();
}
void arm_next_action_freeze_wire(void) {
    manip_abort_freeze();
}

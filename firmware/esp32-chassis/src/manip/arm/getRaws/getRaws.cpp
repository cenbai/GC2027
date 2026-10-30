// getRaws：原料选料、锁料关联与转盘停稳；二维运动统一委托公共会话。
#include "manip/arm/getRaws/getRaws.h"

#include <Arduino.h>
#include <math.h>
#include "chassis_config.h"
#include "link/arm_cam.h"
#include "link/usb_tx.h"
#include "manip/arm/arm.h"
#include "manip/arm/ctrl/ctrl.h"

static float dist2(float u0, float v0, float u1, float v1) {
    const float du = u0 - u1, dv = v0 - v1;
    return du * du + dv * dv;
}
// 转盘停稳门：关联跳变、超过静止门或丢帧都从当前样本重新计时；
// 这段只回答“能不能开始测量”，不是公共会话的终态收敛判据。
void arm_raws_track_reset(arm_raw_track_t *track) {
    if (!track) return;
    track->active = false; track->u_px = 0.0f; track->v_px = 0.0f; track->stable_since_ms = 0u;
}
bool arm_raws_track_update(arm_raw_track_t *track, float u_px, float v_px, uint32_t now_ms) {
    if (!track) return false;
    if (!track->active || dist2(track->u_px, track->v_px, u_px, v_px) >
                          ARM_RAW_ASSOC_PX * ARM_RAW_ASSOC_PX) {
        track->active = true; track->stable_since_ms = now_ms;
    } else if (dist2(track->u_px, track->v_px, u_px, v_px) >
               ARM_RAW_STABLE_PX * ARM_RAW_STABLE_PX) {
        track->stable_since_ms = now_ms;
    }
    track->u_px = u_px; track->v_px = v_px;
    return (uint32_t)(now_ms - track->stable_since_ms) >= ARM_RAW_STABLE_MS;
}
void arm_raws_track_miss(arm_raw_track_t *track) { arm_raws_track_reset(track); }
bool arm_raws_aligned(const arm_raw_target_t *target) {
    return target && dist2(target->u_px, target->v_px, ARM_VIS_CX_PX, ARM_VIS_CY_PX) <=
        ARM_RAW_ALIGN_TOL_PX * ARM_RAW_ALIGN_TOL_PX;
}

static bool s_locked;
static float s_lock_u, s_lock_v;
static arm_raw_track_t s_track;

// 原料选目标：首次按“离工具轴最近”锁定，之后每帧只相对上一观测找最近候选；
// 跳变/丢帧由停稳门重新计时。公共会话只消费这里选好的单个目标。
static bool select_raw(void *, const arm_cam_item_t *items, uint8_t n_items, uint32_t age_ms,
                       vision_servo_observation_t *out) {
    int best = -1;
    float best_d2 = 0.0f;
    uint8_t count = 0;
    for (uint8_t i = 0; i < n_items; ++i) {
        const arm_cam_item_t &it = items[i];
        const uint8_t need = ARM_CAM_IF_VALID | ARM_CAM_IF_IS_BALL;
        if ((it.flags & need) != need || it.w_px == 0 || it.h_px == 0) continue;
        ++count;
        const float d2 = s_locked ? dist2(it.cu_px, it.cv_px, s_lock_u, s_lock_v)
                                  : dist2(it.cu_px, it.cv_px, ARM_VIS_CX_PX, ARM_VIS_CY_PX);
        if (best < 0 || d2 < best_d2) { best = i; best_d2 = d2; }
    }
    if (best < 0) { arm_raws_track_miss(&s_track); return false; }
    const arm_cam_item_t &it = items[best];
    s_locked = true;                 // 首次最近工具轴选料；此后只相对上一观测连续关联
    s_lock_u = it.cu_px; s_lock_v = it.cv_px;
    out->u_px = it.cu_px; out->v_px = it.cv_px; out->w_px = it.w_px; out->h_px = it.h_px;
    out->target_count = count; out->edge_sides = 0; out->shape_ok = true;
    // 稳定时长按帧样本时刻计，不把 FIFO 补消费时刻误当独立采样时间。
    const uint32_t sample_ms = (uint32_t)(millis() - age_ms);
    out->ready = arm_raws_track_update(&s_track, it.cu_px, it.cv_px, sample_ms);
    return true;
}

// 把最终残余折算成目标位姿并只修正一次：与三环 align_corrected_pose 同一语义。
// 原料与三环的共性都是“估计目标位姿”，不是“必须把像素残余闭环到零”；
// 因此允许会话在较宽验收带内退出，再用一条绝对角/绝对伸缩落到反算位姿。
static vision_servo_result_t apply_corrected_pose(const vision_servo_status_t &vs,
                                                  arm_pose_t *out) {
    if (!out) return VISION_SERVO_MOVE_FAIL;
    const float kpsi = (isfinite(vs.kpsi_px_per_deg) && vs.kpsi_px_per_deg > 0.1f)
                           ? vs.kpsi_px_per_deg : ARM_RAW_K_PSI;
    const float kd = (isfinite(vs.kd_px_per_mm) && vs.kd_px_per_mm > 0.1f)
                         ? vs.kd_px_per_mm : ARM_RAW_K_D_PX_PER_MM;
    const float psi_now = ctrl_rotate_command_deg();
    const float d_now = ctrl_axis_mm(ARM_AXIS_EXTEND);
    float psi_target = psi_now - (isfinite(vs.err_u_px) ? vs.err_u_px / kpsi : 0.0f);
    float d_target = d_now + (isfinite(vs.err_v_px) ? vs.err_v_px / kd : 0.0f);
    const float d_lo = (float)ARM_EXTEND_MIN_PULSES / ARM_EXTEND_COUNTS_PER_MM;
    const float d_hi = (float)ARM_EXTEND_MAX_PULSES / ARM_EXTEND_COUNTS_PER_MM;
    if (d_target < d_lo) d_target = d_lo;
    if (d_target > d_hi) d_target = d_hi;

    // 与三环到点复核同一判据：只下发真的超出执行死区的轴。
    const bool move_psi = fabsf(psi_target - psi_now) > 0.2f;
    const bool move_ext = fabsf(d_target - d_now) > 0.1f;
    if (move_psi && !ctrl_rotate_to_deg(psi_target)) return VISION_SERVO_UNREACHABLE;
    if (move_ext && !ctrl_retract_to_mm(d_target, ARM_SETTLE_TRANSIT)) return VISION_SERVO_UNREACHABLE;
    while (ctrl_rotate_busy() || ctrl_axis_busy(ARM_AXIS_EXTEND)) {
        if (arm_stop_requested()) { ctrl_stop(); return VISION_SERVO_STOPPED; }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    if (arm_stop_requested()) { ctrl_stop(); return VISION_SERVO_STOPPED; }

    out->rotate_cmd_deg = ctrl_rotate_command_deg();
    out->retract_mm = ctrl_axis_mm(ARM_AXIS_EXTEND);
    out->lower_mm = ctrl_axis_mm(ARM_AXIS_LIFT);
    LOG.printf("[RAW] 目标位姿反算：u=%.2f v=%.2f kpsi=%.2f kd=%.2f ⇒ ψ %.2f→%.2f d %.2f→%.2f\n",
               (double)vs.err_u_px, (double)vs.err_v_px, (double)kpsi, (double)kd,
               (double)psi_now, (double)psi_target, (double)d_now, (double)d_target);
    return VISION_SERVO_ALIGNED;
}

// 阻塞驱动公共二维会话，直到实际进入 2px 容差或出现真实故障/STOP。
// 固定观测高度：会话不碰 lower；成功后用最终残余反算目标位姿并修正一次。
vision_servo_result_t arm_raws_align_target(arm_pose_t *out) {
    if (!out) return VISION_SERVO_MOVE_FAIL;
    s_locked = false; s_lock_u = s_lock_v = 0.0f;
    arm_raws_track_reset(&s_track);
    vision_servo_config_t cfg = {};
    cfg.tool_u_px = ARM_VIS_CX_PX; cfg.tool_v_px = ARM_VIS_CY_PX;
    cfg.initial_kpsi_px_per_deg = ARM_RAW_K_PSI;
    cfg.initial_kd_px_per_mm = ARM_RAW_K_D_PX_PER_MM;
    cfg.min_kd_px_per_mm = 0.20f; cfg.max_kd_px_per_mm = 12.0f;
    // 与三环共用“宽验收 + 残余反算位姿”的契约：粗段按视野带退出，精修不追
    // 纵向零残余，最终由 apply_corrected_pose 一次性落到反算位姿。2px 只作为
    // 抓取前的最终物理误差参考，不再充当成败退出条件。
    cfg.coarse_u_px = ARM_VIS_COARSE_PX; cfg.coarse_v_px = ARM_VIS_COARSE_V_PX;
    cfg.fine_u_px = ARM_VIS_FINE_SETTLE_PX; cfg.fine_v_act_px = ARM_VIS_FINE_V_ACT_PX;
    cfg.final_u_px = ARM_VIS_DZ_PX; cfg.final_v_px = ARM_VIS_DZ_V_PX;
    cfg.final_euclidean_px = 0.0f;
    cfg.coarse_max_psi_deg = ARM_RAW_ALIGN_MAX_PSI_STEP_DEG;
    cfg.coarse_max_d_mm = ARM_RAW_ALIGN_MAX_D_STEP_MM;   // 连续粗修不使用；保留配置面
    cfg.start_acquire = false;             // 原料从 COARSE 进入，固定当前观测深度
    cfg.capture_already_running = false;   // 每次动作只启动一次 PERIODIC，不在修正轮次重启
    cfg.width_gain_model = false;
    cfg.absolute_coarse = false;           // 纵向粗修改连续速度，避免 8 次绝对步进
    cfg.euclidean_final = false;
    cfg.ring_stages = false;
    cfg.select = select_raw;
    if (!vision_servo_start(&cfg)) return VISION_SERVO_MOVE_FAIL;
    while (vision_servo_busy()) {
        vision_servo_tick();
        // 1ms 等待拍：0x02 STOP 必须在下一次调度即冻结；视觉决策仍由会话 10ms 节流。
        if (vision_servo_busy()) vTaskDelay(pdMS_TO_TICKS(1));
    }
    const vision_servo_result_t result = vision_servo_result();
    if (result != VISION_SERVO_ALIGNED) return result;

    // 第一段：宽验收 + 残余反算 + 一次绝对修正，吸收三环的“先估位姿”路径。
    vision_servo_status_t vs = {};
    vision_servo_get_status(&vs);
    const vision_servo_result_t corrected = apply_corrected_pose(vs, out);
    if (corrected != VISION_SERVO_ALIGNED) return corrected;

    // 第二段：原料 K_PSI/K_D 是联调初值，反算本身有模型误差；用一段短闭环
    // 在已靠近的位姿上复核到实际 2px，等价于三环到点复核，而不是重新跑完整收敛。
    vision_servo_config_t verify = cfg;
    verify.coarse_u_px = ARM_RAW_ALIGN_TOL_PX; verify.coarse_v_px = ARM_RAW_ALIGN_TOL_PX;
    verify.fine_u_px = ARM_RAW_ALIGN_TOL_PX; verify.fine_v_act_px = ARM_RAW_ALIGN_TOL_PX;
    verify.final_u_px = ARM_RAW_ALIGN_TOL_PX; verify.final_v_px = ARM_RAW_ALIGN_TOL_PX;
    verify.final_euclidean_px = ARM_RAW_ALIGN_TOL_PX;
    verify.euclidean_final = true;
    verify.start_acquire = false;
    verify.capture_already_running = false;   // 第一段结束时相机已回 STANDBY
    s_locked = false; s_lock_u = s_lock_v = 0.0f;
    arm_raws_track_reset(&s_track);
    if (!vision_servo_start(&verify)) return VISION_SERVO_MOVE_FAIL;
    while (vision_servo_busy()) {
        vision_servo_tick();
        if (vision_servo_busy()) vTaskDelay(pdMS_TO_TICKS(1));
    }
    const vision_servo_result_t verified = vision_servo_result();
    if (verified == VISION_SERVO_ALIGNED) {
        out->rotate_cmd_deg = ctrl_rotate_command_deg();
        out->retract_mm = ctrl_axis_mm(ARM_AXIS_EXTEND);
        out->lower_mm = ctrl_axis_mm(ARM_AXIS_LIFT);
    }
    return verified;
}

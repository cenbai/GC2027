// getRaws：原料选料、锁料关联与转盘停稳；观测修正与位姿估计统一委托公共层。
#include "manip/arm/getRaws/getRaws.h"

#include <Arduino.h>
#include <math.h>
#include "chassis_config.h"
#include "link/arm_cam.h"
#include "link/usb_tx.h"
#include "manip/arm/ctrl/ctrl.h"
#include "manip/arm/vision_servo/vision_servo.h"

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

static bool s_locked;
static float s_lock_u, s_lock_v;
static arm_raw_track_t s_track;
static uint8_t s_required_color;   // 1..6=任务码颜色；0=调试不限色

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
        if (s_required_color && it.target_slot != s_required_color) continue;
        ++count;
        const float d2 = s_locked ? dist2(it.cu_px, it.cv_px, s_lock_u, s_lock_v)
                                  : dist2(it.cu_px, it.cv_px, ARM_VIS_CX_PX, ARM_VIS_CY_PX);
        if (best < 0 || d2 < best_d2) { best = i; best_d2 = d2; }
    }
    if (best < 0) { arm_raws_track_miss(&s_track); return false; }
    const arm_cam_item_t &it = items[best];
    // 关联跳变意味着运动前后可能已不是同一个观测目标；本帧使旧测量锚点失效。
    const bool reassociated = s_track.active &&
        dist2(s_track.u_px, s_track.v_px, it.cu_px, it.cv_px) > ARM_RAW_ASSOC_PX * ARM_RAW_ASSOC_PX;
    s_locked = true;                 // 首次最近工具轴选料；此后只相对上一观测连续关联
    s_lock_u = it.cu_px; s_lock_v = it.cv_px;
    out->u_px = it.cu_px; out->v_px = it.cv_px; out->w_px = it.w_px; out->h_px = it.h_px;
    out->target_count = count; out->edge_sides = 0; out->shape_ok = true;
    // 稳定时长按帧样本时刻计，不把 FIFO 补消费时刻误当独立采样时间。
    const uint32_t sample_ms = (uint32_t)(millis() - age_ms);
    out->ready = arm_raws_track_update(&s_track, it.cu_px, it.cv_px, sample_ms);
    return !reassociated;
}

// 与三环共用“当前命令位姿 + 残余 / 局部增益”的估计契约。
// 这里只计算并交付目标位姿，不把机械臂实际对齐到工具轴作为成功条件。
static bool estimate_pose(const vision_servo_status_t &vs, arm_pose_t *out) {
    const float kpsi = (isfinite(vs.kpsi_px_per_deg) && vs.kpsi_px_per_deg > 0.1f)
                           ? vs.kpsi_px_per_deg : ARM_RAW_K_PSI;
    const float kd = (isfinite(vs.kd_px_per_mm) && vs.kd_px_per_mm > 0.1f)
                         ? vs.kd_px_per_mm : ARM_RAW_K_D_PX_PER_MM;
    const float psi_now = ctrl_rotate_command_deg();
    const float d_now = ctrl_axis_mm(ARM_AXIS_EXTEND);
    float psi_target = psi_now, d_target = d_now;
    if (!arm_vs_estimate_pose(psi_now, d_now, vs.err_u_px, vs.err_v_px, kpsi, kd,
                              (float)ARM_EXTEND_MIN_PULSES / ARM_EXTEND_COUNTS_PER_MM,
                              (float)ARM_EXTEND_MAX_PULSES / ARM_EXTEND_COUNTS_PER_MM,
                              &psi_target, &d_target)) return false;
    out->rotate_cmd_deg = psi_target;
    out->retract_mm = d_target;
    out->lower_mm = ctrl_axis_mm(ARM_AXIS_LIFT);
    LOG.printf("[RAW] 目标位姿估计：u=%.2f v=%.2f kpsi=%.2f kd=%.2f ⇒ ψ %.2f→%.2f d %.2f→%.2f\n",
               (double)vs.err_u_px, (double)vs.err_v_px, (double)kpsi, (double)kd,
               (double)psi_now, (double)psi_target, (double)d_now, (double)d_target);
    return true;
}

// 阻塞驱动公共观测会话，在可测量的宽验收带内交付原料目标位姿。
// 宽验收带只是局部模型的测量条件，不是“实际对齐容差”；本函数不做第二次精对齐。
vision_servo_result_t arm_raws_locate_target(arm_pose_t *out, uint8_t color_id) {
    if (!out || color_id > 6) return VISION_SERVO_MOVE_FAIL;
    s_required_color = color_id;
    if (!arm_cam_set_expected_color(color_id)) return VISION_SERVO_OFFLINE;
    LOG.printf("[RAW] 目标颜色：%u（0=不限）\n", (unsigned)color_id);
    s_locked = false; s_lock_u = s_lock_v = 0.0f;
    arm_raws_track_reset(&s_track);
    vision_servo_config_t cfg = {};
    cfg.tool_u_px = ARM_VIS_CX_PX; cfg.tool_v_px = ARM_VIS_CY_PX;
    cfg.initial_kpsi_px_per_deg = ARM_RAW_K_PSI;
    cfg.initial_kd_px_per_mm = ARM_RAW_K_D_PX_PER_MM;
    cfg.min_kd_px_per_mm = 0.20f; cfg.max_kd_px_per_mm = 12.0f;
    cfg.coarse_u_px = ARM_VIS_COARSE_PX; cfg.coarse_v_px = ARM_VIS_COARSE_V_PX;
    cfg.fine_u_px = ARM_VIS_FINE_SETTLE_PX; cfg.fine_v_act_px = ARM_VIS_FINE_V_ACT_PX;
    cfg.final_u_px = ARM_VIS_DZ_PX; cfg.final_v_px = ARM_VIS_DZ_V_PX;
    cfg.final_euclidean_px = 0.0f;
    cfg.coarse_max_psi_deg = ARM_RAW_COARSE_MAX_PSI_STEP_DEG;
    cfg.coarse_max_d_mm = ARM_RAW_COARSE_MAX_D_STEP_MM;
    cfg.start_acquire = false;
    cfg.capture_already_running = false;
    cfg.width_gain_model = false;
    cfg.absolute_coarse = false;
    cfg.euclidean_final = false;
    cfg.ring_stages = false;
    // 转臂到机械分辨率（上一步修正 ≤0.5°、本次观测无改善、残余 ≤20px）就按当前残余交付：
    // 与三环同一判据；原料没有下降段，落点由 estimate_pose 用残余反算，不需要机械对齐。
    // 依据：2026-11-01 原料站实测单次会话 17 次迭代里 9 次是 0.34° 地板步空转（每步 ~0.5s），
    // 会话被拖到 19.4s；同类判据在三环已实机验证（docs/实测/2026-11-01-三环位姿段机械分辨率终止.md）。
    cfg.res_limited_exit = true;
    cfg.select = select_raw;
    if (!vision_servo_start(&cfg)) return VISION_SERVO_MOVE_FAIL;
    while (vision_servo_busy()) {
        vision_servo_tick();
        if (vision_servo_busy()) vTaskDelay(pdMS_TO_TICKS(1));
    }
    const vision_servo_result_t result = vision_servo_result();
    if (result != VISION_SERVO_POSE_READY) return result;
    vision_servo_status_t vs = {};
    vision_servo_get_status(&vs);
    return estimate_pose(vs, out) ? VISION_SERVO_POSE_READY : VISION_SERVO_MOVE_FAIL;
}

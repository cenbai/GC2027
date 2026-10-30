// getRaws：原料选料、锁料关联与转盘停稳；二维运动统一委托公共会话。
#include "manip/arm/getRaws/getRaws.h"

#include <Arduino.h>
#include <math.h>
#include "chassis_config.h"
#include "link/arm_cam.h"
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

// 阻塞驱动公共二维会话，直到实际进入 2px 容差或出现真实故障/STOP。
// 固定观测高度：会话不碰 lower；成功只回实际位姿，抓取深度与装车仍由 task 编排。
vision_servo_result_t arm_raws_align_target(arm_pose_t *out) {
    if (!out) return VISION_SERVO_MOVE_FAIL;
    s_locked = false; s_lock_u = s_lock_v = 0.0f;
    arm_raws_track_reset(&s_track);
    vision_servo_config_t cfg = {};
    cfg.tool_u_px = ARM_VIS_CX_PX; cfg.tool_v_px = ARM_VIS_CY_PX;
    cfg.initial_kpsi_px_per_deg = ARM_RAW_K_PSI;
    cfg.initial_kd_px_per_mm = ARM_RAW_K_D_PX_PER_MM;
    cfg.min_kd_px_per_mm = 0.20f; cfg.max_kd_px_per_mm = 12.0f;
    cfg.coarse_u_px = 6.0f; cfg.coarse_v_px = 6.0f;
    cfg.fine_u_px = ARM_RAW_ALIGN_TOL_PX; cfg.fine_v_act_px = ARM_RAW_ALIGN_TOL_PX;
    cfg.final_u_px = ARM_RAW_ALIGN_TOL_PX; cfg.final_v_px = ARM_RAW_ALIGN_TOL_PX;
    cfg.final_euclidean_px = ARM_RAW_ALIGN_TOL_PX;
    cfg.coarse_max_psi_deg = ARM_RAW_ALIGN_MAX_PSI_STEP_DEG;
    cfg.coarse_max_d_mm = ARM_RAW_ALIGN_MAX_D_STEP_MM;
    cfg.start_acquire = false;             // 原料从 COARSE 进入，固定当前观测深度
    cfg.capture_already_running = false;   // 每次动作只启动一次 PERIODIC，不在修正轮次重启
    cfg.width_gain_model = false;
    cfg.absolute_coarse = true;            // 粗修也一次一轴，避免原料两轴增益耦合
    cfg.euclidean_final = true;
    cfg.ring_stages = false;
    cfg.select = select_raw;
    if (!vision_servo_start(&cfg)) return VISION_SERVO_MOVE_FAIL;
    while (vision_servo_busy()) {
        vision_servo_tick();
        // 1ms 等待拍：0x02 STOP 必须在下一次调度即冻结；视觉决策仍由会话 10ms 节流。
        if (vision_servo_busy()) vTaskDelay(pdMS_TO_TICKS(1));
    }
    const vision_servo_result_t result = vision_servo_result();
    if (result == VISION_SERVO_ALIGNED) {
        out->rotate_cmd_deg = ctrl_rotate_command_deg();
        out->retract_mm = ctrl_axis_mm(ARM_AXIS_EXTEND);
        out->lower_mm = ctrl_axis_mm(ARM_AXIS_LIFT);
    }
    return result;
}

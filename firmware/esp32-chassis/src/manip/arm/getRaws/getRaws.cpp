// getRaws：原料转盘。看色（只看不动）→ 一次轻量定位 → 交付目标位姿；本批 palette 0x3F 转发。
// 单位：像素（观测）/ 度、mm（位姿）。peek 单帧采样不阻塞；locate 阻塞到交付或被 0x02 中止。
#include "manip/arm/getRaws/getRaws.h"

#include <Arduino.h>
#include <math.h>
#include "chassis_config.h"
#include "link/arm_cam.h"
#include "link/usb_tx.h"
#include "manip/arm/arm.h"        // arm_stop_requested：看色循环的 0x02 通道
#include "manip/arm/arm_reach.h"  // 可达带：位姿反算的唯一夹紧口径
#include "manip/arm/ctrl/ctrl.h"
#include "manip/arm/vision_servo/vision_servo.h"

static float dist2(float u0, float v0, float u1, float v1) {
    const float du = u0 - u1, dv = v0 - v1;
    return du * du + dv * dv;
}
static float clampf_local(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

// ── 停稳窗 ────────────────────────────────────────────────────────
// 判据用"窗口锚点起累计位移"而不是帧间位移：6~10s/圈的转动单帧只动 4~9px，帧间判据
// 会把转动判成停稳；另要求窗内有足够独立样本，否则"丢帧期间时间照走"同样会误放行。
static bool s_track_moved;   // 本帧位移是料自己走造成的（臂停稳时才采信）
void arm_raws_track_reset(arm_raw_track_t *track) {
    if (!track) return;
    track->active = false; track->u_px = 0.0f; track->v_px = 0.0f;
    track->ref_u_px = 0.0f; track->ref_v_px = 0.0f;
    track->stable_since_ms = 0u; track->win_samples = 0u;
}
bool arm_raws_track_update(arm_raw_track_t *track, float u_px, float v_px, uint32_t now_ms) {
    if (!track) return false;
    s_track_moved = false;
    if (!track->active || dist2(track->u_px, track->v_px, u_px, v_px) >
                          ARM_RAW_ASSOC_PX * ARM_RAW_ASSOC_PX) {
        // 新目标/关联跳变：窗口从这一帧重算。只有"本来就在跟一个目标、它跳了"才算料动
        // （inactive 首帧是我们自己 track_reset 造成的锚点，不是物理事实）。
        if (track->active) s_track_moved = true;
        track->active = true; track->stable_since_ms = now_ms; track->win_samples = 0u;
        track->ref_u_px = u_px; track->ref_v_px = v_px;
    } else if (dist2(track->ref_u_px, track->ref_v_px, u_px, v_px) >
               ARM_RAW_STABLE_PX * ARM_RAW_STABLE_PX) {
        s_track_moved = true;   // 相对锚点超停稳带 = 料在画面里走了
        track->stable_since_ms = now_ms; track->win_samples = 0u;
        track->ref_u_px = u_px; track->ref_v_px = v_px;
    }
    track->u_px = u_px; track->v_px = v_px;
    if (track->win_samples < 250u) ++track->win_samples;
    if ((uint32_t)(now_ms - track->stable_since_ms) < ARM_RAW_STABLE_MS) return false;
    return track->win_samples >= ARM_RAW_STABLE_MIN_SAMPLES;
}
void arm_raws_track_miss(arm_raw_track_t *track) { arm_raws_track_reset(track); }

// ── 状态 ──────────────────────────────────────────────────────────
static arm_raw_track_t s_track;
static bool s_locked;
static float s_lock_u, s_lock_v;
static uint8_t s_required_color;   // 1..6=任务码颜色；0=不限色（颜色由上层判）
static uint8_t s_last_obs_color;   // 最近一次观测到的颜色（0=未知）
static bool s_peek_streaming;
static bool s_dirty_pending;       // 上次被接受的观测以来料自己动过（喂增益学习门）
static uint32_t s_arm_idle_ms;     // 臂停稳起点（0 = 正在动）
static float s_vel_u_ps, s_vel_v_ps, s_vel_pu, s_vel_pv;   // 像素速度（交付前馈）
static bool s_vel_have;
static uint32_t s_vel_ms;
static uint8_t s_palette[ARM_RAW_PALETTE_MAX];
static uint8_t s_palette_n;
static uint32_t s_palette_sent_ms;

// 材料观测：VALID|IS_BALL 且带颜色 target_slot≠0。转盘白面/反光/三环框没有颜色，
// 既不能判色也不能定位 —— "有东西"不等于"看得到料"。
static bool raws_item_is_material(const arm_cam_item_t &it) {
    const uint8_t need = ARM_CAM_IF_VALID | ARM_CAM_IF_IS_BALL;
    if ((it.flags & need) != need || it.w_px == 0 || it.h_px == 0) return false;
    return it.target_slot >= 1u && it.target_slot <= 6u;
}
static uint32_t now_sample_ms(uint32_t age_ms) { return (uint32_t)(millis() - age_ms); }
static bool arm_busy_now(void) {
    return ctrl_rotate_busy() || ctrl_axis_busy(ARM_AXIS_LIFT) || ctrl_axis_busy(ARM_AXIS_EXTEND);
}

// ── 在示教位上看一眼：只看不动，循环到拿到可采信的停稳观测 ──────────────
// 读最近一帧、就近选一颗料、推进停稳窗；**不下发任何运动命令**（用伺服去"看"会把臂
// 推到那颗料上，等到的颜色已不是示教位此刻的颜色）。等待成本 = 一次读帧，不是一次会话。
// POSE_READY = *color 可采信；STOPPED = 0x02；其它 = 本拍没有观测，调用方继续。
vision_servo_result_t arm_raws_peek_stable(uint8_t *color) {
    if (!color) return VISION_SERVO_MOVE_FAIL;
    *color = 0u;
    s_required_color = 0u;          // 看色阶段不按颜色过滤：颜色正是要读的量
    s_locked = false; s_lock_u = s_lock_v = 0.0f;
    arm_raws_track_reset(&s_track);
    for (;;) {
        if (color) *color = 0u;
        uint8_t c = 0;
        bool ready = false;
        bool got = false;
        if (!s_peek_streaming &&
            arm_cam_set_capture_mode(ARM_CAP_PERIODIC)) s_peek_streaming = true;
        if (s_peek_streaming) {
            if (s_palette_n != 0u) (void)arm_raws_palette_ensure();   // 相机重启会丢 palette
            if (!arm_cam_vision_ready(0)) {
                s_peek_streaming = false;      // 相机重启掉回 STANDBY：下一拍重发抓帧模式
                arm_raws_track_miss(&s_track);
            } else {
                arm_cam_item_t items[ARM_CAM_MAX_ITEMS];
                uint8_t n = 0;
                uint32_t age_ms = 0;
                if (arm_cam_latest(items, &n, &age_ms)) {
                    int best = -1;
                    float best_d2 = 0.0f;
                    for (uint8_t i = 0; i < n; ++i) {
                        const arm_cam_item_t &it = items[i];
                        if (!raws_item_is_material(it)) continue;
                        const float d2 = s_locked ? dist2(it.cu_px, it.cv_px, s_lock_u, s_lock_v)
                                                  : dist2(it.cu_px, it.cv_px, ARM_VIS_CX_PX, ARM_VIS_CY_PX);
                        if (best < 0 || d2 < best_d2) { best = i; best_d2 = d2; }
                    }
                    if (best >= 0) {
                        const arm_cam_item_t &it = items[best];
                        s_locked = true; s_lock_u = it.cu_px; s_lock_v = it.cv_px;
                        s_last_obs_color = it.target_slot;
                        c = it.target_slot;
                        ready = arm_raws_track_update(&s_track, it.cu_px, it.cv_px,
                                                      now_sample_ms(age_ms));
                        got = true;
                    } else {
                        arm_raws_track_miss(&s_track);
                    }
                } else {
                    arm_raws_track_miss(&s_track);
                }
            }
        }
        if (got && ready) {
            *color = c;
            LOG.printf("[RAW] 眼前色%u（停稳，可采信）\n", (unsigned)c);
            return VISION_SERVO_POSE_READY;
        }
        if (arm_stop_requested()) return VISION_SERVO_STOPPED;
        delay(ARM_RAW_PEEK_MS);
    }
}

// ── 选料：只锁"和 peek 同一颗"的材料（有颜色 + 按色过滤 + 像素邻域连续关联）──
static bool select_raw(void *, const arm_cam_item_t *items, uint8_t n_items, uint32_t age_ms,
                       vision_servo_observation_t *out) {
    int best = -1;
    float best_d2 = 0.0f;
    uint8_t count = 0;
    for (uint8_t i = 0; i < n_items; ++i) {
        const arm_cam_item_t &it = items[i];
        if (!raws_item_is_material(it)) continue;
        if (s_required_color && it.target_slot != s_required_color) continue;
        ++count;
        const float d2 = s_locked ? dist2(it.cu_px, it.cv_px, s_lock_u, s_lock_v)
                                  : dist2(it.cu_px, it.cv_px, ARM_VIS_CX_PX, ARM_VIS_CY_PX);
        if (best < 0 || d2 < best_d2) { best = i; best_d2 = d2; }
    }
    if (best < 0) { arm_raws_track_miss(&s_track); return false; }
    const arm_cam_item_t &it = items[best];
    // 关联跳变说明运动前后可能已不是同一个目标：本帧让旧测量锚点失效。
    const bool reassociated = s_track.active &&
        dist2(s_track.u_px, s_track.v_px, it.cu_px, it.cv_px) > ARM_RAW_ASSOC_PX * ARM_RAW_ASSOC_PX;
    s_locked = true; s_lock_u = it.cu_px; s_lock_v = it.cv_px;
    out->u_px = it.cu_px; out->v_px = it.cv_px; out->w_px = it.w_px; out->h_px = it.h_px;
    out->target_count = count; out->edge_sides = 0; out->shape_ok = true;
    s_last_obs_color = it.target_slot;
    const uint32_t sample_ms = now_sample_ms(age_ms);
    const bool ready = arm_raws_track_update(&s_track, it.cu_px, it.cv_px, sample_ms);
    // 料动只在"臂已停稳超过机械响应窗"时采信：臂动时的重锚是我们自己的命令造成的
    const bool busy = arm_busy_now();
    const uint32_t now_ms = millis();
    if (busy) s_arm_idle_ms = 0;
    else if (s_arm_idle_ms == 0) s_arm_idle_ms = now_ms;
    const bool arm_settled = !busy && s_arm_idle_ms != 0 &&
        (uint32_t)(now_ms - s_arm_idle_ms) >= ARM_VIS_PSI_OBSERVE_MS;
    if (s_track_moved && arm_settled) s_dirty_pending = true;
    // 像素速度（交付前馈）：臂没动、本帧没跳变 ⇒ 位移只归因于料自己在走。
    if (busy || reassociated) { s_vel_have = false; }
    else if (!s_vel_have) { s_vel_have = true; s_vel_pu = it.cu_px; s_vel_pv = it.cv_px; s_vel_ms = sample_ms; }
    else {
        const uint32_t dt_ms = sample_ms - s_vel_ms;
        if (dt_ms >= 10u && dt_ms <= 250u) {
            const float vu = (it.cu_px - s_vel_pu) * 1000.0f / (float)dt_ms;
            const float vv = (it.cv_px - s_vel_pv) * 1000.0f / (float)dt_ms;
            s_vel_u_ps += ARM_RAW_VEL_EMA * (vu - s_vel_u_ps);
            s_vel_v_ps += ARM_RAW_VEL_EMA * (vv - s_vel_v_ps);
        }
        s_vel_pu = it.cu_px; s_vel_pv = it.cv_px; s_vel_ms = sample_ms;
    }
    out->track_dirty = reassociated || s_dirty_pending;
    if (ready) s_dirty_pending = false;
    out->ready = ready;
    return !reassociated;
}

// ── 位姿估计：当前命令位姿 + 残余/k，夹进可达带 ────────────────────────
// 只算并交付目标位姿，不把"机械实际对齐到工具轴"当成功条件。
static bool estimate_pose(const vision_servo_status_t &vs, arm_pose_t *out) {
    const float kpsi = (isfinite(vs.kpsi_px_per_deg) && vs.kpsi_px_per_deg > 0.1f)
                           ? vs.kpsi_px_per_deg : ARM_RAW_K_PSI;
    const float kd = (isfinite(vs.kd_px_per_mm) && vs.kd_px_per_mm > 0.1f)
                         ? vs.kd_px_per_mm : ARM_RAW_K_D_PX_PER_MM;
    const float psi_now = ctrl_rotate_command_deg();
    const float d_now = ctrl_axis_mm(ARM_AXIS_EXTEND);
    // 交付前馈：观测到夹爪闭合还有 ARM_RAW_LEAD_MS 的机械时间，料若仍在漂移就按 v×LEAD 提前瞄准
    const float lead_s = (float)ARM_RAW_LEAD_MS / 1000.0f;
    const float lead_u = clampf_local(s_vel_u_ps * lead_s, -ARM_RAW_LEAD_MAX_PX, ARM_RAW_LEAD_MAX_PX);
    const float lead_v = clampf_local(s_vel_v_ps * lead_s, -ARM_RAW_LEAD_MAX_PX, ARM_RAW_LEAD_MAX_PX);
    float psi_target = psi_now, d_target = d_now;
    arm_reach_band_t band;
    arm_raws_reach_band(&band);
    if (!arm_vs_estimate_pose(psi_now, d_now, vs.err_u_px + lead_u, vs.err_v_px + lead_v, kpsi, kd,
                              band.d_lo_mm, band.d_hi_mm, &psi_target, &d_target)) return false;
    out->rotate_cmd_deg = psi_target;
    out->retract_mm = d_target;
    out->lower_mm = ctrl_axis_mm(ARM_AXIS_LIFT);
    LOG.printf("[RAW] 目标位姿：u=%.2f v=%.2f ⇒ psi %.2f->%.2f d %.2f->%.2f\n",
               (double)(vs.err_u_px + lead_u), (double)(vs.err_v_px + lead_v),
               (double)psi_now, (double)psi_target, (double)d_now, (double)d_target);
    return true;
}

// 阻塞驱动公共观测会话，交付原料目标位姿。宽验收带是局部模型的测量条件，不是对齐容差。
vision_servo_result_t arm_raws_locate_target(arm_pose_t *out, uint8_t color_id) {
    if (!out || color_id > 6) return VISION_SERVO_MOVE_FAIL;
    s_required_color = color_id;
    if (s_palette_n != 0u) (void)arm_raws_palette_ensure();
    if (!arm_cam_set_expected_color(color_id)) return VISION_SERVO_OFFLINE;
    s_peek_streaming = false;   // 会话自己设 PERIODIC/STANDBY
    LOG.printf("[RAW] 目标颜色：%u（0=不限）\n", (unsigned)color_id);
    s_locked = false; s_lock_u = s_lock_v = 0.0f;
    arm_raws_track_reset(&s_track);
    s_dirty_pending = false; s_arm_idle_ms = 0;
    s_vel_u_ps = 0.0f; s_vel_v_ps = 0.0f; s_vel_have = false;
    vision_servo_config_t cfg = {};
    cfg.tool_u_px = ARM_VIS_CX_PX; cfg.tool_v_px = ARM_VIS_CY_PX;
    cfg.initial_kpsi_px_per_deg = ARM_RAW_K_PSI; cfg.initial_kd_px_per_mm = ARM_RAW_K_D_PX_PER_MM;
    cfg.min_kd_px_per_mm = 0.20f; cfg.max_kd_px_per_mm = 12.0f;
    // 粗修退出带 = 交付带：原料的"够用"标准是"残余能反算出位姿"，不是像素归零。
    cfg.coarse_u_px = ARM_RAW_QUICK_U_PX; cfg.coarse_v_px = ARM_RAW_QUICK_V_PX;
    cfg.fine_u_px = ARM_VIS_FINE_SETTLE_PX; cfg.fine_v_act_px = ARM_VIS_FINE_V_ACT_PX;
    cfg.final_u_px = ARM_VIS_DZ_PX; cfg.final_v_px = ARM_VIS_DZ_V_PX;
    cfg.coarse_max_psi_deg = ARM_RAW_COARSE_MAX_PSI_STEP_DEG;
    cfg.coarse_max_d_mm = ARM_RAW_COARSE_MAX_D_STEP_MM;
    cfg.coarse_max_px = ARM_RAW_COARSE_MAX_PX;
    cfg.coarse_couple_mm = ARM_RAW_COARSE_COUPLE_MM;   // 耦合门 ≥ 单步伸缩限幅
    cfg.coarse_damp = ARM_RAW_COARSE_DAMP;
    cfg.coupled_coarse = true; cfg.kd_first_replace = true;   // 首步按实测 kd 替换模型值
    cfg.absolute_coarse = true;   // 每步到绝对目标的闭环；连续速度的刹车段会把交付 d 打偏
    cfg.res_limited_exit = true;  // 转臂到机械分辨率（≤0.5°/无改善/≤20px）就按当前残余交付
    cfg.deliver_after_iters = 1;  // 残余进快速带且增益已实测 ⇒ 直接交付，再迭代是空转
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

uint8_t arm_raws_last_observed_color(void) { return s_last_obs_color; }

// ── 本批 palette（0x3F）：条数 = 批次件数 = action=12 的规格 ──────────────
// 相机侧 palette 在 RAM，进程重启就丢；丢了会退化成单帧判色（颜色帧间抖）⇒
// 每批下发后按回执校验，缺了就重发，不静默退化。
bool arm_raws_set_palette(const uint8_t *colors, uint8_t n) {
    s_palette_n = 0u;
    if (!colors || n != (uint8_t)ARM_RAW_PALETTE_MAX) return false;
    for (uint8_t i = 0; i < n; ++i) {
        if (colors[i] < 1u || colors[i] > 6u) return false;
        for (uint8_t j = 0; j < i; ++j) if (colors[j] == colors[i]) return false;
    }
    for (uint8_t i = 0; i < n; ++i) s_palette[i] = colors[i];
    s_palette_n = n;
    s_palette_sent_ms = millis() ? millis() : 1u;
    const bool sent = arm_cam_set_expected_palette(s_palette);
    LOG.printf("[RAW] 本批 palette：%u/%u/%u（%u 件；第i件→车载槽i）%s\n",
               (unsigned)s_palette[0], (unsigned)s_palette[1], (unsigned)s_palette[2],
               (unsigned)s_palette_n, sent ? "已下发" : "下发失败");
    return sent;
}
bool arm_raws_get_palette(uint8_t *out, uint8_t *n) {
    if (!out || s_palette_n == 0u) return false;
    for (uint8_t i = 0; i < s_palette_n; ++i) out[i] = s_palette[i];
    if (n) *n = s_palette_n;
    return true;
}
uint8_t arm_raws_palette_count(void) { return s_palette_n; }
// 回执校验 + 缺失重发：判据 = 相机对这次下发回过 ACK 且回显一致（不是定时重发）。
bool arm_raws_palette_ensure(void) {
    if (s_palette_n == 0u) return false;
    if (arm_cam_expected_palette_acked(s_palette, s_palette_sent_ms)) return true;
    static uint32_t s_last_warn_ms;
    const bool resend = arm_cam_set_expected_palette(s_palette);
    s_palette_sent_ms = millis() ? millis() : 1u;
    if ((uint32_t)(millis() - s_last_warn_ms) >= 1000u) {      // 打印限流 1s
        s_last_warn_ms = millis();
        LOG.printf("[RAW] palette 回执缺失 ⇒ 重发 %u/%u/%u（%s）\n",
                   (unsigned)s_palette[0], (unsigned)s_palette[1], (unsigned)s_palette[2],
                   resend ? "已下发" : "下发失败");
    }
    return false;
}

void arm_raws_cam_idle(void) {
    if (!s_peek_streaming) return;
    arm_cam_set_capture_mode(ARM_CAP_STANDBY);
    s_peek_streaming = false;
}

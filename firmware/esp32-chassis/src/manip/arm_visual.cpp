// 视觉对中策略：保视粗定位 → 下降缩小视场/放大目标 → 固定高度精对中。
// 计算与执行全在 arm 域；相机只测量，桥只启动/中止/读状态。
#include <Arduino.h>
#include <math.h>
#include <string.h>
#include "chassis_config.h"
#include "link/arm_cam.h"
#include "manip/arm.h"

struct VisualContext {
    uint8_t state, reason, preset_step, hold, iters, n_rings, ring_no;
    uint16_t w_px, h_px, psi_cmds;
    float u, v, psi_deg;
    int8_t psi_direction;
    uint8_t edge_sides, preset_retries;
    uint32_t t0, t_state, last_tick, command_ms, last_target_ms, frame_id;
    bool saw_frame, have_target, target_edge, scale_ready;
    float cu, cv;
    bool psi_pending, psi_quick;
    uint8_t psi_stable;
    float stable_cu, stable_cv;
    uint32_t psi_ms, quiet_ms, bad_shape_ms, fine_drive_ms, fine_drive_dur_ms;
    uint32_t psi_center_since;
    uint8_t psi_center_frames;
    uint8_t approach_phase, fine_n;
    bool fine_normalized, psi_seen;
    float approach_goal;
    // 逼近前的"稳定参考点"：用预置段实测的增益把这段修正算准（模型增益run-to-run差40%）。
    float approach_u0, approach_psi0;
    uint8_t land_n;
    float land_deg[12],land_u[12];
    uint16_t land_samples[12];
    float fine_cu[24], fine_cv[24];
    float psi_window_u[64];
    uint32_t psi_window_ms[64],psi_stable_since;
    uint8_t psi_window_n;
    uint32_t fine_since;
    bool fine_margin_ok;
    // 低位伸缩增益必须实测：B01在w=133测0.65px/mm，w≈220实测2.5..2.9px/mm（差4倍），
    // 按框宽线性外推会算大2.5倍脉冲 ⇒ 每次都在目标两侧来回。这里按"本窗vs上一窗"在线学。
    float kd_est, kd_prev_mv;
    int32_t kd_prev_d;
    bool kd_have_prev;
    // 落点不再改善 ⇒ 已到转臂分辨率/回差极限：停在验收带内交SETTLE，不再空转逼近（t68共10段）。
    float fine_best_u;
    uint8_t fine_stall;
    bool fine_seen_u;
};
static VisualContext s;
static arm_vis_status_t s_pub;
static arm_cam_item_t s_frame_items[ARM_CAM_MAX_ITEMS];
static uint8_t s_frame_n;
static uint32_t s_frame_age;
static arm_cam_item_t s_acq_log[12][ARM_CAM_MAX_ITEMS];
static uint8_t s_acq_n[12],s_acq_count;
static uint32_t s_acq_age[12];

static float clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}
static void publish(uint32_t now) {
    s_pub.state = s.state; s_pub.reason = s.reason;
    s_pub.n_rings = s.n_rings; s_pub.ring_no = s.ring_no;
    s_pub.hold = s.hold; s_pub.iters = s.iters;
    s_pub.u_err = (int16_t)lroundf(s.u); s_pub.v_err = (int16_t)lroundf(s.v);
    s_pub.w_px = s.w_px; s_pub.h_px = s.h_px;
    s_pub.psi_deg = (uint8_t)lroundf(s.psi_deg); // 仅兼容显示，不作为执行反馈
    s_pub.d_counts = arm_get_pos(ARM_AXIS_EXTEND);
    s_pub.z_counts = arm_get_pos(ARM_AXIS_LIFT);
    s_pub.elapsed_ms = now - s.t0;
}
static void stop_velocity(void) {
    arm_servo_release(ARM_AXIS_EXTEND);
    arm_servo_release(ARM_AXIS_LIFT);
}
static void finish(uint8_t reason) {
    stop_velocity();
    // 失败还要停止预置的绝对目标运动；不能只摘连续速度模式。
    if (reason != ARM_VIS_R_OK) arm_stop_all();
    if (reason == ARM_VIS_R_OK &&
        (arm_axis_failed(ARM_AXIS_LIFT) || arm_axis_failed(ARM_AXIS_EXTEND))) {
        reason = ARM_VIS_R_MOVE_FAIL; arm_stop_all();
    }
    s.reason = reason;
    s.state = reason == ARM_VIS_R_OK ? ARM_VIS_DONE : ARM_VIS_FAIL;
    arm_cam_set_capture_mode(ARM_CAP_STANDBY);
    publish(millis());
    for(uint8_t i=0;i<s.land_n;++i)Serial.printf("[AL] psi=%.3f u=%.3f\n",(double)s.land_deg[i],(double)s.land_u[i]);
    for(uint8_t j=0;j<s_acq_count;++j){
        Serial.printf("[AQ] f%u age%lu",j,(unsigned long)s_acq_age[j]);
        for(uint8_t i=0;i<s_acq_n[j];++i){const auto &v=s_acq_log[j][i];
            Serial.printf(" (%.3f,%.3f,%u,%u,s%u,no%u,f%02x)",(double)v.cu_px,(double)v.cv_px,v.w_px,v.h_px,v.score_pct,v.ring_no,v.flags);}
        Serial.println();
    }
    Serial.printf("[AV] %s reason=%u u=%.1f v=%.1f w=%u 环=%u psi=%.2f cmds=%u z=%ld d=%ld t=%lums\n",
                  reason == ARM_VIS_R_OK ? "DONE" : "FAIL", reason,
                  (double)s.u, (double)s.v, s.w_px, s.n_rings, (double)s.psi_deg,
                  s.psi_cmds, (long)s_pub.z_counts, (long)s_pub.d_counts,
                  (unsigned long)s_pub.elapsed_ms);
}
static void enter(uint8_t state) {
    s.state = state; s.t_state = millis(); s.hold = 0; s.quiet_ms = 0; s.fine_n = 0; s.fine_since=0; s.fine_drive_ms = 0; s.fine_drive_dur_ms = 0;
    if(state!=ARM_VIS_SETTLE)s.fine_margin_ok=false;
    Serial.printf("[AV] -> %s u=%.1f v=%.1f w=%u 环=%u z=%ld\n",
                  arm_vis_state_name(state), (double)s.u, (double)s.v,
                  s.w_px, s.n_rings, (long)arm_get_pos(ARM_AXIS_LIFT));
}
static bool velocity(arm_axis_t axis, float mm_s) {
    if(mm_s!=0){s.fine_margin_ok=false;s.fine_n=0;s.fine_since=0;}
    if (arm_servo_velocity(axis, mm_s)) return true;
    Serial.printf("[AV!] @velocity axis=%d %.2fmm/s u=%.1f v=%.1f\n",(int)axis,(double)mm_s,(double)s.u,(double)s.v);
    finish(ARM_VIS_R_MOVE_FAIL);
    return false;
}
static bool lift_can_descend(void) {
    return arm_get_pos(ARM_AXIS_LIFT) < ARM_LIFT_MAX_PULSES - ARM_SERVO_VEL_MARGIN_C2;
}
static float k_psi(void) {
    return ARM_VIS_K_PSI * (float)s.w_px / ARM_VIS_CAL_W_PX;
}
// 每次只给一个完整角度目标。没有最小 1.5° 强推，也没有固定三次后收手。
static bool command_psi(float delta, bool visual, bool quick = false) {
    const float want = s.psi_deg + delta;
    if (want < ARM_ROT_MIN_DEG || want > ARM_ROT_MAX_DEG ||
        !arm_rot_set_deg(want)) { Serial.printf("[AV!] @command_psi want=%.2f cur=%.2f cal=%d\n",(double)want,(double)s.psi_deg,(int)arm_is_calibrated()); finish(ARM_VIS_R_MOVE_FAIL); return false; }
    s.psi_direction = delta > 0.0f ? 1 : (delta < 0.0f ? -1 : s.psi_direction);
    s.psi_deg = want; s.psi_cmds++; s.command_ms = millis();
    s.psi_pending = visual; s.psi_quick = quick; s.psi_ms = millis(); s.psi_stable = 0; s.psi_seen = false;
    s.psi_center_since=0;s.psi_center_frames=0;s.fine_margin_ok=false;
    s.psi_window_n=0;s.psi_stable_since=0;
    s.stable_cu = s.cu; s.stable_cv = s.cv;
    if (visual) ++s.iters;
    return true;
}
static bool single_large(void);
static bool centered(void);
static void record_landing(float mu);
static float gain_psi_use(void);
static float learned_gain_psi(void);
// busy仅模型估计；实际响应+逐帧合格稳定窗可提前完成最终观察，绝不以均值放行。
static bool psi_ready(uint32_t now) {
    if (!s.psi_pending) return !arm_rot_busy();
    // 固定方向逼近的"高侧预置"只是给最终减角一个同向起点：等伺服把绝对目标走完即可，
    // 结构余振不影响落点，没必要再套一整段稳定窗（每段省~1.5s，实测精修常卡在这里）。
    if (s.psi_quick) {
        if (now - s.psi_ms < ARM_VIS_PSI_OBSERVE_MS) return false;
        s.psi_pending = false; return true;
    }
    if ((s.cu-s.stable_cu)*s.psi_direction >= 2) s.psi_seen=true;
    if (!s.psi_seen && now-s.psi_ms>ARM_VIS_PSI_RESPONSE_TIMEOUT_MS) {
        finish(ARM_VIS_R_MOVE_FAIL);return false;
    }
    if(arm_rot_busy() || !s.psi_seen || now-s.psi_ms<ARM_VIS_PSI_OBSERVE_MS){
        s.psi_window_n=0;s.psi_stable_since=0;return false;
    }
    const uint32_t sample_ms=now-s_frame_age; // 接收时间，不把FIFO补消费时刻当独立采样时间
    while(s.psi_window_n && sample_ms-s.psi_window_ms[0]>ARM_VIS_PSI_WINDOW_MS+100){
        --s.psi_window_n;
        memmove(s.psi_window_u,s.psi_window_u+1,s.psi_window_n*sizeof(float));
        memmove(s.psi_window_ms,s.psi_window_ms+1,s.psi_window_n*sizeof(uint32_t));
    }
    if(s.psi_window_n==64){
        --s.psi_window_n;
        memmove(s.psi_window_u,s.psi_window_u+1,s.psi_window_n*sizeof(float));
        memmove(s.psi_window_ms,s.psi_window_ms+1,s.psi_window_n*sizeof(uint32_t));
    }
    s.psi_window_u[s.psi_window_n]=s.cu;s.psi_window_ms[s.psi_window_n++]=sample_ms;
    if(s.psi_window_n<20 || sample_ms-s.psi_window_ms[0]<ARM_VIS_PSI_WINDOW_MS)return false;
    const uint32_t mid=s.psi_window_ms[0]+(sample_ms-s.psi_window_ms[0])/2;
    float left=0,right=0,sum=0,sq=0;uint8_t nl=0,nr=0;
    for(uint8_t i=0;i<s.psi_window_n;++i){
        const float u=s.psi_window_u[i];sum+=u;sq+=u*u;
        if(s.psi_window_ms[i]<mid){left+=u;++nl;}else{right+=u;++nr;}
    }
    if(nl<8 || nr<8)return false;
    const float mean=sum/s.psi_window_n;
    const float sd=sqrtf(fmaxf(0,sq/s.psi_window_n-mean*mean));
    const float drift=fabsf(left/nl-right/nr)*2000.0f/(sample_ms-s.psi_window_ms[0]);
    if(drift>ARM_VIS_PSI_DRIFT_PX_S || sd>ARM_VIS_PSI_STABLE_SD_PX){s.psi_stable_since=0;return false;}
    if(s.psi_stable_since==0)s.psi_stable_since=now;
    if(now-s.psi_stable_since<ARM_VIS_SETTLE_MS)return false;
    s.psi_pending=false;return true;
}
static bool shape_ok(uint16_t w, uint16_t h) {
    if (w == 0 || h == 0) return false;
    return (float)(w > h ? w : h) <= (float)(w < h ? w : h) * ARM_VIS_BOX_ASPECT_MAX;
}
// 8px是近边预警；1px硬触边或近边形状异常才恢复，不能移动已精准示教的完整框。
static uint8_t edge_sides(const arm_cam_item_t &it) {
    const uint8_t hint = it.flags & ARM_CAM_IF_EDGE_MASK;
    uint8_t near = hint, clipped = 0;
    const float half_w = it.w_px * 0.5f, half_h = it.h_px * 0.5f;
    const float l = it.cu_px - half_w, r = it.cu_px + half_w;
    const float t = it.cv_px - half_h, b = it.cv_px + half_h;
    if (l <= ARM_VIS_EDGE_MARGIN_PX) near |= ARM_CAM_IF_EDGE_LEFT;
    if (r >= ARM_VIS_IMAGE_W_PX - ARM_VIS_EDGE_MARGIN_PX) near |= ARM_CAM_IF_EDGE_RIGHT;
    if (t <= ARM_VIS_EDGE_MARGIN_PX) near |= ARM_CAM_IF_EDGE_TOP;
    if (b >= ARM_VIS_IMAGE_H_PX - ARM_VIS_EDGE_MARGIN_PX) near |= ARM_CAM_IF_EDGE_BOTTOM;
    if (l <= ARM_VIS_CLIP_MARGIN_PX) clipped |= ARM_CAM_IF_EDGE_LEFT;
    if (r >= ARM_VIS_IMAGE_W_PX - ARM_VIS_CLIP_MARGIN_PX) clipped |= ARM_CAM_IF_EDGE_RIGHT;
    if (t <= ARM_VIS_CLIP_MARGIN_PX) clipped |= ARM_CAM_IF_EDGE_TOP;
    if (b >= ARM_VIS_IMAGE_H_PX - ARM_VIS_CLIP_MARGIN_PX) clipped |= ARM_CAM_IF_EDGE_BOTTOM;
    // 饱和大框可能无法靠编码尺寸还原双对边；源端双边预警不可据中心猜向。
    if ((near & (ARM_CAM_IF_EDGE_LEFT | ARM_CAM_IF_EDGE_RIGHT)) ==
                (ARM_CAM_IF_EDGE_LEFT | ARM_CAM_IF_EDGE_RIGHT) ||
        (near & (ARM_CAM_IF_EDGE_TOP | ARM_CAM_IF_EDGE_BOTTOM)) ==
                (ARM_CAM_IF_EDGE_TOP | ARM_CAM_IF_EDGE_BOTTOM)) return near;
    return shape_ok(it.w_px, it.h_px) ? clipped : (uint8_t)(near | clipped);
}
static bool is_ring(const arm_cam_item_t &it) {
    return (it.flags & ARM_CAM_IF_VALID) && !(it.flags & ARM_CAM_IF_IS_BALL);
}
// 只在新 VISION_RESULT 上调用。计数包含贴边/低分的其他有效环，不靠过滤凑单环。
// 首选完整大框；只有贴边框时允许粗保视，不允许拿截断中心精修。
// 一旦锁定，丢失时停车等待原目标，绝不自动改追另一环。
static bool read_target(void) {
    const arm_cam_item_t *items=s_frame_items;const uint8_t n=s_frame_n;
    if(s_frame_age>ARM_CAM_FRAME_TTL_MS)return false;
    s.saw_frame = true; s.n_rings = 0;
    int best = -1; float best_dist = ARM_VIS_TRACK_GATE_PX * ARM_VIS_TRACK_GATE_PX;
    uint32_t area_max = 0; bool full_found = false;
    for (uint8_t i = 0; i < n; ++i) {
        const arm_cam_item_t &it = items[i];
        if (!is_ring(it)) continue;
        ++s.n_rings;
        if (it.score_pct < ARM_VIS_MIN_SCORE || it.w_px == 0 || it.h_px == 0) continue;
        if (s.have_target) {
            // 正常逐帧尺度变化很小；不能把邻近的小框认作刚才的大目标。
            // 半环收回视野时短边会恢复近2倍，不能按完整框尺度门把原目标跟丢。
            const bool recovering = s.target_edge;
            // 新候选贴边不等于原目标正在恢复；完整框不能突然长到1.6..3倍换成背景。
            const float low = recovering ? 0.35f : 0.5f, high = recovering ? 3.0f : 1.30f;
            if (it.w_px < s.w_px * low || it.w_px > s.w_px * high ||
                it.h_px < s.h_px * low || it.h_px > s.h_px * high) continue;
            const float dx = it.cu_px-s.cu, dy=it.cv_px-s.cv;
            const float d2=dx*dx+dy*dy;
            if (d2 < best_dist) { best_dist = d2; best = i; }
        } else {
            const bool full = edge_sides(it) == 0 && shape_ok(it.w_px, it.h_px) &&
                              it.w_px >= ARM_VIS_ACQUIRE_MIN_PX && it.h_px >= ARM_VIS_ACQUIRE_MIN_PX;
            const uint32_t area = (uint32_t)it.w_px * it.h_px;
            if ((full && !full_found) || (full == full_found && (best < 0 || area > area_max))) {
                best = i; area_max = area; full_found = full;
            }
        }
    }
    if (best < 0) return false;
    if(s.state==ARM_VIS_ACQUIRE && !s.have_target && !full_found && millis()-s.t_state<ARM_VIS_ACQUIRE_FULL_MS) return false;
    const arm_cam_item_t &t = items[best];
    if (edge_sides(t) == 0 && !shape_ok(t.w_px, t.h_px)) {
        // 非截断的异常大框不能改写可信跟踪锚；否则原目标恢复后被尺寸门拒绝。
        return false; // 丢失窗口统一停轴/限时，不逐帧打印
    }
    s.have_target = true; s.cu = t.cu_px; s.cv = t.cv_px;
    s.u = (float)t.cu_px - ARM_VIS_CX_PX; s.v = (float)t.cv_px - ARM_VIS_CY_PX;
    s.w_px = t.w_px; s.h_px = t.h_px; s.ring_no = t.ring_no;
    s.edge_sides = edge_sides(t);
    s.target_edge = s.edge_sides != 0; // bit3仅近边预警，不能单独否定完整精准框
    s.last_target_ms = millis();
    return true;
}
static float coarse_u_band(void) {
    // 下降前按预期大框预留左右余量；参考点偏左，不能照搬对称40px窗口。
    const float half = fmaxf((float)s.w_px, ARM_VIS_TARGET_W_PX) * 0.5f;
    return fmaxf(2.0f, fminf(ARM_VIS_COARSE_PX,
        fminf(ARM_VIS_CX_PX - half - ARM_VIS_EDGE_MARGIN_PX,
              ARM_VIS_IMAGE_W_PX - ARM_VIS_CX_PX - half - ARM_VIS_EDGE_MARGIN_PX)));
}
static bool coarse_needed(void) {
    return s.target_edge || fabsf(s.u) > coarse_u_band() || fabsf(s.v) > ARM_VIS_COARSE_V_PX;
}
static bool single_large(void) {
    const float min_side = ARM_VIS_TARGET_W_PX * ARM_VIS_BOX_MIN_FRAC;
    return s.n_rings == 1 && !s.target_edge && shape_ok(s.w_px, s.h_px) &&
           (s.scale_ready || s.w_px >= ARM_VIS_TARGET_W_PX - ARM_VIS_RANGE_TOL_PX) &&
           s.w_px >= min_side && s.h_px >= min_side &&
           s.w_px <= ARM_VIS_BOX_MAX_PX && s.h_px <= ARM_VIS_BOX_MAX_PX;
}
static bool centered(void) {
    return fabsf(s.u) <= ARM_VIS_DZ_PX && fabsf(s.v) <= ARM_VIS_DZ_PX;
}
static bool drive_extend(float band, float gain = ARM_VIS_V_D_PER_PX) {
    const float vd = fabsf(s.v) <= band ? 0.0f :
        clampf(s.v * gain, -ARM_VIS_V_D_MAX, ARM_VIS_V_D_MAX);
    return velocity(ARM_AXIS_EXTEND, vd);
}
static void do_preset(uint32_t now) {
    // 只核对本轮已发轴的故障；新预置命令由arm清除其旧锁存，允许显式重试。
    if ((s.preset_step >= 1 && arm_axis_failed(ARM_AXIS_LIFT)) ||
        (s.preset_step >= 3 && arm_axis_failed(ARM_AXIS_EXTEND))) {
        finish(ARM_VIS_R_MOVE_FAIL); return;
    }
    if (arm_axis_busy(ARM_AXIS_LIFT) || arm_axis_busy(ARM_AXIS_EXTEND) || arm_rot_busy() ||
        now - s.command_ms < ARM_VIS_CMD_HOLD_MS) return;
    switch (s.preset_step) {
    case 0: {
        // 高处转臂：先升到采集高度，再一次下发180°，最后伸缩取中。
        const int32_t z = (int32_t)lroundf(ARM_VIS_Z_START_MM * ARM_LIFT_COUNTS_PER_MM);
        if (!arm_move(ARM_AXIS_LIFT, z, ARM_MOVE_RPM)) { finish(ARM_VIS_R_MOVE_FAIL); return; }
        s.command_ms = now; ++s.preset_step;
        Serial.printf("[AV] 预置① z=%ld\n", (long)z); break;
    }
    case 1:
        if (!command_psi(ARM_VIS_PSI_OUT_DEG - s.psi_deg, false)) return;
        ++s.preset_step; Serial.println("[AV] 预置② psi=180 一次到位"); break;
    case 2:
        if (now - s.command_ms < ARM_VIS_PSI_OBSERVE_MS) return;
        if (!arm_move(ARM_AXIS_EXTEND, ARM_VIS_D_MID_COUNTS, ARM_MOVE_RPM)) {
            finish(ARM_VIS_R_MOVE_FAIL); return;
        }
        s.command_ms = now; ++s.preset_step;
        Serial.printf("[AV] 预置③ d=%ld\n", (long)ARM_VIS_D_MID_COUNTS); break;
    case 3:
        // 高位完成大转臂后下降到实测可信观察高度，再开启视觉，避免在小环/背景伪框下锁目标。
        if(!arm_move(ARM_AXIS_LIFT,(int32_t)lroundf(ARM_VIS_Z_ACQUIRE_MM*ARM_LIFT_COUNTS_PER_MM),ARM_MOVE_RPM)){finish(ARM_VIS_R_MOVE_FAIL);return;}
        s.command_ms=now;++s.preset_step;
        Serial.printf("[AV] 预置④ 观察高度 %.2fmm\n",(double)ARM_VIS_Z_ACQUIRE_MM);break;
    default:
        // 真正核对两个方向的残差，不因 busy=false 就跳过未到位预置。
        const int32_t z_target = (int32_t)lroundf(ARM_VIS_Z_ACQUIRE_MM * ARM_LIFT_COUNTS_PER_MM);
        const bool ext_out = abs(arm_get_pos(ARM_AXIS_EXTEND) - ARM_VIS_D_MID_COUNTS) > ARM_SERVO_DEAD_COUNTS;
        const bool lift_out = abs(arm_get_pos(ARM_AXIS_LIFT) - z_target) > ARM_SERVO_DEAD_COUNTS;
        if (ext_out || lift_out) {
            if (s.preset_retries >= 2) { finish(ARM_VIS_R_MOVE_FAIL); return; }
            ++s.preset_retries;
            Serial.printf("[AV] 预置停车复核超差，纠正原目标 #%u z=%ld d=%ld\n", s.preset_retries,
                          (long)arm_get_pos(ARM_AXIS_LIFT), (long)arm_get_pos(ARM_AXIS_EXTEND));
            if ((lift_out && !arm_move(ARM_AXIS_LIFT, z_target, ARM_MOVE_RPM)) ||
                (ext_out && !arm_move(ARM_AXIS_EXTEND, ARM_VIS_D_MID_COUNTS, ARM_MOVE_RPM))) {
                finish(ARM_VIS_R_MOVE_FAIL); return;
            }
            s.command_ms = now; return;
        }
        arm_cam_clear_queue();
        s.frame_id = arm_cam_stats()->vision; // 预置前缓存不能成为首帧
        if (!arm_cam_set_capture_mode(ARM_CAP_PERIODIC)) { finish(ARM_VIS_R_NO_FRAME); return; }
        s.last_target_ms = now; enter(ARM_VIS_ACQUIRE); break;
    }
}
static void do_coarse(uint32_t now) {
    // 粗定位仅保留目标：单条大修正，绝不做精修探测/斜坡拆分。
    if (!psi_ready(now)) { stop_velocity(); return; }
    if (!coarse_needed()) { stop_velocity(); enter(ARM_VIS_RANGE); return; }
    if (s.target_edge) {
        arm_servo_release(ARM_AXIS_LIFT); s.scale_ready = false;
        const bool left = s.edge_sides & ARM_CAM_IF_EDGE_LEFT;
        const bool right = s.edge_sides & ARM_CAM_IF_EDGE_RIGHT;
        const bool top = s.edge_sides & ARM_CAM_IF_EDGE_TOP;
        const bool bottom = s.edge_sides & ARM_CAM_IF_EDGE_BOTTOM;
        if ((left && right) || (top && bottom) || s.edge_sides == 0) {
            finish(ARM_VIS_R_NO_RING); return; // 双对边/无方向不能盲猜
        }
        if (left || right) {
            // 右贴边→视野右移→内容左移→ψ减；左贴边反之。角落先水平，之后纵向。
            arm_servo_release(ARM_AXIS_EXTEND);
            if (s.iters >= ARM_VIS_MAX_ITERS) { finish(ARM_VIS_R_TIMEOUT); return; }
            command_psi(right ? -ARM_VIS_EDGE_PSI_DEG : ARM_VIS_EDGE_PSI_DEG, true);
        } else {
            // 下贴边→d缩回让内容上移；上贴边→d伸出。不用截断框中心算速度。
            velocity(ARM_AXIS_EXTEND, bottom ? ARM_VIS_EDGE_D_MM_S : -ARM_VIS_EDGE_D_MM_S);
        }
        return;
    }
    if (!drive_extend(ARM_VIS_COARSE_V_PX)) return;
    if (fabsf(s.u) > coarse_u_band()) {
        if (fabsf(s.u) > ARM_VIS_DZ_PX) {
            stop_velocity();
            // 粗保视在高处，实测增益与B01模型接近（t59记录4.6px/°，模型4.8），直接用模型。
            // 不进落点记录：粗保视指令方向不定，混进精修的"同向逼近"落点会把零点插值带偏。
            float goal=s.psi_deg+clampf(-s.u/k_psi(),
                                        -ARM_VIS_PSI_COARSE_MAX_DEG,ARM_VIS_PSI_COARSE_MAX_DEG);
            if(fabsf(arm_rot_quantized_deg(goal)-arm_rot_quantized_deg(s.psi_deg))<0.01f)
                goal=s.psi_deg+(s.u>0?-ARM_VIS_PSI_MIN_STEP_DEG:ARM_VIS_PSI_MIN_STEP_DEG);
            command_psi(goal-s.psi_deg,true);
        }
    }
}
static void do_descend(uint32_t now) {
    // 已到低位的舵机修正必须先观察完，不能因短暂多环而插入粗修覆盖目标。
    if (!psi_ready(now)) { stop_velocity(); return; }
    // 下降只满足最小测量尺度+单环；排他降得更低后绝不反向升回固定框宽。
    if (coarse_needed()) { stop_velocity(); enter(ARM_VIS_COARSE); return; }
    if (single_large()) { s.scale_ready = true; s.fine_best_u=1e9f; s.fine_stall=0; s.fine_seen_u=false; stop_velocity(); enter(ARM_VIS_FINE); return; }
    // 已完整且单环的大框可验收；230只阻止未达标时继续下降，不能否定当前示教位置。
    if (!lift_can_descend() || s.w_px >= ARM_VIS_MAX_W_PX || s.h_px >= ARM_VIS_MAX_W_PX) {
        Serial.printf("[AV!] @descend_limit can=%d w=%u h=%u rings=%u z=%ld\n",(int)lift_can_descend(),s.w_px,s.h_px,s.n_rings,(long)arm_get_pos(ARM_AXIS_LIFT));
        finish(s.n_rings > 1 ? ARM_VIS_R_MULTI_RING : ARM_VIS_R_MOVE_FAIL); return;
    }
    if (!drive_extend(ARM_VIS_V_STOP_V_PX)) return;
    const float remain = ARM_VIS_TARGET_W_PX - (float)s.w_px;
    const float vz = remain > ARM_VIS_RANGE_TOL_PX ?
        clampf(remain * ARM_VIS_V_Z_PER_PX, ARM_VIS_V_Z_EXCL_MM_S, ARM_VIS_V_Z_MAX) :
        ARM_VIS_V_Z_EXCL_MM_S;
    if (s.state == ARM_VIS_RANGE && remain <= ARM_VIS_RANGE_TOL_PX) enter(ARM_VIS_EXCLUSIVE);
    velocity(ARM_AXIS_LIFT, vz);
}
static bool begin_approach(float goal) {
    goal=arm_rot_quantized_deg(goal);
    const float preload=fmaxf(goal,s.psi_deg)+ARM_VIS_PSI_APPROACH_DEG;
    if (goal < ARM_ROT_MIN_DEG || preload > ARM_ROT_MAX_DEG) {
        Serial.printf("[AV!] @approach goal=%.2f preload=%.2f\n",(double)goal,(double)preload);
        finish(ARM_VIS_R_MOVE_FAIL); return false;
    }
    s.approach_goal=goal;s.approach_phase=1;s.fine_n=0;
    s.approach_u0=s.u;s.approach_psi0=s.psi_deg;
    stop_velocity();
    return command_psi(preload-s.psi_deg,true,true); // 预置段快速放行；两段都有>=2°完整行程
}

// ── 低位精修判据（策略核心，2026-10-11 重写）────────────────────────
// 终止判据 = 窗口均值进"半格带"且抖动不大；不再用 mean+k·σ≤DZ：静止σ本身
// 0.4..0.7px，该式对均值的要求会变成负数，实测终态已在±2px内仍空转到30s。
static bool fine_window_ok(float mu,float mv,float su,float sv){
    // 纵向闸用"动作门限"同一个值：否则会出现"不达标但又不动作"的死循环。
    return fabsf(mu)<=ARM_VIS_FINE_SETTLE_PX && fabsf(mv)<=ARM_VIS_FINE_V_ACT_PX &&
           su<=ARM_VIS_FINE_SIGMA_MAX_PX && sv<=ARM_VIS_FINE_SIGMA_MAX_PX;
}
// 纵向像素↔伸缩位移：B01在w=133测得0.65px/mm，按当前框宽线性换算。
static float k_d_px_per_mm(void){
    return s.kd_est>0.1f ? s.kd_est : ARM_VIS_K_D*(float)s.w_px/ARM_VIS_K_D_CAL_W_PX;
}
// 低位伸缩：按残差换算位移、一次有界脉冲后停车重测。
// 旧实现 gain×px×120ms ≈ 0.06px，等于没动，纵向残差永远消不掉。
static bool fine_drive_extend(float mv){
    const float mm=fabsf(mv)/k_d_px_per_mm();
    const float sp=clampf(fabsf(mv)*ARM_VIS_FINE_V_D_PER_PX,
                          ARM_VIS_FINE_D_MM_S_MIN,ARM_VIS_FINE_D_MM_S);
    const float ms=clampf(mm/sp*1000.0f,
                          ARM_VIS_FINE_D_PULSE_MS,ARM_VIS_FINE_D_PULSE_MAX_MS);
    if(!velocity(ARM_AXIS_EXTEND,mv>0?sp:-sp))return false;
    s.fine_drive_ms=millis();s.fine_drive_dur_ms=(uint32_t)ms;
    // 每次低位伸缩决策打一行：脉冲参数与产生它的残差必须能对上，否则调参无依据。
    Serial.printf("[AV] EXT脉冲 v=%.2fpx kd=%.3fpx/mm %.1fmm/s %lums %s 起点d=%ld\n",(double)mv,
                  (double)k_d_px_per_mm(),(double)sp,(unsigned long)ms,mv>0?"缩回":"伸出",
                  (long)arm_get_pos(ARM_AXIS_EXTEND));
    return true;
}
// 记录"本档位实测落点"；同一档位多次测量取平均，供下次选角度。
static void record_landing(float mu){
    if(s.land_n==0 || fabsf(s.land_deg[s.land_n-1]-s.psi_deg)>0.005f){
        if(s.land_n<12){s.land_deg[s.land_n]=s.psi_deg;s.land_u[s.land_n]=mu;s.land_samples[s.land_n]=1;++s.land_n;}
    }else{const int j=s.land_n-1;s.land_u[j]=(s.land_u[j]*s.land_samples[j]+mu)/(s.land_samples[j]+1);++s.land_samples[j];}
}
// 实测局部增益：用最近两次"角度差足够大"的落点求斜率；没有就返回0。
static float learned_gain_psi(void){
    for(int i=s.land_n-1;i>=1;--i)
        for(int j=i-1;j>=0;--j){
            const float dd=s.land_deg[i]-s.land_deg[j],du=s.land_u[i]-s.land_u[j];
            if(fabsf(dd)>0.25f && fabsf(du)>1.0f){
                const float g=du/dd;
                if(g>1.0f && g<20.0f)return g;
            }
        }
    return 0.0f;
}
// 用于决策的增益：有实测就用实测；只有模型时先除以先验阻尼（模型偏低约30%）。
static float gain_psi_use(void){
    const float g=learned_gain_psi();
    return g>0.0f ? g : k_psi()/ARM_VIS_PSI_PRIOR_DAMP;
}
// 目标角：两侧落点都有就线性内插过零点，否则按局部增益一步修正。
static float psi_goal_from_records(float mu){
    int neg=-1,pos=-1;
    for(int i=0;i<s.land_n;++i){
        if(s.land_u[i]<=0 && (neg<0 || fabsf(s.land_u[i])<fabsf(s.land_u[neg])))neg=i;
        if(s.land_u[i]>0  && (pos<0 || fabsf(s.land_u[i])<fabsf(s.land_u[pos])))pos=i;
    }
    if(neg>=0 && pos>=0 && fabsf(s.land_deg[pos]-s.land_deg[neg])>0.05f){
        const float lo=s.land_deg[neg],hi=s.land_deg[pos];
        return lo+(hi-lo)*(0.0f-s.land_u[neg])/(s.land_u[pos]-s.land_u[neg]);
    }
    return s.psi_deg-mu/gain_psi_use();
}
static void do_fine(uint32_t now) {
    if (!single_large()) { stop_velocity(); s.fine_n=0; enter(ARM_VIS_RANGE); return; }
    arm_servo_release(ARM_AXIS_LIFT);
    if (!psi_ready(now)) { arm_servo_release(ARM_AXIS_EXTEND); return; }
    if (s.approach_phase == 1) {
        // ⛔ 不能用"预置段实测增益"重算最终目标：预置是加角（上向），最终段是减角（下向），
        //    实测两者斜率差~50%（t73：上向4.25px/°、下向6.7px/°）⇒ 会把目标算过头。
        //    有意义的实测增益只能来自同向（减角）落点，即下方 record/割线那一套。
        s.approach_phase=2;
        command_psi(s.approach_goal-s.psi_deg,true);return; // 完整高侧预置后固定减角一条到最终目标
    }
    if (s.approach_phase == 2) {
        s.approach_phase=0;s.fine_normalized=true;s.fine_n=0;s.quiet_ms=now;
        return;
    }
    // EXT不因单帧出带永久抢占水平：一次有界位移脉冲后停车采样，再决策。
    if (s.fine_drive_ms != 0) {
        if (now-s.fine_drive_ms < s.fine_drive_dur_ms) return;
        arm_servo_release(ARM_AXIS_EXTEND);s.fine_drive_ms=0;s.fine_drive_dur_ms=0;s.quiet_ms=now;s.fine_n=0;return;
    }
    arm_servo_release(ARM_AXIS_EXTEND);
    if(s.quiet_ms==0)s.quiet_ms=now;
    if(now-s.quiet_ms<ARM_VIS_CMD_HOLD_MS)return;
    if(s.fine_n==0)s.fine_since=now;
    if(s.fine_n==24){
        memmove(s.fine_cu,s.fine_cu+1,23*sizeof(float));
        memmove(s.fine_cv,s.fine_cv+1,23*sizeof(float));s.fine_n=23;
    }
    s.fine_cu[s.fine_n]=s.u;s.fine_cv[s.fine_n]=s.v;
    if(++s.fine_n<24 || now-s.fine_since<ARM_VIS_FINE_WINDOW_MS)return;
    float mu=0,mv=0;for(int i=0;i<24;++i){mu+=s.fine_cu[i];mv+=s.fine_cv[i];}
    mu/=24;mv/=24;
    float vu=0,vv=0;for(int i=0;i<24;++i){vu+=(s.fine_cu[i]-mu)*(s.fine_cu[i]-mu);vv+=(s.fine_cv[i]-mv)*(s.fine_cv[i]-mv);}
    const float su=sqrtf(vu/24),sv=sqrtf(vv/24);
    s.fine_n=0;s.fine_since=0;
    // 实测伸缩增益：只有本窗与上一窗之间确实动过伸缩才算，Δd足够大才有信噪比。
    const int32_t d_now=arm_get_pos(ARM_AXIS_EXTEND);
    if(s.kd_have_prev){
        const float dd_mm=(float)(d_now-s.kd_prev_d)/ARM_EXTEND_COUNTS_PER_MM;
        if(fabsf(dd_mm)>0.5f){ // 位移太小则信噪比不足，宁可不更新（t63曾把2.6估成4.1）
            const float kd=fabsf((mv-s.kd_prev_mv)/dd_mm);
            if(kd>0.3f && kd<8.0f) s.kd_est=clampf(0.7f*s.kd_est+0.3f*kd,0.3f,8.0f);
        }
    }
    s.kd_prev_d=d_now;s.kd_prev_mv=mv;s.kd_have_prev=true;
    // 记录"最好落点/连续无改善次数"：转臂在小角度上可能根本不动，反复逼近只是空耗时间。
    const float au=fabsf(mu);
    if(au < s.fine_best_u - ARM_VIS_FINE_IMPROVE_PX){s.fine_best_u=au;s.fine_stall=0;}
    else if(s.fine_seen_u){if(s.fine_stall<200)++s.fine_stall;}
    s.fine_seen_u=true;
    // 统计只决定"该动谁"；最终放行仍是SETTLE逐新帧±2px+单环+几何，不用均值代替验收。
    s.fine_margin_ok=fine_window_ok(mu,mv,su,sv);
    Serial.printf("[AV] 精修窗 mu=%.2f mv=%.2f su=%.2f sv=%.2f %s d=%ld z=%ld\n",(double)mu,(double)mv,
                  (double)su,(double)sv,s.fine_margin_ok?"->SETTLE":"->动作",
                  (long)arm_get_pos(ARM_AXIS_EXTEND),(long)arm_get_pos(ARM_AXIS_LIFT));
    // ① 已进半格带：停稳交SETTLE判定（每帧±2px、单环、宽高比、贴边仍全部成立）。
    if(s.fine_margin_ok && centered()){stop_velocity();enter(ARM_VIS_SETTLE);return;}
    // ② 纵向优先：按残差换算伸缩位移，一次有界脉冲后重测，再交给转臂。
    if(fabsf(mv)>ARM_VIS_FINE_V_ACT_PX){fine_drive_extend(mv);return;}
    // ③ 水平：记录本档位实测落点→选下一个可执行档位；已是最优档不原地重发。
    if(fabsf(mu)>ARM_VIS_FINE_SETTLE_PX){
        if(s.iters>=ARM_VIS_MAX_ITERS){finish(ARM_VIS_R_TIMEOUT);return;}
        // 已在验收带内、且上一段逼近没能改善落点 ⇒ 到机构极限，交SETTLE逐帧判，不再空转。
        if(au<=ARM_VIS_DZ_PX && s.fine_stall>=1){s.fine_margin_ok=true;stop_velocity();enter(ARM_VIS_SETTLE);return;}
        // 连续多段逼近都改不动落点：转臂回差/分辨率到极限，快速失败，不空耗到总超时。
        if(s.fine_stall>=3){
            Serial.printf("[AV!] 逼近停滞 mu=%.2f stall=%u\n",(double)mu,(unsigned)s.fine_stall);
            finish(ARM_VIS_R_MOVE_FAIL);return;
        }
        record_landing(mu);
        const float cur=arm_rot_quantized_deg(s.psi_deg);
        float goal=arm_rot_quantized_deg(psi_goal_from_records(mu));
        if(fabsf(goal-cur)<0.01f){
            // 目标量化回本档：若已在验收带内就地交SETTLE；否则只推进一个PWM步。
            if(fabsf(mu)<=ARM_VIS_FINE_ACCEPT_PX){s.fine_margin_ok=true;stop_velocity();enter(ARM_VIS_SETTLE);return;}
            goal=arm_rot_quantized_deg(s.psi_deg+(mu>0 ? -ARM_VIS_PSI_MIN_STEP_DEG : ARM_VIS_PSI_MIN_STEP_DEG));
            if(fabsf(goal-cur)<0.01f){s.fine_margin_ok=true;stop_velocity();enter(ARM_VIS_SETTLE);return;}
        }
        begin_approach(goal);return;
    }
    // ④ 两轴都已进带（上面兜底；不同时动两个轴）。
    if(centered()){stop_velocity();enter(ARM_VIS_SETTLE);}
}
static void do_settle(uint32_t now) {
    stop_velocity();
    if (!single_large()) { enter(ARM_VIS_RANGE); return; }
    if (!centered() || !s.fine_margin_ok) { enter(ARM_VIS_FINE); return; }
    if (arm_rot_busy() || s.psi_pending) return;
    // 每拍都检验，中间超差立即重置；时间窗之后还需连续N个独立新帧。
    if (now - s.t_state < ARM_VIS_SETTLE_MS) return;
    if (++s.hold >= ARM_VIS_N_HOLD) finish(ARM_VIS_R_OK);
}

bool arm_vis_start(void) {
    if (arm_vis_active() || !arm_is_calibrated() || !arm_is_present() || arm_is_busy() || arm_rot_busy()) return false;
    stop_velocity(); memset(&s, 0, sizeof(s));s_acq_count=0;
    s.state = ARM_VIS_PRESET; s.t0 = s.t_state = s.command_ms = s.last_target_ms = millis();
    s.psi_deg = arm_rot_command_deg(); // 命令角不是测量角，不假定每轮从校准0°开始
    s.kd_est = ARM_VIS_K_D_LOW_PX_PER_MM; // 低位实测初值；每窗按真实位移再更新
    s.kd_have_prev = false;
    arm_cam_set_capture_mode(ARM_CAP_STANDBY);
    arm_cam_clear_queue();
    publish(s.t0);
    Serial.printf("[AV] 启动 v2026-10-11a（精修带%.2fpx/伸缩脉冲换算）：先保视下降，单环+宽>=%.0f后精对中，参考=(%.1f,%.1f)\n",
                  (double)ARM_VIS_FINE_SETTLE_PX,(double)ARM_VIS_TARGET_W_PX,
                  (double)ARM_VIS_CX_PX, (double)ARM_VIS_CY_PX);
    return true;
}
void arm_vis_abort(void) { if (arm_vis_active()) finish(ARM_VIS_R_ABORTED); }
bool arm_vis_active(void) {
    return s.state != ARM_VIS_IDLE && s.state != ARM_VIS_DONE && s.state != ARM_VIS_FAIL;
}
void arm_vis_tick(void) {
    if (!arm_vis_active()) return;
    const uint32_t now = millis();
    if (now - s.t0 > ARM_VIS_TOTAL_MS) { finish(ARM_VIS_R_TIMEOUT); return; }
    if (now - s.last_tick < ARM_VIS_TICK_MS) return;
    s.last_tick = now;
    // 速度脉冲到期必须按本机时间停车，不能等下一帧到来才停。
    if(s.fine_drive_ms && now-s.fine_drive_ms>=s.fine_drive_dur_ms){
        arm_servo_release(ARM_AXIS_EXTEND);s.fine_drive_ms=0;s.fine_drive_dur_ms=0;s.fine_n=0;s.quiet_ms=now;
    }
    if (!arm_is_present()) { finish(ARM_VIS_R_OFFLINE); return; }
    if (s.state == ARM_VIS_PRESET) { do_preset(now); publish(now); return; }
    if (arm_axis_failed(ARM_AXIS_LIFT) || arm_axis_failed(ARM_AXIS_EXTEND)) {
        Serial.printf("[AV!] @axis_failed lift=%d ext=%d\n",(int)arm_axis_failed(ARM_AXIS_LIFT),(int)arm_axis_failed(ARM_AXIS_EXTEND));
        finish(ARM_VIS_R_MOVE_FAIL); return;
    }
    uint32_t frame_id=0;
    if (!arm_cam_pop(s_frame_items,&s_frame_n,&s_frame_age,&frame_id)) {
        // 新帧间保持上一条速度，但绝不拿同一帧重复决策或累计稳态。
        if (!arm_cam_vision_ready(ARM_CAM_FRAME_TTL_MS)) {
            stop_velocity(); s.hold = 0; s.quiet_ms = 0; s.psi_stable = 0;s.psi_window_n=0;s.psi_stable_since=0; s.fine_n = 0; s.fine_since=0;s.fine_margin_ok=false; s.psi_center_since=0;s.psi_center_frames=0;
            if (s.state == ARM_VIS_SETTLE) s.t_state = now;
        }
        if (now - s.last_target_ms > ARM_VIS_ACQ_MS) finish(ARM_VIS_R_NO_FRAME);
        publish(now); return;
    }
    if ((uint32_t)(frame_id - s.frame_id) != 1) {
        // 最新缓存跨过了未检查的消息，不能把中间未知样本算作连续稳定。
        s.hold = 0; s.psi_stable = 0;s.psi_window_n=0;s.psi_stable_since=0; s.quiet_ms = 0; s.fine_n = 0;s.fine_since=0;s.fine_margin_ok=false;
        if (s.state == ARM_VIS_SETTLE) s.t_state = now;
    }
    s.frame_id = frame_id;
    if(s.state==ARM_VIS_ACQUIRE && s_acq_count<12){
        s_acq_n[s_acq_count]=s_frame_n;s_acq_age[s_acq_count]=s_frame_age;
        memcpy(s_acq_log[s_acq_count],s_frame_items,s_frame_n*sizeof(arm_cam_item_t));++s_acq_count;
    }
    if (!read_target()) {
        stop_velocity(); s.hold = 0; s.quiet_ms = 0; s.psi_stable = 0;s.psi_window_n=0;s.psi_stable_since=0; s.fine_n = 0; s.fine_since=0;s.fine_margin_ok=false; s.psi_center_since=0;s.psi_center_frames=0;
        if (s.state == ARM_VIS_SETTLE) s.t_state = now;
        if (now - s.last_target_ms > ARM_VIS_ACQ_MS) finish(s.saw_frame ? ARM_VIS_R_NO_RING : ARM_VIS_R_NO_FRAME);
        publish(now); return;
    }
    if(!single_large() || !centered()){s.psi_center_since=0;s.psi_center_frames=0;}
    // 触边方向恢复优先于中心/形状/尺度出口。半环形状不合格仍允许先回收完整视野。
    if (s.state != ARM_VIS_ACQUIRE && s.state != ARM_VIS_SELECT) {
        if (s.target_edge) {
            arm_servo_release(ARM_AXIS_LIFT); s.hold = 0; s.quiet_ms = 0;
            if (s.state != ARM_VIS_COARSE) {
                s.approach_phase=0;s.fine_normalized=false;
                enter(ARM_VIS_COARSE);
            }
            do_coarse(now); publish(now); return;
        }
        if (!shape_ok(s.w_px, s.h_px)) {
            stop_velocity(); s.hold = 0; s.quiet_ms = 0; s.psi_stable = 0;s.psi_window_n=0;s.psi_stable_since=0; s.fine_n = 0; s.fine_since=0;s.fine_margin_ok=false; s.psi_center_since=0;s.psi_center_frames=0;
            if (s.state == ARM_VIS_SETTLE) s.t_state = now;
            if (s.bad_shape_ms == 0) {
                s.bad_shape_ms = now;
                Serial.printf("[AV] 暂停异常形状 w=%u h=%u cu=%.3f cv=%.3f\n", s.w_px, s.h_px, (double)s.cu, (double)s.cv);
            }
            if (now - s.bad_shape_ms > ARM_VIS_ACQ_MS) finish(ARM_VIS_R_NO_RING);
            publish(now); return; // 异常帧不行动、不累计；不拿旧误差填零
        }
        s.bad_shape_ms = 0;
        if (s.w_px > ARM_VIS_BOX_MAX_PX || s.h_px > ARM_VIS_BOX_MAX_PX) {
            finish(ARM_VIS_R_MOVE_FAIL); return;
        }
    }
    switch (s.state) {
    case ARM_VIS_ACQUIRE: enter(ARM_VIS_SELECT); break;
    case ARM_VIS_SELECT: enter(ARM_VIS_COARSE); break;
    case ARM_VIS_COARSE: do_coarse(now); break;
    case ARM_VIS_RANGE:
    case ARM_VIS_EXCLUSIVE: do_descend(now); break;
    case ARM_VIS_FINE: do_fine(now); break;
    case ARM_VIS_SETTLE: do_settle(now); break;
    default: break;
    }
    publish(now);
}
const arm_vis_status_t *arm_vis_status(void) { return &s_pub; }
const char *arm_vis_state_name(uint8_t st) {
    switch (st) {
    case ARM_VIS_IDLE: return "IDLE"; case ARM_VIS_PRESET: return "PRESET";
    case ARM_VIS_ACQUIRE: return "ACQUIRE"; case ARM_VIS_SELECT: return "SELECT";
    case ARM_VIS_COARSE: return "COARSE"; case ARM_VIS_RANGE: return "RANGE";
    case ARM_VIS_EXCLUSIVE: return "EXCL"; case ARM_VIS_FINE: return "FINE";
    case ARM_VIS_SETTLE: return "SETTLE"; case ARM_VIS_DONE: return "DONE";
    case ARM_VIS_FAIL: return "FAIL"; default: return "?";
    }
}

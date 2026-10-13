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
    float psi_target_deg, psi_preset_deg;   // 本轮目标角/高侧预置角（运行期，可由 0x2E sub=3 指定）
    int32_t d_preset;                       // 本轮预置的目标伸出距离；<=0 ⇒ 保持当前 d（交接“保半径”起对中）
    bool  handoff;                          // 本轮是“交接”启动（指定目标角）：首个可信框一次性锁定
    bool  handoff_full_locked;              // 交接轮是否已锁到过完整框（只升不降，避免被残框替换）
    int8_t psi_direction;
    uint8_t edge_sides, preset_retries;
    uint32_t t0, t_state, last_tick, command_ms, last_target_ms, frame_id;
    bool saw_frame, have_target, target_edge, scale_ready;
    float cu, cv;
    bool psi_pending, psi_quick;
    uint8_t psi_stable;
    float stable_cu, stable_cv;
    uint32_t psi_ms, quiet_ms, bad_shape_ms, fine_drive_ms, fine_drive_dur_ms, bad_rings_ms, drop_log_ms;
    bool preset_swing, fine_drive_cont;
    float coarse_gain, coarse_u0, coarse_psi0; int32_t coarse_d0; bool coarse_have;
    float fine_scan_dir, fine_mu_prev;   // 精修单向扫描：方向 + 上一窗 mu（判越零）
    // 换向回差的**轮内在线估计**：换向步落点 u1 = u0·(1−gt/g) − sign(u0)·gt·(b_used−b_true)，
    // 一次落点就能解出 (b_used−b_true)。先验偏大 ⇒ 每步都越零 ⇒ 每步都换向 ⇒ 极限环；
    // 先验偏小 ⇒ 首步欠冲不越零 ⇒ 后续同向续步（不付回差）一步到位。所以在线修正只往下调也安全。
    float fine_b_est, fine_step_mu, fine_step_psi0;
    bool fine_step_pending, fine_step_rev;
    float fine_prev_u;                   // （保留）上一窗 |mu|
    int8_t ext_dir;                      // 伸缩轴上一次运动方向（+1/-1/0=未知）：精修脉冲判换向
    uint8_t fine_d_n;                    // 本轮精修已发的纵向脉冲数：空程只在第 1 条补偿
    bool fine_step_stale;                // 上一条水平步之后插过纵向脉冲：其落点不能用于"是否有效"判据
    float fine_step_b;                   // 上一条水平步里含的回差量：只有 >0 的步才能反解 b
    float psi_run;                       // 精修段本轮同向命令的累积角度：剩余回差 = max(b−psi_run,0)
    uint32_t fine_prev_t;                // 上一个精修窗的时刻：打印 dt，量化每窗实际耗时
    float fine_step_run;                 // 发该步之前已累积的同向命令：反解 b 要用
    float fine_horiz_u0;                 // 上一条水平步发出时的 |mu|：停滞只按水平步判
    bool fine_horiz_pending;
    uint32_t bad_center_ms, fine_last_frame;
    uint8_t settle_bad_count;             // SETTLE累计越带新帧数；离群帧不踢，反复越带及时复测
    uint16_t stream_wd_n;
    uint8_t stream_wd_phase;   // 断流重试的边沿相位：0=该落 STANDBY、1=该回 PERIODIC
    uint32_t stream_wd_edge_ms; // 落 STANDBY 的时刻（dwell 计时）
    uint32_t stream_retry_ms;
    float coarse_cf_u; bool coarse_cf_have;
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
    if(state==ARM_VIS_SETTLE) s.settle_bad_count=0;
    if(state!=ARM_VIS_SETTLE)s.fine_margin_ok=false;
    Serial.printf("[AV] -> %s u=%.1f v=%.1f w=%u 环=%u z=%ld\n",
                  arm_vis_state_name(state), (double)s.u, (double)s.v,
                  s.w_px, s.n_rings, (long)arm_get_pos(ARM_AXIS_LIFT));
}
static bool velocity(arm_axis_t axis, float mm_s) {
    if(mm_s!=0){
        s.fine_margin_ok=false;s.fine_n=0;s.fine_since=0;
        if(axis==ARM_AXIS_EXTEND) s.ext_dir = mm_s>0.0f?1:-1;   // 供精修脉冲判"是否换向"
    }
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
    if (visual && s.iters < UINT8_MAX) ++s.iters; // 遥测计数饱和，不判失败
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
        if(arm_rot_busy())return false; // 估算仍在运动时不得覆盖目标
        // 小步视觉位移不足不能证明故障，继续测量/修正。
        s.psi_pending=false; return true;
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
    if(s.psi_window_n<ARM_VIS_PSI_MIN_SAMPLES || sample_ms-s.psi_window_ms[0]<ARM_VIS_PSI_WINDOW_MS)return false;
    const uint32_t mid=s.psi_window_ms[0]+(sample_ms-s.psi_window_ms[0])/2;
    float left=0,right=0,sum=0,sq=0;uint8_t nl=0,nr=0;
    for(uint8_t i=0;i<s.psi_window_n;++i){
        const float u=s.psi_window_u[i];sum+=u;sq+=u*u;
        if(s.psi_window_ms[i]<mid){left+=u;++nl;}else{right+=u;++nr;}
    }
    if(nl<ARM_VIS_PSI_MIN_SAMPLES/2 || nr<ARM_VIS_PSI_MIN_SAMPLES/2)return false;
    const float mean=sum/s.psi_window_n;
    const float sd=sqrtf(fmaxf(0,sq/s.psi_window_n-mean*mean));
    const float drift=fabsf(left/nl-right/nr)*2000.0f/(sample_ms-s.psi_window_ms[0]);
    if(drift>ARM_VIS_PSI_DRIFT_PX_S || sd>ARM_VIS_PSI_STABLE_SD_PX){
        s.psi_stable_since=0;
        // 硬上限：车身偏移时相机离转轴远，臂摆完画面要晃很久，漂移判据可能几秒不过。
        // 超时即按当前窗放行——精度由 SETTLE 逐新帧的 ±2px 验收兜底，不靠这里无限等。
        if(now-s.psi_ms<ARM_VIS_PSI_SETTLE_CAP_MS)return false;
        s.psi_pending=false;return true;
    }
    if(s.psi_stable_since==0)s.psi_stable_since=now;
    if(now-s.psi_stable_since<ARM_VIS_SETTLE_MS)return false;
    s.psi_pending=false;return true;
}
static bool shape_ok(uint16_t w, uint16_t h) {
    if (w == 0 || h == 0) return false;
    return (float)(w > h ? w : h) <= (float)(w < h ? w : h) * ARM_VIS_BOX_ASPECT_MAX;
}
// 截断判定的唯一依据 = **形状+尺寸不合格**（用户 2026-10-11 口径）。
// 理由：半环是长方形(≈2:1)被宽高比门拦下，碎片被尺寸门拦下，这两条才是真防御；
// 而"贴边"在本几何下必然误伤——参考点在 129.65（偏左），框宽 254 时正确对中的左距
// 本来就只有 2.15px，正确解天然贴左边，u 稍偏负就判截断 ⇒ 低位饱和框上反复触发
// "贴边回收"（实测 t180 粗修白跑 8 条命令、t99 精修粗修互踢）。正确解被判不合格是本末倒置。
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
    // 源端说"左右都贴边"但尺寸又没占满一屏 ⇒ 自相矛盾，无法猜向，不能当完整环。
    if ((near & (ARM_CAM_IF_EDGE_LEFT | ARM_CAM_IF_EDGE_RIGHT)) ==
                (ARM_CAM_IF_EDGE_LEFT | ARM_CAM_IF_EDGE_RIGHT) ||
        (near & (ARM_CAM_IF_EDGE_TOP | ARM_CAM_IF_EDGE_BOTTOM)) ==
                (ARM_CAM_IF_EDGE_TOP | ARM_CAM_IF_EDGE_BOTTOM)) return near;
    // 形状与尺寸都合格的框就是完整环，贴不贴边不再作为拒绝理由。
    if (shape_ok(it.w_px, it.h_px) &&
        it.w_px >= ARM_VIS_ACQUIRE_MIN_PX && it.h_px >= ARM_VIS_ACQUIRE_MIN_PX) return 0;
    // 不合格的框：给出"往哪边回收"的方向。
    return (uint8_t)(near | clipped);
}
static bool is_ring(const arm_cam_item_t &it) {
    if (!(it.flags & ARM_CAM_IF_VALID) || (it.flags & ARM_CAM_IF_IS_BALL)) return false;
    // 计数口径：贴边/低分/半环都算，但"明显不是环"的细长条不算——实测车身偏移后
    // 画面边缘会出现 26×244 这类背景伪框（长短边比 9.4），把它当环会让单环验收永远不成立。
    // 半环是长方形≈2.0，仍在计数内，半环防御一点没放宽。
    const uint16_t a = it.w_px > it.h_px ? it.w_px : it.h_px;
    const uint16_t b = it.w_px < it.h_px ? it.w_px : it.h_px;
    return b > 0 && (float)a / (float)b <= ARM_VIS_COUNT_ASPECT_MAX;
}
// 只在新 VISION_RESULT 上调用。计数包含贴边/低分的其他有效环，不靠过滤凑单环。
// 首选完整大框；只有贴边框时允许粗保视，不允许拿截断中心精修。
// 一旦锁定，丢失时停车等待原目标，绝不自动改追另一环。
static bool read_target(void) {
    const arm_cam_item_t *items=s_frame_items;const uint8_t n=s_frame_n;
    if(s_frame_age>ARM_CAM_FRAME_TTL_MS)return false;
    s.saw_frame = true; s.n_rings = 0;
    // ── 低位剔除小环（用户 2026-10-11 口径）──────────────────────────
    // 赛道上三个圆环同尺寸、同一平面，所以正常情况下框尺寸差不应大。取本帧最大框
    // 作参照：另一个检出的宽和高**都**比它小 ARM_VIS_DROP_SMALL_PX 以上 ⇒ 不是同一个
    // 环（背景/更远的误检），剔除。半环只在一个方向上小（长边仍在），不会被剔除。
    // ⛔ 只在低位（最大框已达测量尺度）启用：高位误检率大幅上升，那时剔除规则会被
    //    大误检框带着跑，反而更危险。
    uint16_t maxw = 0, maxh = 0;
    uint8_t n_ringish = 0;   // 本帧环类候选个数：判断“是不是只剩它一个”
    for (uint8_t i = 0; i < n; ++i) {
        const arm_cam_item_t &it = items[i];
        if (!is_ring(it)) continue;
        ++n_ringish;
        if (it.w_px > maxw) maxw = it.w_px;
        if (it.h_px > maxh) maxh = it.h_px;
    }
    const bool drop_small = maxw >= (uint16_t)(ARM_VIS_TARGET_W_PX - ARM_VIS_RANGE_TOL_PX);
    uint8_t dropped = 0;
    int best = -1; float best_dist = 1.0e9f;
    uint32_t area_max = 0; bool full_found = false;
    for (uint8_t i = 0; i < n; ++i) {
        const arm_cam_item_t &it = items[i];
        if (!is_ring(it)) continue;
        if (drop_small && (int)maxw - (int)it.w_px > (int)ARM_VIS_DROP_SMALL_PX &&
                          (int)maxh - (int)it.h_px > (int)ARM_VIS_DROP_SMALL_PX) { ++dropped; continue; }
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
            // 关联代价 = 位置差 + **尺寸差**（软代价，不硬拒）。
            // 检出框本来就有正常抖动、相机又在动，所以不能用"形状必须合格"这种理想假设；
            // 但只按中心距离选也不行：实测 t183 同一帧里有 255 的方形框和 204~225 的长条框
            // （都是 ring 类），相距仅 45px 都在跟踪门内，关联在两者间来回跳，粗修振荡 ±20px。
            // 把尺寸差按权重计入代价，就会一直跟着"既在附近、尺度也连续"的那个框。
            const float dx = it.cu_px-s.cu, dy=it.cv_px-s.cv;
            const float dw = (float)it.w_px-(float)s.w_px, dh = (float)it.h_px-(float)s.h_px;
            const float cost = dx*dx + dy*dy + ARM_VIS_ASSOC_SIZE_W*(dw*dw + dh*dh);
            // 关联用常规门（不因交接而收紧）：门只用来拦“改选到另一环”，
            // 若拿它去卡本轮已锁定目标的帧间跳动，贴边目标一跳就丢、退回“停车等原目标”的死等。
            const float gate = ARM_VIS_TRACK_GATE_PX;
            if (cost < best_dist && cost <= gate * gate) { best_dist = cost; best = i; }
        } else if (s.handoff && ARM_VIS_HANDOFF_LOCK) {
            // 交接启动：**只按“完整框”锁定，且只认第一个**，绝不按“离参考点最近”选。
            // 截图实测（temp/scan_facts/snap_*.jpg）：交接角常同时看到两个环的完整框，
            // 而“离参考点最近”会锁到**上一轮刚对过的那个环**（它在交接角恰好更靠近参考点），
            // 于是扫描原地打转（实测交接后 ψ 回到原位、Δψ≈0）。
            // 正确语义：交接是“我在这个角看见了环”，锁谁由**首个完整框**决定；
            // 是否新环由对中结果的角度去重判定（见 arm_scan 层），不在这里猜。
            const bool full = edge_sides(it) == 0 && shape_ok(it.w_px, it.h_px) &&
                              it.w_px >= ARM_VIS_ACQUIRE_MIN_PX && it.h_px >= ARM_VIS_ACQUIRE_MIN_PX;
            if (full && best < 0) { best = i; best_dist = 0.0f; s.handoff_full_locked = true; }
            // 当帧**只有一个**环候选、它虽被边缘裁切但不小于采集门时，不能空等：
            // 裁切框的中心偏、方向不偏，粗段照样能把它拉回画面，进框后自动升级为完整框。
            // 实测（2026-10-13 人工偏移后 ψ140°）：唯一候选 255×119（宽高比 2.14）被判“半环”，
            // 交接只认完整框 ⇒ ACQUIRE 空转 118s、什么也扫不出。
            // 多个候选时仍然只认完整框 —— 防“在交接角锁到上一轮刚对过的那个环”。
            else if (!s.handoff_full_locked && best < 0 && n_ringish == 1 &&
                     it.w_px >= ARM_VIS_ACQUIRE_MIN_PX && it.h_px >= ARM_VIS_ACQUIRE_MIN_PX) {
                best = i; best_dist = 0.0f;
            }
        } else {
            const bool full = edge_sides(it) == 0 && shape_ok(it.w_px, it.h_px) &&
                              it.w_px >= ARM_VIS_ACQUIRE_MIN_PX && it.h_px >= ARM_VIS_ACQUIRE_MIN_PX;
            const uint32_t area = (uint32_t)it.w_px * it.h_px;
            if ((full && !full_found) || (full == full_found && (best < 0 || area > area_max))) {
                best = i; area_max = area; full_found = full;
            }
        }
    }
    if (dropped && (uint32_t)(millis() - s.drop_log_ms) > 500) {
        s.drop_log_ms = millis();
        Serial.printf("[AV] 低位剔除小环 %u 个（本帧最大 %ux%u，阈值 %dpx）\n",
                      (unsigned)dropped, maxw, maxh, (int)ARM_VIS_DROP_SMALL_PX);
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
// 单环是验收条件，但"一帧多环"常常是边缘伪框的瞬时闪烁。按形状异常同一套纪律处理：
// 先停轴、不计验收、等下一帧；只有持续 ARM_VIS_MULTI_HOLD_MS 才退回下降/失败。
static bool multi_persist(uint32_t now) {
    if (single_large()) { s.bad_rings_ms = 0; return false; }
    if (s.bad_rings_ms == 0) s.bad_rings_ms = now;
    return (now - s.bad_rings_ms) > ARM_VIS_MULTI_HOLD_MS;
}
static bool coarse_needed(void) {
    // 粗段只负责"大致居中"：转臂死区约0.3°≈2..3px，在粗段用 0.2° 级别的步长去追
    // ±2px 是追不到的（实测 t91：30 条命令卡在 u≈3）。精确对齐交给精修段的
    // "高侧预置+减角+落点学习"，那里才有量到 1px 的手段。
    const float band = fmaxf(coarse_u_band(), ARM_VIS_COARSE_EXIT_PX);
    return s.target_edge || fabsf(s.u) > band || fabsf(s.v) > ARM_VIS_COARSE_V_PX;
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
        (s.preset_step >= 2 && arm_axis_failed(ARM_AXIS_EXTEND))) {
        finish(ARM_VIS_R_MOVE_FAIL); return;
    }
    if (now - s.command_ms < ARM_VIS_CMD_HOLD_MS) return;
    // 预置按"谁真正挡路"分步等待，不再所有轴一起等：抬离(134ms)一到位就摆转臂，
    // 转臂一摆过100°就开始下降——伸缩轴全程并行。原来三轴串行等，实测 3.13s，
    // 其中伸缩 0.89s、转臂 0.45s 都是白等的（t97 时间账）。
    switch (s.preset_step) {
    case 0: {
        // ① 抬离上端定位块（给转臂让位，也是 ψ<100° 时唯一允许的下降行程）+ 伸缩，并行。
        //    转臂本来就在大角度且离目标角很近时不用摆大弯，抬离省掉（赛时上一动作多半已就位）。
        // 抬离只为"把臂从上端定位块上卸下来"。臂本来就在工作高度（上一动作留下的）时
        // 根本不在定位块上，抬到 15000 纯属白跑——实测 t110 白花 1.3s。
        const bool at_stop = arm_get_pos(ARM_AXIS_LIFT) <= ARM_LIFT_STOW_PULSES + ARM_SERVO_DEAD_COUNTS;
        const bool swing_big = at_stop && ((s.psi_deg < ARM_LIFT_PSI_GUARD_DEG) ||
            (fabsf(s.psi_preset_deg - s.psi_deg) > ARM_VIS_PSI_SMALL_DEG));
        s.preset_swing = swing_big;
        if (swing_big && !arm_move(ARM_AXIS_LIFT, ARM_LIFT_STOW_PULSES, ARM_MOVE_RPM)) { finish(ARM_VIS_R_MOVE_FAIL); return; }
        // d_preset<=0 = 交接“保半径”：扫描刚在这个 d 上看见环，就地从当前 d 起对中，
        // 不拉回示教 d。实测（2026-10-13）ψ210° 的环在示教 d=38072 下 ACQUIRE 环=0 锁不上，
        // 而扫描是在 d=11641 发现它的 —— 半径不带过来，环就丢了。
        if (s.d_preset > 0 &&
            !arm_move(ARM_AXIS_EXTEND, s.d_preset, ARM_MOVE_RPM)) { finish(ARM_VIS_R_MOVE_FAIL); return; }
        s.command_ms = now; ++s.preset_step;
        Serial.printf("[AV] 预置① %s ∥ d=%d%s\n", swing_big?"抬离 z=15000":"免抬离",
                      (int)(s.d_preset > 0 ? s.d_preset : arm_get_pos(ARM_AXIS_EXTEND)),
                      s.d_preset > 0 ? "" : "（保当前半径）"); break;
    }
    case 1: {
        // ② 只等**升降**抬离到位就摆转臂；伸缩继续在后面并行跑。
        if (s.preset_swing && arm_axis_busy(ARM_AXIS_LIFT)) return;
        if (fabsf(s.psi_preset_deg - s.psi_deg) < ARM_VIS_PSI_MIN_STEP_DEG) { ++s.preset_step; break; }
        if (!command_psi(s.psi_preset_deg - s.psi_deg, false)) return;
        s.command_ms = now; ++s.preset_step;
        Serial.printf("[AV] 预置② ψ=%.1f°\n", (double)s.psi_preset_deg);
        break;
    }
    case 2: {
        // ③ 转臂摆过 100° 才允许大行程下降（用户口径：ψ<100° 夹爪在底盘上方会撞底盘）。
        //    摆完再留一段观察，别在转臂还在扫的时候下降。
        if (arm_rot_busy() || now - s.command_ms < ARM_VIS_PSI_OBSERVE_MS) return;
        if (fabsf(s.psi_target_deg - s.psi_deg) >= ARM_VIS_PSI_MIN_STEP_DEG &&
            !command_psi(s.psi_target_deg - s.psi_deg, false)) return;
        // 下降与转臂减角回示教角并行；伸缩若还没跑完也随它并行（三轴互不干涉）。
        if (!arm_move(ARM_AXIS_LIFT, ARM_LIFT_GROUND_CONTACT_COUNTS, ARM_MOVE_RPM)) { finish(ARM_VIS_R_MOVE_FAIL); return; }
        // 相机提前进入周期流：下降过程中就在收帧，到位那一刻就有可用帧，省掉接管延迟。
        arm_cam_set_capture_mode(ARM_CAP_PERIODIC);
        s.command_ms = now; ++s.preset_step;
        Serial.printf("[AV] 预置③ 工作高度 z=%d ∥ ψ=%.1f°\n",
                      (int)ARM_LIFT_GROUND_CONTACT_COUNTS,(double)s.psi_target_deg); break;
    }
    default:
        if (arm_axis_busy(ARM_AXIS_LIFT) || arm_axis_busy(ARM_AXIS_EXTEND)) return;
        // 真正核对两个方向的残差，不因 busy=false 就跳过未到位预置。
        const bool ext_out = s.d_preset > 0 &&
            abs(arm_get_pos(ARM_AXIS_EXTEND) - s.d_preset) > ARM_SERVO_DEAD_COUNTS;
        const bool lift_out = abs(arm_get_pos(ARM_AXIS_LIFT) - ARM_LIFT_GROUND_CONTACT_COUNTS) > ARM_SERVO_DEAD_COUNTS;
        if (ext_out || lift_out) {
            if (s.preset_retries < UINT8_MAX) ++s.preset_retries; // 仅统计
            Serial.printf("[AV] 预置停车复核超差，纠正原目标 #%u z=%ld d=%ld\n", s.preset_retries,
                          (long)arm_get_pos(ARM_AXIS_LIFT), (long)arm_get_pos(ARM_AXIS_EXTEND));
            if ((lift_out && !arm_move(ARM_AXIS_LIFT, ARM_LIFT_GROUND_CONTACT_COUNTS, ARM_MOVE_RPM)) ||
                (ext_out && !arm_move(ARM_AXIS_EXTEND, s.d_preset, ARM_MOVE_RPM))) {
                finish(ARM_VIS_R_MOVE_FAIL); return;
            }
            s.command_ms = now; return;
        }
        arm_cam_clear_queue();
        s.frame_id = arm_cam_stats()->vision; // 预置前缓存不能成为首帧
        // 首次模式TX失败仍允许重发，无帧期间停止。
        arm_cam_set_capture_mode(ARM_CAP_PERIODIC);
        s.stream_retry_ms=now;
        s.last_target_ms = now; enter(ARM_VIS_ACQUIRE); break;
    }
}
// 粗段实测增益：记住上一条转臂命令前后的 (ψ,u)，用实算斜率做割线。
// 模型 k=4.66·w/148 实测偏 30%（t110：一条 −17.9° 把 u 从 116 打到 −15，过冲），
// 而粗修一旦过冲，精修段就得用两段 1.5s 的逼近去追——那是整轮 5s 与 10s 的分水岭。
static void coarse_learn(void) {
    if (!s.coarse_have) return;
    s.coarse_have = false;
    const float dpsi = s.psi_deg - s.coarse_psi0;
    if (fabsf(dpsi) < 0.2f) return;
    const float dd_mm = (float)(arm_get_pos(ARM_AXIS_EXTEND) - s.coarse_d0) / ARM_EXTEND_COUNTS_PER_MM;
    if (fabsf(dd_mm) > 2.0f) return;   // 伸缩同时动过：Δu 里混了耦合，这次不采信
    const float g = (s.u - s.coarse_u0) / dpsi;
    if (g > 1.0f && g < 25.0f)
        s.coarse_gain = s.coarse_gain > 0.0f ? (0.5f * s.coarse_gain + 0.5f * g) : g;
    // ⚠ 试过用粗段步标定精修回差（b = |Δψ| − Δu·sign(Δψ)/gt）：不可用。粗段那些大角度
    //   步恰好发生在"框被画面边裁掉"时（贴边回收），此时上报的 u 有偏，反解出的 b 在
    //   0.63~2.21° 之间乱跳（t486 实测 14 次），比固定先验 1.35° 更差：
    //   t486 11/12 DONE 但只有 6/11 <5s、median 4.92s（基线 median 4.06s）。
}
// 实测割线只在"模型附近"才采信。实测污染时它会给出 2.4px/° 这种一半的斜率，
// 步长直接翻倍 → 视野剧变 → 检出框剧变 → 策略再把剧变当新误差折回去。
// 摆动是策略自己造的（用户 2026-10-11 观察），所以这里必须夹住增益。
static float coarse_k(void) {
    const float km = k_psi();
    if (s.coarse_gain <= 0.0f) return km;
    return clampf(s.coarse_gain, ARM_VIS_COARSE_GAIN_LO * km, ARM_VIS_COARSE_GAIN_HI * km);
}
// 有实测斜率就敢走满（0.9），只有模型时才退回 0.7。
static float coarse_damp(void) { return s.coarse_gain > 0.0f ? 0.9f : ARM_VIS_COARSE_DAMP; }
// 一步最多把视野推多少像素：步长按**视野位移**封顶，而不是按角度。
// 视野位移有界 ⇒ 相邻两帧的检出框可比 ⇒ 不会把"自己摆出来的新画面"当成新目标。
static float coarse_step_deg(float u) {
    const float k = coarse_k();
    const float lim = ARM_VIS_COARSE_MAX_PX / k;
    // ⚠ 试过"大误差走满量+补回差"（ARM_VIS_COARSE_BIG_PX 档）：coarse 段确实从 1350ms
    //   降到 1207ms，但 FINE 从 1600ms 涨到 2390ms，整体没赚（t481~t484 40 轮 75%<5s
    //   vs 改动前 69%，但 median 4.45s 反而比 4.06s 差）。已回退，不要重复这一改。
    return coarse_damp() * clampf(-u / k, -lim, lim);
}
static void coarse_arm(void) {
    s.coarse_u0 = s.u; s.coarse_psi0 = s.psi_deg;
    s.coarse_d0 = arm_get_pos(ARM_AXIS_EXTEND); s.coarse_have = true;
    s.coarse_cf_have = false;   // 命令之后测量本就该变，重新起确认
}
// 单帧跳变不追：**没有对应命令**却跳 >ARM_VIS_COARSE_JUMP_PX 时，先确认一次再动。
// 用户观察的因果：把剧变后的检出框当成新误差猛折回去，摆动全是策略自己造的。
// 实测 t261：u 从 −1.8 无命令跳到 +17.2，粗修立刻 −3.2°，随后目标丢失重走 ACQUIRE。
static bool coarse_confirm(float u) {
    if (!s.coarse_cf_have) { s.coarse_cf_u = u; s.coarse_cf_have = true; return true; }  // 首个样本直接采信
    if (fabsf(u - s.coarse_cf_u) > ARM_VIS_COARSE_JUMP_PX) { s.coarse_cf_u = u; return false; }
    s.coarse_cf_u = u;
    return true;
}
static void do_coarse(uint32_t now) {
    // 粗定位仅保留目标：单条大修正，绝不做精修探测/斜坡拆分。
    if (!psi_ready(now)) { stop_velocity(); return; }
    coarse_learn();
    if (!coarse_needed()) { stop_velocity(); enter(ARM_VIS_RANGE); return; }
    if (!coarse_confirm(s.u)) { stop_velocity(); return; }   // 无命令的跳变先确认一次再动
    if (s.target_edge) {
        arm_servo_release(ARM_AXIS_LIFT); s.scale_ready = false;
        const bool left = s.edge_sides & ARM_CAM_IF_EDGE_LEFT;
        const bool right = s.edge_sides & ARM_CAM_IF_EDGE_RIGHT;
        const bool top = s.edge_sides & ARM_CAM_IF_EDGE_TOP;
        const bool bottom = s.edge_sides & ARM_CAM_IF_EDGE_BOTTOM;
        if ((left && right) || (top && bottom) || s.edge_sides == 0) {
            stop_velocity(); return; // 方向不明确先停，等可信新帧
        }
        // 角落同时贴两条相邻边时，按"离画面中心更远的那一轴"先动，而不是无脑先水平：
        // 横向已经基本居中、纵向还差70px时，继续转臂永远回收不了（实测 t84 卡死）。
        // ⚠ 伸缩位移会显著改变 u（实测 t100：d 走 30mm 让 u 漂 15..30px），
        //    而转臂对 v 的耦合很小。所以纵向没进带时**永远先做纵向**，否则
        //    纵向一开动就把刚修好的水平又推歪，两边互相追，永远收不敛。
        const bool horiz = (left || right);
        const bool vert  = (top || bottom);
        const bool vert_ok = !vert && fabsf(s.v) <= ARM_VIS_COARSE_V_PX;
        const bool do_h  = horiz && vert_ok && (!vert || fabsf(s.u) >= fabsf(s.v));
        if (do_h) {
            // 右贴边→视野右移→内容左移→ψ减；左贴边反之。
            arm_servo_release(ARM_AXIS_EXTEND);
            // 按"中心偏移"给成比例的大步：截断框中心有偏但方向可靠，够把目标拉回画面。
            // 固定2°一小步在车身偏移时要十几步（实测 t83：8s里只走了3步）。
            // 加阻尼：粗段的目标是单调收敛，不是一步到位。转臂在低位实测斜率随
            // 框宽/几何在 5..15px/° 之间跳，满步修正必然来回（t86：±28px 极限环）。
            const float need=clampf(coarse_step_deg(s.u),-ARM_VIS_PSI_COARSE_MAX_DEG,ARM_VIS_PSI_COARSE_MAX_DEG);
            // 最小步必须高过舵机死区(实测约0.3°可能完全不动)，又不能大到过冲：
            // 低位约8px/°，0.7°≈5.6px，正好把 ±5px 的贴边残差一次推回带内。
            const float minstep=right?-ARM_VIS_PSI_EDGE_MIN_DEG:ARM_VIS_PSI_EDGE_MIN_DEG;
            const float step=fabsf(need)<fabsf(minstep)?minstep:need;
            Serial.printf("[AV] 贴边回收 u=%.1f v=%.1f w=%u 环=%u edge=%02x 步=%.1f°\n",
                          (double)s.u,(double)s.v,s.w_px,s.n_rings,s.edge_sides,(double)step);
            // 回收阶段用快速观察：粗修不需要整段稳定窗，等它只会在车身偏移时耗尽时间。
            coarse_arm();
            command_psi(step, true, true);
        } else {
            // 下贴边→d缩回让内容上移；上贴边→d伸出。截断框中心不用来定精度，但可以定速度。
            // 固定8mm/s对30mm级的纵向回收要4s，改成按残差给速度（上限仍是V_D_MAX）。
            // 完整环且纵向已进带：别再推（提示位来自源端近边预警，形状异常时不能据此停）。
            if (shape_ok(s.w_px,s.h_px) && fabsf(s.v) <= ARM_VIS_COARSE_V_PX) { stop_velocity(); return; }
            const float vd=clampf(-s.v*ARM_VIS_V_D_PER_PX,-ARM_VIS_V_D_MAX,ARM_VIS_V_D_MAX);
            Serial.printf("[AV] 纵向回收 u=%.1f v=%.1f w=%u 环=%u edge=%02x\n",
                          (double)s.u,(double)s.v,s.w_px,s.n_rings,s.edge_sides);
            velocity(ARM_AXIS_EXTEND, (bottom?1.0f:-1.0f)*fmaxf(fabsf(vd),ARM_VIS_EDGE_D_MM_S));
            (void)horiz;
        }
        return;
    }
    // 一次只修一轴：纵向没进带就先做纵向（连续速度，快到），进了带再动转臂。
    // 两轴同时动会让"框宽→转臂增益"一直在变，水平永远收不敛。
    if (fabsf(s.v) > ARM_VIS_COARSE_V_PX) { if (!drive_extend(ARM_VIS_COARSE_V_PX)) return; return; }
    if (fabsf(s.u) > coarse_u_band()) {
        if (fabsf(s.u) > ARM_VIS_DZ_PX) {
            stop_velocity();
            // 粗保视在高处，实测增益与B01模型接近（t59记录4.6px/°，模型4.8），直接用模型；
            // 加阻尼让它在斜率不确定时单调收敛（理由同贴边回收）。
            float goal=s.psi_deg+clampf(coarse_step_deg(s.u),
                                        -ARM_VIS_PSI_COARSE_MAX_DEG,ARM_VIS_PSI_COARSE_MAX_DEG);
            if(fabsf(arm_rot_quantized_deg(goal)-arm_rot_quantized_deg(s.psi_deg))<0.01f)
                goal=s.psi_deg+(s.u>0?-ARM_VIS_PSI_MIN_STEP_DEG:ARM_VIS_PSI_MIN_STEP_DEG);
            Serial.printf("[AV] 粗修 u=%.1f v=%.1f w=%u 环=%u 步=%.1f°\n",
                          (double)s.u,(double)s.v,s.w_px,s.n_rings,(double)(goal-s.psi_deg));
            coarse_arm();
            command_psi(goal-s.psi_deg,true,true); // 粗保视同样快速观察
        }
    }
}
static void do_descend(uint32_t now) {
    // 已到低位的舵机修正必须先观察完，不能因短暂多环而插入粗修覆盖目标。
    if (!psi_ready(now)) { stop_velocity(); return; }
    // 下降只满足最小测量尺度+单环；排他降得更低后绝不反向升回固定框宽。
    // ⛔ 下降途中不因**小幅偏心**折回粗修：下降本身会通过耦合把 u/v 推走，
    //    "折回粗修→修好→再下降→再被推走"就是 RANGE↔COARSE 自激
    //    （实测 t238：RANGE u=-4.0 → COARSE u=-6.8 → 粗修 1.6/1.7° → … 多花 4~6 条命令）。
    //    只有"目标快出画"才值得打断下降；水平对中留给低位精修（阶段顺序：先降到位再精对中）。
    const bool far_out = fabsf(s.u) > ARM_VIS_DESCEND_U_MAX_PX || fabsf(s.v) > ARM_VIS_DESCEND_V_MAX_PX;
    if (s.target_edge || far_out) { stop_velocity(); enter(ARM_VIS_COARSE); return; }
    if (single_large()) { s.scale_ready = true; s.fine_best_u=1e9f; s.fine_stall=0; s.fine_seen_u=false; s.bad_rings_ms=0; s.psi_run=0.0f; s.fine_scan_dir=0.0f; s.fine_d_n=0; s.fine_prev_t=0; stop_velocity(); enter(ARM_VIS_FINE); return; }
    // 还能继续下降时就直接降（排他本来就是靠下降缩小视场），不必先等闪烁确认；
    // 只有"已经降到不能再降"时才需要区分"多环是真的"还是"边缘伪框闪了一下"。
    const bool can_desc = lift_can_descend() && s.w_px < ARM_VIS_MAX_W_PX && s.h_px < ARM_VIS_MAX_W_PX;
    if (!can_desc && !multi_persist(now)) { stop_velocity(); return; }
    s.bad_rings_ms = 0;
    // 已完整且单环的大框可验收；230只阻止未达标时继续下降，不能否定当前示教位置。
    if (!can_desc) {
        if(now-s.drop_log_ms>=ARM_VIS_STREAM_WD_MS){
            s.drop_log_ms=now;
            Serial.printf("[AV] 下降边界暂停 can=%d w=%u h=%u rings=%u z=%ld\n",
                          (int)lift_can_descend(),s.w_px,s.h_px,s.n_rings,(long)arm_get_pos(ARM_AXIS_LIFT));
        }
        // 禁止继续下降，停住等待有效单环恢复；无累计截止。
        stop_velocity(); return;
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
    s.approach_goal=goal;
    // 精修的起/续/折返可能向任一方向；每步必须仅下发一条有位移的命令。
    // ARM_VIS_PSI_APPROACH_DEG=0 时，向上精修原本先发 goal，后发零增量 goal：
    // 两次都走 250ms 观察闸。t491 的慢轮水平窗间隔约 800ms；
    // 单条直发后的 t492/t493 多数约 500ms。连续新帧窗和终态门仍分别检查。
    // 非精修段的下向步仍保持原先的直发语义。
    if (s.state == ARM_VIS_FINE || s.psi_deg >= goal + ARM_VIS_PSI_APPROACH_DEG) {
        s.approach_phase=0; s.fine_n=0;
        s.approach_u0=s.u; s.approach_psi0=s.psi_deg;
        stop_velocity();
        return command_psi(goal-s.psi_deg,true,true); // 一条到位；落点精度由随后的精修窗负责
    }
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
    return s.kd_est>1.0f ? s.kd_est : ARM_VIS_K_D*(float)s.w_px/ARM_VIS_K_D_CAL_W_PX;
}
// 低位伸缩：按残差换算位移、一次有界脉冲后停车重测。
// 旧实现 gain×px×120ms ≈ 0.06px，等于没动，纵向残差永远消不掉。
static bool fine_drive_extend(float mv){
    s.fine_step_stale=true;   // 脉冲会耦合改 u，之后不能再用旧落点判水平步有效性
    // 阻尼 0.7：实测 kd 在 2.6..3.9px/mm 之间跳，满量修正必然过冲（t98 振荡→停滞失败）；
    // 0.7 让每段只走七成残差，2~3 段单调收敛，比来回振荡快。
    // 大残差（>3px）用满量修正：脉冲本身受"最小 150ms + 斜坡"限制会欠交付，
    // 0.7 阻尼下 t420_1 花了三段（−3.88→−2.08→−0.53）；kd 实测 2.6~3.9，
    // 满量在最坏 3.9 时也只过冲 ~1.7px，仍在动作门 2px 内。
    const float damp = (fabsf(mv) > ARM_VIS_FINE_V_BIG_PX) ? ARM_VIS_FINE_D_DAMP_BIG : ARM_VIS_FINE_D_DAMP;
    // 进精修后的**第一条**纵向脉冲补一次空程：伸缩轴实测 ≈0.62mm 空程（t441_6：第一条
    // 0.677mm 脉冲只换来 0.20px，同向第二条 0.248mm 换来 0.85px ⇒ 空程≈0.62mm）。
    // ⛔ 只在第一条补，不能按"每次换向"补：那 0.62mm 是进精修时齿系一次性的重新啮合，
    //    不是每条换向脉冲都要付的回差。按换向补会让纵向来回振荡 −2.38→+2.32→−2.38
    //    （t462_2/t462_6 各烧掉 4 条脉冲，每次过冲 0.6·kd≈2.2px 正好又触发下一次动作）。
    const bool rev = (s.fine_d_n==0 && s.ext_dir!=0);
    const float slack = rev ? ARM_VIS_FINE_D_SLACK_MM : 0.0f;
    const float mm=damp*fabsf(mv)/k_d_px_per_mm() + slack;
    const float sp=clampf(fabsf(mv)*ARM_VIS_FINE_V_D_PER_PX,
                          ARM_VIS_FINE_D_MM_S_MIN,ARM_VIS_FINE_D_MM_S);
    const float ms=clampf(mm/sp*1000.0f,
                          ARM_VIS_FINE_D_PULSE_MS,ARM_VIS_FINE_D_PULSE_MAX_MS);
    // ⚠ 2026-10-11 试过反号（据 t333 的 d/mv 序列推断"d 增大⇒v 更负"），实测 6/6 跑飞：
    //    v 一路掉到 −22px、d 从 37k 冲到 41k 后超时。那条推断把 d 的变化错记在脉冲头上，
    //    实际是粗段纵向回收在动 d。**本行符号是实测正确的，不要再按日志推断翻它。**
    if(!velocity(ARM_AXIS_EXTEND,mv>0?sp:-sp))return false;
    ++s.fine_d_n;
    s.fine_drive_ms=millis();s.fine_drive_dur_ms=(uint32_t)ms;
    // 每次低位伸缩决策打一行：脉冲参数与产生它的残差必须能对上，否则调参无依据。
    Serial.printf("[AV] EXT脉冲 v=%.2fpx kd=%.3fpx/mm %.1fmm/s %lums %s 起点d=%ld%s\n",(double)mv,
                  (double)k_d_px_per_mm(),(double)sp,(unsigned long)ms,mv>0?"缩回":"伸出",
                  (long)arm_get_pos(ARM_AXIS_EXTEND), rev?" 含空程补偿":"");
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
        // 插值直接给零点。试过加 0.7 阻尼（ARM_VIS_FINE_PSI_DAMP），实测反而更差
        // （t104 FAIL/t105 9.7s vs t101 4.87s DONE）——阻尼让每段都改不动落点，直接触发逼近停滞。
        return lo+(hi-lo)*(0.0f-s.land_u[neg])/(s.land_u[pos]-s.land_u[neg]);
    }
    return s.psi_deg-mu/gain_psi_use();
}
static void do_fine(uint32_t now) {
    if (!single_large()) {
        stop_velocity(); s.fine_n = 0;
        if (multi_persist(now)) { s.bad_rings_ms = 0; enter(ARM_VIS_RANGE); }
        return; // 瞬时多环：停轴等下一帧，不把闪烁当成"目标不在了"
    }
    s.bad_rings_ms = 0;
    arm_servo_release(ARM_AXIS_LIFT);
    if (!psi_ready(now)) { arm_servo_release(ARM_AXIS_EXTEND); return; }
    if (s.approach_phase == 1) {
        // ⛔ 不能用"预置段实测增益"重算最终目标：预置是加角（上向），最终段是减角（下向），
        //    实测两者斜率差~50%（t73：上向4.25px/°、下向6.7px/°）⇒ 会把目标算过头。
        //    有意义的实测增益只能来自同向（减角）落点，即下方 record/割线那一套。
        s.approach_phase=2;
        // 最终减角这条也走快速观察：落点精度由紧随其后的精修窗（12样本/300ms）负责，
        // 再套一整段稳定窗只是把每段逼近从 ~0.9s 拉到 ~1.5s（t114 三段逼近白花 ~1.8s）。
        command_psi(s.approach_goal-s.psi_deg,true,true);return;
    }
    if (s.approach_phase == 2) {
        s.approach_phase=0;s.fine_normalized=true;s.fine_n=0;s.quiet_ms=now;
        return;
    }
    // EXT不因单帧出带永久抢占水平：一次有界位移脉冲后停车采样，再决策。
    if (s.fine_drive_ms != 0) {
        // 连续模式：残差进带即收；脉冲模式：走满定时。两者都以"停轴+重测"收尾。
        const bool done = (now - s.fine_drive_ms >= s.fine_drive_dur_ms) ||
                          (s.fine_drive_cont && fabsf(s.v) <= ARM_VIS_FINE_V_STOP_PX);
        if (!done) {
            if (s.fine_drive_cont) {
                const float sp=clampf(fabsf(s.v)*ARM_VIS_FINE_V_D_PER_PX,
                                      ARM_VIS_FINE_D_MM_S_MIN,ARM_VIS_FINE_D_MM_S);
                if(!velocity(ARM_AXIS_EXTEND,s.v>0?sp:-sp))return; // TTL 300ms，每拍刷新
            }
            return;
        }
        arm_servo_release(ARM_AXIS_EXTEND);s.fine_drive_ms=0;s.fine_drive_dur_ms=0;s.fine_drive_cont=false;
        s.quiet_ms=now;s.fine_n=0;return;
    }
    arm_servo_release(ARM_AXIS_EXTEND);
    if(s.quiet_ms==0)s.quiet_ms=now;
    if(now-s.quiet_ms<ARM_VIS_CMD_HOLD_MS)return;
    // 窗口按**新帧**采样，不按控制拍：同一帧重复计入 12 次只是把 20ms 的拍数
    // 冒充成 12 个独立样本，白等时间、又不增加信息（相机实测 58.9FPS）。
    if(s.fine_last_frame==s.frame_id)return;
    s.fine_last_frame=s.frame_id;
    if(s.fine_n==0)s.fine_since=now;
    if(s.fine_n==ARM_VIS_FINE_SAMPLES){
        memmove(s.fine_cu,s.fine_cu+1,(ARM_VIS_FINE_SAMPLES-1)*sizeof(float));
        memmove(s.fine_cv,s.fine_cv+1,(ARM_VIS_FINE_SAMPLES-1)*sizeof(float));s.fine_n=ARM_VIS_FINE_SAMPLES-1;
    }
    s.fine_cu[s.fine_n]=s.u;s.fine_cv[s.fine_n]=s.v;
    if(++s.fine_n<ARM_VIS_FINE_SAMPLES || now-s.fine_since<ARM_VIS_FINE_WINDOW_MS)return;
    float mu=0,mv=0;for(int i=0;i<ARM_VIS_FINE_SAMPLES;++i){mu+=s.fine_cu[i];mv+=s.fine_cv[i];}
    mu/=ARM_VIS_FINE_SAMPLES;mv/=ARM_VIS_FINE_SAMPLES;
    float vu=0,vv=0;for(int i=0;i<ARM_VIS_FINE_SAMPLES;++i){vu+=(s.fine_cu[i]-mu)*(s.fine_cu[i]-mu);vv+=(s.fine_cv[i]-mv)*(s.fine_cv[i]-mv);}
    const float su=sqrtf(vu/ARM_VIS_FINE_SAMPLES),sv=sqrtf(vv/ARM_VIS_FINE_SAMPLES);
    // ⚠ 抖动过大的窗不能用来决策：实测 t173 有一窗 su=1.56（目标还在动），
    //    按它算出来的 mu=-3.27 是瞬态，直接把单向扫描带进"越零"死循环。
    if(su>ARM_VIS_FINE_SIGMA_MAX_PX*1.5f || sv>ARM_VIS_FINE_SIGMA_MAX_PX*1.5f){
        Serial.printf("[AV] 精修窗抖动过大 mu=%.2f mv=%.2f su=%.2f sv=%.2f 丢弃重采\n",
                      (double)mu,(double)mv,(double)su,(double)sv);
        s.fine_n=0;s.fine_since=0;return;
    }
    s.fine_n=0;s.fine_since=0;
    // 换向回差在线标定（先于本轮决策）：用上一条换向步的落点残差反解 b。
    // gt 取模型的 ARM_VIS_FINE_GT_FRAC 倍（实机量到 7.2px/° vs 模型 8.03）。
    if (s.fine_step_pending) {
        s.fine_step_pending = false;
        const float dpsi = s.psi_deg - s.fine_step_psi0;
        const float du = mu - s.fine_step_mu;
        // 通用换向步恒等式（run=发步前已累积的同向命令，m=本步角度）：
        //   run+m > b_true 时 Δu = −sign(u0)·gt·(run+m−b_true)  ⇒  b_true = run+m+Δu·sign(u0)/gt
        // ・起/折返 run=0；・续步 run=psi_run。
        // 两条分支，判据是 |Δu|：
        //  · >0.15px ⇒ 已穿透回差，用恒等式直接解出 b_true。阈值必须小：起步常只挪
        //    0.15~0.3px，卡 0.3 就不更新，b 停在旧值 1.35，下一步按 1.35 补回差一步冲出
        //    10px（t463_2/t463_9 都是这条链）。
        //  · ≤0.15px ⇒ 只说明 run+m ≲ b_true，解不出真值，只能把**下界**抬到 span+0.4。
        // ⛔ 不要把下界分支的阈值抬高到 0.5px 去"接住噪声"：0.15~0.5px 的续步本来可以
        //    解出真值（常常是 b 偏小的方向），改判成下界会把 b 一路顶到 2.5 上限，
        //    随后一步过冲（t469 加了这条：9 轮里 3 轮 >5s）。
        if (!s.fine_step_stale && fabsf(dpsi) > 0.05f) {
            const float span = s.fine_step_run + fabsf(dpsi);
            const float gt = k_psi() * ARM_VIS_FINE_GT_FRAC;
            const float su0 = (s.fine_step_mu > 0.0f) ? 1.0f : -1.0f;
            const float along = -du * su0;   // >0 = 朝减小 |mu| 的方向移动
            float nb = s.fine_b_est;
            if (fabsf(du) > 0.15f) {
                // 落点对得上方向 ⇒ 用恒等式直接解 b_true（含换向步与已啮合的续步）。
                nb = clampf(span + du * su0 / gt, 0.3f, 2.5f);
            } else {
                // 基本没动 ⇒ 只得到下界。
                // ⚠ 这里试过的四种改法全部实测更差，不要再动：
                //   · "已啮合就不更新"闸门      → t474 7/10 DONE
                //   · 单步限幅 0.5°             → t470 4/9 <5s
                //   · 判据改成"相对期望位移<10%" → t485 1/10 <5s（median 5.67s）
                //   · 大误差粗段走满量           → FINE 1600→2390ms，整体更差
                nb = clampf(fmaxf(s.fine_b_est, span + ARM_VIS_PSI_SLIP_MARGIN_DEG), 0.3f, 2.5f);
            }
            (void)along;
            if (fabsf(nb - s.fine_b_est) > 0.03f)
                Serial.printf("[AV] 回差在线 b=%.2f→%.2f (mu %.2f→%.2f 步%.2f°%s)\n",
                              (double)s.fine_b_est,(double)nb,(double)s.fine_step_mu,(double)mu,(double)dpsi,
                              fabsf(du) > 0.15f ? "" : " 下界");
            s.fine_b_est = nb;
        }
    }
    // 实测伸缩增益：只有本窗与上一窗之间确实动过伸缩才算，Δd足够大才有信噪比。
    const int32_t d_now=arm_get_pos(ARM_AXIS_EXTEND);
    if(s.kd_have_prev){
        const float dd_mm=(float)(d_now-s.kd_prev_d)/ARM_EXTEND_COUNTS_PER_MM;
        if(fabsf(dd_mm)>0.5f){ // 位移太小则信噪比不足，宁可不更新（t63曾把2.6估成4.1）
            const float kd=fabsf((mv-s.kd_prev_mv)/dd_mm);
            // 低位 kd 实测 2.5~2.9px/mm。原夹持 [0.3,8.0] 太宽：一旦估成 0.3，
            // 脉冲就放大 8 倍（实测 t252 一条脉冲走 3.5~10mm），纵向来回冲、u 被耦合带跑。
            if(kd>1.2f && kd<6.0f) s.kd_est=clampf(0.7f*s.kd_est+0.3f*kd,1.2f,6.0f);
        }
    }
    s.kd_prev_d=d_now;s.kd_prev_mv=mv;s.kd_have_prev=true;
    // 记录"最好落点/连续无改善次数"：转臂在小角度上可能根本不动，反复逼近只是空耗时间。
    const float au=fabsf(mu);
    if(au < s.fine_best_u) s.fine_best_u = au;
    // 停滞只记水平步；越过零点时即使两侧 |u| 相近，也确实移动了。
    // t493_6: -2.75→+2.65px 走了 5.4px，原判据却记作第四次停滞并失败。
    // 此时交给后面的折返分支；修正次数和耗时仅统计，不作为失败条件。
    if(s.fine_horiz_pending){
        s.fine_horiz_pending=false;
        const bool crossed = (mu > 0.0f) != (s.fine_step_mu > 0.0f) &&
                             fabsf(mu - s.fine_step_mu) >= ARM_VIS_FINE_IMPROVE_PX;
        if(au < s.fine_horiz_u0 - ARM_VIS_FINE_IMPROVE_PX || crossed) s.fine_stall=0;
        else if(s.fine_stall<200) ++s.fine_stall;
    }
    s.fine_seen_u=true;
    // 统计只决定"该动谁"；最终放行仍是SETTLE逐新帧±2px+单环+几何，不用均值代替验收。
    s.fine_margin_ok=fine_window_ok(mu,mv,su,sv);
    // age = 帧到达本机(中断收帧)到被本拍消费的毫秒数，用来实测"链路+排队"时延。
    // dt = 上一窗到本窗的间隔。省时间的第一步是知道每个 0.4~0.5s 花在哪，而不是继续猜参数。
    const uint32_t wdt = s.fine_prev_t ? (now - s.fine_prev_t) : 0;
    s.fine_prev_t = now;
    Serial.printf("[AV] 精修窗 mu=%.2f mv=%.2f su=%.2f sv=%.2f age=%ums dt=%ums %s d=%ld z=%ld\n",(double)mu,(double)mv,
                  (double)su,(double)sv,(unsigned)s_frame_age,(unsigned)wdt,s.fine_margin_ok?"->SETTLE":"->动作",
                  (long)arm_get_pos(ARM_AXIS_EXTEND),(long)arm_get_pos(ARM_AXIS_LIFT));
    // ① 已进半格带：停稳交SETTLE判定（每帧±2px、单环、宽高比、贴边仍全部成立）。
    if(s.fine_margin_ok && centered()){stop_velocity();enter(ARM_VIS_SETTLE);return;}
    // ② 纵向：有界脉冲 + 阻尼。连续闭环在实测里因 EMA 滞后会冲过头（t98：v 在
    //    ±2px 之间来回，触发逼近停滞直接失败），脉冲+阻尼是单调收敛的。
    if(fabsf(mv)>ARM_VIS_FINE_V_ACT_PX){fine_drive_extend(mv);return;}
    // ③ 水平：记录本档位实测落点→选下一个可执行档位；已是最优档不原地重发。
    if(fabsf(mu)>ARM_VIS_FINE_SETTLE_PX){
        // 修正次数/像素无改善不是物理故障：安全反馈正常时继续，无累计截止。
        // 已在验收带内、且上一段逼近没能改善落点 ⇒ 到机构极限，交SETTLE逐帧判，不再空转。
        if(au<=ARM_VIS_DZ_PX && s.fine_stall>=1){s.fine_margin_ok=true;stop_velocity();enter(ARM_VIS_SETTLE);return;}
        // 像素无改善仅用于诊断，不等同于编码器堵转，不能截断修正。
        record_landing(mu);
        // 单向扫描沿用控制律，不改变步长/回差/验收参数。
        if (1) {
            // 回差是"方向确定"的，不是随机的：只要始终朝同一方向逼近，回差在第一次
            // 反向移动时被一次性吃掉，之后每步落点 = 角度 − 固定回差，可复现。
            // 实测（t158/t159）低位回差 >1.2°（≈10px@w=255），来回换向必然跳 13px，
            // 这就是"固定步长/自适应步长都在噪声里打转"的根因。
            // 精修一律用**模型**增益，不用被污染的实测割线：割线被回差/耦合压到 0.6×模型以下
            // （t400 实测 g=4.74~4.94），而模型 k=4.66·w/148 在 w=255 给 8.03px/°，
            // 实机直接量到 gt≈7.2px/°（与 15 条换向步反解一致）。取模型 ⇒ 每步略欠冲、不越零；
            // 只有越零才触发换向，换向才付回差——回差用大了就是 t400 的 ±3~5px 极限环。
            const float g=k_psi();
            const float want_dir=(mu>0.0f)?-1.0f:1.0f;
            if (s.fine_scan_dir==0.0f) {
                s.fine_scan_dir=want_dir; s.fine_mu_prev=mu;
                // 首步是否补回差按 psi_direction 判：同向说明回差多半已被粗段吃掉，补了就是过冲。
                // （一律补 b 会在 b 真值≈0.3° 的批次里把 1.5px 的误差打成 13px，见 t455_1。）
                float mag=fabsf(mu)/g;
                const bool reverse=(s.psi_direction!=0 && (float)s.psi_direction!=want_dir);
                if (reverse) mag+=s.fine_b_est;   // 换向：先把回差吃掉
                mag=clampf(mag,ARM_VIS_PSI_MIN_STEP_DEG*2.0f,ARM_VIS_PSI_FINE_STEP_MAX_DEG);
                const float dpsi=want_dir*mag;
                s.psi_run=dpsi; s.fine_step_run=0.0f;
                s.fine_step_mu=mu; s.fine_step_psi0=s.psi_deg; s.fine_step_rev=reverse; s.fine_step_pending=true;
                s.fine_step_b=reverse?s.fine_b_est:0.0f;
                s.fine_horiz_u0=fabsf(mu); s.fine_horiz_pending=true; s.fine_step_stale=false;
                Serial.printf("[AV] 精修扫描起 mu=%.2f g=%.2f b=%.2f 步=%.2f°(≈%.1fpx)%s\n",(double)mu,(double)g,
                              (double)s.fine_b_est,(double)dpsi,(double)(mag*g),reverse?" 含回差补偿":"");
                begin_approach(arm_rot_quantized_deg(s.psi_deg+dpsi));
                return;
            }
            if ((mu>0.0f)!=(s.fine_mu_prev>0.0f)) {
                // 越过零点。⛔ 不能直接交 SETTLE：SETTLE 发现不居中会踢回 FINE，而 FINE 一进来
                //    又判"越零"→ 死循环（实测 t173 就是这样耗到失败的）。
                // 已经在验收带内才交 SETTLE；否则反向回来半步（换向要补回差），继续收敛。
                if (fabsf(mu)<=ARM_VIS_FINE_ACCEPT_PX+0.6f && centered()){
                    Serial.printf("[AV] 精修扫描越零 mu=%.2f（上一步 %.2f）交SETTLE\n",(double)mu,(double)s.fine_mu_prev);
                    s.fine_margin_ok=true; stop_velocity(); enter(ARM_VIS_SETTLE); return;
                }
                s.fine_scan_dir=-s.fine_scan_dir;
                s.fine_mu_prev=mu;
                const float mag=clampf(fabsf(s.fine_mu_prev)/g+s.fine_b_est,
                                       ARM_VIS_PSI_MIN_STEP_DEG*2.0f,ARM_VIS_PSI_FINE_STEP_MAX_DEG);
                s.psi_run=s.fine_scan_dir*mag; s.fine_step_run=0.0f;   // 换向 ⇒ 同向累积命令清零重算
                s.fine_step_mu=mu; s.fine_step_psi0=s.psi_deg; s.fine_step_rev=true; s.fine_step_pending=true;
                s.fine_step_b=s.fine_b_est;
                s.fine_horiz_u0=fabsf(mu); s.fine_horiz_pending=true; s.fine_step_stale=false;
                Serial.printf("[AV] 精修扫描折返 mu=%.2f b=%.2f 步=%.2f°\n",(double)mu,(double)s.fine_b_est,(double)(s.fine_scan_dir*mag));
                begin_approach(arm_rot_quantized_deg(s.psi_deg+s.fine_scan_dir*mag));
                return;
            }
            s.fine_mu_prev=mu;
            // 末段收细：|mu|<4px 时只走 1 个 PWM 步（低位 ≈1.3px）。
            // 固定 2 步（2.6px）会在 ±2.6px 处落地，正好卡在 ±2px 验收带外——
            // 实测 t199/t202 两次失败都停在 |u|=2.3~2.6px。
            // 最小步固定 2 个 PWM 步(0.34°≈1.8px)：1 步(0.17°)在低位**低于转臂分辨率**，
            // 实测 t243 连发 6 次 0.17° 而 mu 纹丝不动（-4.16→-3.76→-3.30→-3.81→-4.00），纯空耗。
            // 同向续步**不付回差**（回差在换向那一步已被吃掉），落点 = gt·Δψ，
            // 所以直接按 |mu|/g 一步到位，比固定 2 个 PWM 步(0.34°≈2.4px)少走几步。
            // ⚠ "回差已被吃掉"只是个假设：从粗段/下降段进精修时，转臂上次命令的方向与
            //   实际齿系啮合方向未必一致。t430_6 实测：起 0.34° 落点纹丝不动（−2.35→−2.55），
            //   再一条 0.34° 却一次跳 5.9px。所以先看**上一步实际挪了多少**：
            //   几乎没挪 ⇒ 回差还没吃掉 ⇒ 这次把它补上（补上之后才是真续步）。
            // 只有"上一步是同向续步、且这一步确实没怎么动"才补回差。两个排除项都是实测踩出来的：
            //  · 换向步本来就欠冲一个 b（落点差 b·gt≈10~16px），拿它当"没动"会再加一次 b，
            //    一步冲出 2b·gt：t451_1 的续步 2.00° 把 u 从 −1.90 直接打到 +14.25。
            //  · 纵向脉冲会通过轴间耦合改 u，脉冲之后的落点不能拿来判水平步是否有效：
            //    t451_5 的续步因此被判"没动"，加了 b 后从 1.30 冲到 −8.90。
            // 回差按**同向累积命令**算，不按"上一步动没动"。落点对回差是不敏感的：
            // 回差刚好吃满时位移也只有 0.2~0.3px，与"回差远大于估计"从落点上看一模一样。
            // 实测 t459_2：起 1.73°→0.30px，续 0.38°→0.15px，第三条续 1.76°→11.9px；
            // 唯一自洽的解释是"累积 3.82° 刚好过掉 b≈2.1°"，而"上次没动就补 b"的写法会在
            // 第二条就补 1.35°，总命令同样 3.82° 但落点多冲一截，随即 stall 判死。
            // psi_run = 本轮同向累积命令 ⇒ 剩余回差 = max(b − psi_run, 0)，构造上不会多补。
            const float dir=s.fine_scan_dir;
            const float run_before=(s.psi_run*dir>0.0f)?fabsf(s.psi_run):0.0f;
            float add=fmaxf(s.fine_b_est-run_before,0.0f);
            float mag=fabsf(mu)/g+add;
            const float cont=clampf(mag,ARM_VIS_PSI_MIN_STEP_DEG*2.0f,ARM_VIS_FINE_CONT_STEP_MAX_DEG);
            const float dpsi=dir*cont;
            s.fine_step_run=run_before;
            s.psi_run=(run_before>0.0f)?s.psi_run+dpsi:dpsi;
            s.fine_step_mu=mu; s.fine_step_psi0=s.psi_deg; s.fine_step_rev=(add>0.0f); s.fine_step_pending=true;
            s.fine_step_b=add;
            s.fine_horiz_u0=fabsf(mu); s.fine_horiz_pending=true; s.fine_step_stale=false;
            Serial.printf("[AV] 精修扫描续 mu=%.2f 步=%.2f°(≈%.1fpx)%s\n",(double)mu,(double)dpsi,(double)(fabsf(dpsi)*g),add>0.0f?" 补回差":"");
            begin_approach(arm_rot_quantized_deg(s.psi_deg+dpsi));
            return;
        }
        const float cur=arm_rot_quantized_deg(s.psi_deg);
        float goal=arm_rot_quantized_deg(psi_goal_from_records(mu));
        // 定步长下限：一步小于两个PWM步（≈0.33°≈2.6px）时落点根本改不动，
        // 会被"逼近停滞"判死。饱和框下插值零点常常正好落在这个区间里（实测 t103/t107）。
        // 最小步必须**大于换向回差**，否则整步被回差吃掉、u 纹丝不动：
        // t358 连发 −1.51°+0.34°+0.34°（2.19°）u 只动 0.15px，空耗到停滞。
        const float minstep=fmaxf(ARM_VIS_PSI_MIN_STEP_DEG*2.0f,ARM_VIS_PSI_BACKLASH_DEG+0.3f);
        if(fabsf(goal-cur)<minstep){
            // 已在验收带内就地交SETTLE；否则至少推两个PWM步，保证每一步都"动得了"。
            if(fabsf(mu)<=ARM_VIS_FINE_ACCEPT_PX){s.fine_margin_ok=true;stop_velocity();enter(ARM_VIS_SETTLE);return;}
            goal=arm_rot_quantized_deg(s.psi_deg+(mu>0 ? -minstep : minstep));
            if(fabsf(goal-cur)<0.01f){s.fine_margin_ok=true;stop_velocity();enter(ARM_VIS_SETTLE);return;}
        }
        begin_approach(goal);return;
    }
    // ④ 两轴都已进带（上面兜底；不同时动两个轴）。
    // ⚠ 必须同时把 fine_margin_ok 置真：SETTLE 的判据是 !centered() || !fine_margin_ok，
    //   从这条路径进 SETTLE 时窗口均值未必达标（t420_6：mu=−1.10 但 sv=1.40>σ门），
    //   留着 false 就保证 400ms 后被踢回精修，白跑一个来回（实测 0.83s）。
    if(centered()){s.fine_margin_ok=true;stop_velocity();enter(ARM_VIS_SETTLE);}
}
static void do_settle(uint32_t now) {
    stop_velocity();
    if (!single_large()) {
        s.hold = 0;
        if (multi_persist(now)) { s.bad_rings_ms = 0; enter(ARM_VIS_RANGE); }
        return;
    }
    s.bad_rings_ms = 0;
    // 终态在验收带边缘抖动时，单帧出带就踢回精修会让 FINE↔SETTLE 互相踢到超时
    // （实测 t174：u=0.5 却跑了 21 条命令 12s）。单帧出带只重置计数，持续才回精修。
    if (!centered() || !s.fine_margin_ok) {
        // 单帧越带不能验收，但也不能让真实偏心在 SETTLE 里无限重攒：
        // t494_3 已进 SETTLE，却因 u 在 -1..-3px 反复越带停了 4.1s。
        s.hold = 0;
        if (s.settle_bad_count < 255) ++s.settle_bad_count;
        if (s.bad_center_ms == 0) s.bad_center_ms = now;
        // 至少观察 800ms、累计 8 个独立越带帧后再判落点偏置，避免正常量化抖动
        // 被过早踢回精修。原有连续 400ms 出带路径继续兜底。
        if ((s.settle_bad_count < 8 || now - s.t_state < 800) &&
            now - s.bad_center_ms < ARM_VIS_SETTLE_KICK_MS) return;
        s.bad_center_ms = 0;
        s.fine_scan_dir=0.0f; s.psi_run=0.0f; s.fine_step_pending=false;
        enter(ARM_VIS_FINE); return;
    }
    s.bad_center_ms = 0;
    if (arm_rot_busy() || s.psi_pending) return;
    // 每拍都检验，中间超差立即重置；时间窗之后还需连续N个独立新帧。
    if (now - s.t_state < ARM_VIS_SETTLE_MS) return;
    if (++s.hold >= ARM_VIS_N_HOLD) finish(ARM_VIS_R_OK);
}

bool arm_vis_start(float psi_target_deg) {
    return arm_vis_start_at(psi_target_deg, ARM_VIS_D_PRESET_COUNTS);
}

bool arm_vis_start_at(float psi_target_deg, int32_t d_counts) {
    if (arm_vis_active() || !arm_is_calibrated() || !arm_is_present() || arm_is_busy() || arm_rot_busy()) return false;
    // 目标角可运行期指定（连续扫描要对中“刚看见的那一个环”）。<0 ⇒ 用宏的示教角（原行为）。
    // 高侧预置角 = 目标角 + 同一份同向偏置，保持“减角逼近”这一与放置示教一致的到位方向。
    const float offset = ARM_VIS_PSI_PRESET_DEG - ARM_VIS_PSI_TARGET_DEG;
    const float target = (psi_target_deg < 0.0f) ? ARM_VIS_PSI_TARGET_DEG : psi_target_deg;
    const float preset = target + offset;
    if (!(target >= ARM_ROT_MIN_DEG && target <= ARM_ROT_MAX_DEG)) return false;   // NaN 也在此被拒
    if (preset < ARM_ROT_MIN_DEG || preset > ARM_ROT_MAX_DEG) return false;
    stop_velocity(); memset(&s, 0, sizeof(s));s_acq_count=0;
    s.psi_target_deg = target; s.psi_preset_deg = preset;
    // d_counts<=0 ⇒ 保持当前伸出距离就地起对中（交接“保半径”）。见 do_preset 预置①。
    s.d_preset = (d_counts > 0) ? d_counts : 0;
    s.handoff = (psi_target_deg >= 0.0f);   // 运行期指定目标角 = 交接启动
    s.handoff_full_locked = false;
    s.state = ARM_VIS_PRESET; s.t0 = s.t_state = s.command_ms = s.last_target_ms = millis();
    s.stream_retry_ms=s.t0; // 启动重试时钟，避免以系统运行时长触发立即重发
    s.psi_deg = arm_rot_command_deg(); // 命令角不是测量角，不假定每轮从校准0°开始
    s.kd_est = ARM_VIS_K_D_LOW_PX_PER_MM; // 低位实测初值；每窗按真实位移再更新
    s.fine_b_est = ARM_VIS_PSI_BACKLASH_DEG; // 换向回差先验（15 条换向步反解 1.33±0.09°），轮内在线修正
    s.fine_prev_u = 1e9f; s.fine_seen_u = false;
    s.kd_have_prev = false;
    arm_cam_set_capture_mode(ARM_CAP_STANDBY);
    arm_cam_clear_queue();
    publish(s.t0);
    Serial.printf("[AV] 启动（目标角 ψ%.1f°/预置 ψ%.1f°/d%d%s/z%d，精修带%.2fpx，无累计时间失败门）\n",
                  (double)s.psi_target_deg,(double)s.psi_preset_deg,
                  (int)(s.d_preset > 0 ? s.d_preset : arm_get_pos(ARM_AXIS_EXTEND)),
                  s.d_preset > 0 ? "" : "（保半径）",
                  (int)ARM_LIFT_GROUND_CONTACT_COUNTS,(double)ARM_VIS_FINE_SETTLE_PX);
    return true;
}
void arm_vis_abort(void) { if (arm_vis_active()) finish(ARM_VIS_R_ABORTED); }
bool arm_vis_active(void) {
    return s.state != ARM_VIS_IDLE && s.state != ARM_VIS_DONE && s.state != ARM_VIS_FAIL;
}
void arm_vis_tick(void) {
    if (!arm_vis_active()) return;
    const uint32_t now = millis();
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
        // 相机断流看门狗：臂端相机只在收到抓帧模式后才上行，若那条命令丢了/被吞，
        // 无新帧时停住等待，按间隔重发模式，不按累计时长放弃。
        // ⚠ 实测 2026-10-13：**重复发同一个 PERIODIC 无效**（相机侧边沿触发，连发 #25~#28 仍无帧，
        //   一直卡到 954ms+25s 后靠桥侧 mode 0→1 才恢复）。所以断流重试必须**先落 STANDBY 再回
        //   PERIODIC（一次真正的边沿）**，否则看门狗等于空转、表现为“原地等待”。
        if (!arm_cam_vision_ready(ARM_VIS_STREAM_WD_MS)) {
            if (s.stream_wd_phase == 0 && now - s.stream_retry_ms >= ARM_VIS_STREAM_WD_MS) {
                if (s.stream_wd_n < UINT16_MAX) ++s.stream_wd_n;
                arm_cam_set_capture_mode(ARM_CAP_STANDBY);          // 先落 0
                s.stream_wd_phase = 1; s.stream_wd_edge_ms = now;
                Serial.printf("[AV!] 相机断流 >%dms：落 STANDBY #%u\n",
                              (int)ARM_VIS_STREAM_WD_MS, (unsigned)s.stream_wd_n);
            } else if (s.stream_wd_phase == 1 &&
                       now - s.stream_wd_edge_ms >= ARM_VIS_STREAM_DWELL_MS) {
                arm_cam_set_capture_mode(ARM_CAP_PERIODIC);          // 停够 dwell 再回 1
                arm_cam_clear_queue();
                s.stream_wd_phase = 0; s.stream_retry_ms = now;
                Serial.printf("[AV!] 相机断流：停 %dms 后回 PERIODIC #%u\n",
                              (int)ARM_VIS_STREAM_DWELL_MS, (unsigned)s.stream_wd_n);
            }
        } else if (s.stream_wd_phase) {
            s.stream_wd_phase = 0;   // 帧回来了，相位复位
        }
        // 等待新帧并节流重发，不按3秒局部计时放弃。
        publish(now); return;
    }
    if ((uint32_t)(frame_id - s.frame_id) != 1) {
        // 最新缓存跨过了未检查的消息，不能把中间未知样本算作连续稳定。
        s.hold = 0; s.psi_stable = 0;s.psi_window_n=0;s.psi_stable_since=0; s.quiet_ms = 0; s.fine_n = 0;s.fine_since=0;s.fine_margin_ok=false;
        if (s.state == ARM_VIS_SETTLE) s.t_state = now;
    }
    s.frame_id = frame_id;
    s.stream_retry_ms=now;
    // ⚠ 试过按帧内实测提前放行沉降（连续 N 帧 |u| 抖动 < 阈值就结束等待）：三批都不如死等。
    //   QUIET_PX=0.35/5帧/120ms → 3.62s、5.62s（median 5.62，4/10<5s）；
    //   收紧到 0.20/6帧/150ms → median 4.67、6/10<5s。基线的死等 250ms 是 median 4.06、69%<5s。
    //   原因："帧间几乎不动"在机构还在缓慢回弹时同样成立，提前采信等于把回弹中的落点当终值。
    if(s.state==ARM_VIS_ACQUIRE && s_acq_count<12){
        s_acq_n[s_acq_count]=s_frame_n;s_acq_age[s_acq_count]=s_frame_age;
        memcpy(s_acq_log[s_acq_count],s_frame_items,s_frame_n*sizeof(arm_cam_item_t));++s_acq_count;
    }
    if (!read_target()) {
        stop_velocity(); s.hold = 0; s.quiet_ms = 0; s.psi_stable = 0;s.psi_window_n=0;s.psi_stable_since=0; s.fine_n = 0; s.fine_since=0;s.fine_margin_ok=false; s.psi_center_since=0;s.psi_center_frames=0;
        if (s.state == ARM_VIS_SETTLE) s.t_state = now;
        // 保留原目标关联，停住等待恢复，不按累计时长退出。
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
            publish(now); return; // 异常帧不行动、不累计；不拿旧误差填零
        }
        s.bad_shape_ms = 0;
        if (s.w_px > ARM_VIS_BOX_MAX_PX || s.h_px > ARM_VIS_BOX_MAX_PX) {
            stop_velocity(); s.hold=0; s.fine_n=0; s.fine_margin_ok=false;
            if(s.state==ARM_VIS_SETTLE)s.t_state=now;
            publish(now); return; // 不可信尺寸暂停，不当作机械故障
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

// ── 对中核心：上下文 / 发布 / 运动原语 / 目标锁定（感知）────────────────
// 职责：持有本轮对中上下文；把控制律的中间量发布成 0x31 快照；提供连续速度与
//       转臂绝对角原语；从最新观测里锁定/保持唯一目标框。
// 单位：像素（u/v/w/h）、度（ψ）、mm/s（速度）；编码器计数只在边界换算。
// 依赖：align_internal.h（上下文）、ctrl.h（唯一运动入口）、link/arm_cam.h（观测）。
// 禁止：不直接碰器件层；不按"贴边/尺寸/半径"做行进否决（那是验收或恢复路径的权能）。

#include <Arduino.h>
#include "link/usb_tx.h"
#include <math.h>
#include <string.h>

#include "manip/arm/getring/align/align_internal.h"
#include "chassis_config.h"
#include "link/arm_cam.h"
#include "manip/arm/ctrl/ctrl.h"

AlignContext s;
align_status_t s_pub;
arm_cam_item_t s_frame_items[ARM_CAM_MAX_ITEMS];
uint8_t s_frame_n;
uint32_t s_frame_age;
arm_cam_item_t s_acq_log[ALIGN_ACQ_LOG_N][ARM_CAM_MAX_ITEMS];
uint8_t s_acq_n[ALIGN_ACQ_LOG_N], s_acq_count;
uint32_t s_acq_age[ALIGN_ACQ_LOG_N];

float clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}
void align_publish(uint32_t now) {
    s_pub.state = s.state; s_pub.reason = s.reason;
    s_pub.n_rings = s.n_rings; s_pub.ring_no = s.ring_no;
    s_pub.hold = s.hold; s_pub.iters = s.iters;
    s_pub.u_err = (int16_t)lroundf(s.u); s_pub.v_err = (int16_t)lroundf(s.v);
    s_pub.w_px = s.w_px; s_pub.h_px = s.h_px;
    s_pub.psi_deg = (uint8_t)lroundf(s.psi_deg); // 仅兼容显示，不作为执行反馈
    s_pub.d_counts = ctrl_axis_counts(ARM_AXIS_EXTEND);
    s_pub.z_counts = ctrl_axis_counts(ARM_AXIS_LIFT);
    s_pub.elapsed_ms = now - s.t0;
}
// 两轴一起退出连续速度模式：任何收尾/中止路径都必须经过这里。
// 连续速度没有目标位置——不显式 release 就没有任何停车机制。
void align_stop_velocity(void) {
    ctrl_release_retract_velocity();
    ctrl_release_lower_velocity();
}
void align_finish(uint8_t reason) {
    align_stop_velocity();
    // 失败还要停止绝对目标运动；不能只摘连续速度模式。
    if (reason != ALIGN_R_OK) ctrl_stop();
    if (reason == ALIGN_R_OK &&
        (ctrl_axis_failed(ARM_AXIS_LIFT) || ctrl_axis_failed(ARM_AXIS_EXTEND))) {
        reason = ALIGN_R_MOVE_FAIL; ctrl_stop();
    }
    s.reason = reason;
    s.state = reason == ALIGN_R_OK ? ALIGN_DONE : ALIGN_FAIL;
    arm_cam_set_capture_mode(ARM_CAP_STANDBY);
    align_publish(millis());
    // 失败时的采帧快照（诊断用；只在失败/交付时打印一次，不参与控制）。
    for(uint8_t j=0;j<s_acq_count;++j){
        LOG.printf("[AQ] f%u age%lu",j,(unsigned long)s_acq_age[j]);
        for(uint8_t i=0;i<s_acq_n[j];++i){const auto &v=s_acq_log[j][i];
            LOG.printf(" (%.3f,%.3f,%u,%u,s%u,no%u,f%02x)",(double)v.cu_px,(double)v.cv_px,v.w_px,v.h_px,v.score_pct,v.ring_no,v.flags);}
        LOG.println();
    }
    LOG.printf("[AV] %s reason=%u u=%.1f v=%.1f w=%u 环=%u psi=%.2f cmds=%u z=%ld d=%ld t=%lums\n",
                  reason == ALIGN_R_OK ? "DONE" : "FAIL", reason,
                  (double)s.u, (double)s.v, s.w_px, s.n_rings, (double)s.psi_deg,
                  s.psi_cmds, (long)s_pub.z_counts, (long)s_pub.d_counts,
                  (unsigned long)s_pub.elapsed_ms);
}
void align_enter(uint8_t state) {
    s.state = state; s.t_state = millis(); s.hold = 0; s.quiet_ms = 0; s.fine_n = 0; s.fine_since=0;
    s.fine_drive_ms = 0; s.fine_drive_dur_ms = 0;
    if(state==ALIGN_SETTLE) { s.settle_bad_count=0; s.settle_frame0=s.frame_id; }   // 终态窗按新帧数计
    if(state!=ALIGN_SETTLE)s.fine_margin_ok=false;
    LOG.printf("[AV] -> %s u=%.1f v=%.1f w=%u 环=%u z=%ld\n",
                  align_state_name(state), (double)s.u, (double)s.v,
                  s.w_px, s.n_rings, (long)ctrl_axis_counts(ARM_AXIS_LIFT));
}
// 连续速度下发：axis 0=升降 1=伸缩（与 device 的轴号一致）。
// mm_s 的符号语义与 counts 一致：升降 >0 = 下降，伸缩 >0 = 回缩。
// 返回 false 只在**真实故障**时发生（离线/未校准/回读失联等）；撞软限位余量导致的
// 方向性拒绝被钳为 0 并返回 true，由上层"够不着就接受/反算"的分支处理。
bool align_velocity(uint8_t axis, float mm_s) {
    if(mm_s!=0){
        s.fine_margin_ok=false;s.fine_n=0;s.fine_since=0;
        if(axis==ARM_AXIS_EXTEND) s.ext_dir = mm_s>0.0f?1:-1;   // 供精修脉冲判"是否换向"
    }
    const bool ok = (axis==ARM_AXIS_EXTEND) ? ctrl_retract_velocity(mm_s)
                                            : ctrl_lower_velocity(mm_s);
    if (ok) return true;
    if (axis == ARM_AXIS_EXTEND) {
        const int32_t d = ctrl_axis_counts(ARM_AXIS_EXTEND);
        const bool pinned = (mm_s < 0.0f) ? (d <= ARM_EXTEND_MIN_PULSES + ARM_SERVO_VEL_MARGIN_C2)
                                          : (d >= ARM_EXTEND_MAX_PULSES - ARM_SERVO_VEL_MARGIN_C2);
        if (pinned) return true;   // 钳为 0：不动作，但不算失败
    } else {
        const int32_t z = ctrl_axis_counts(ARM_AXIS_LIFT);
        const bool pinned = (mm_s > 0.0f) ? (z >= ARM_LIFT_MAX_PULSES - ARM_SERVO_VEL_MARGIN_C2)
                                          : (z <= ARM_LIFT_MIN_PULSES + ARM_SERVO_VEL_MARGIN_C2);
        if (pinned) return true;
    }
    LOG.printf("[AV!] @velocity axis=%d %.2fmm/s u=%.1f v=%.1f\n",(int)axis,(double)mm_s,(double)s.u,(double)s.v);
    align_finish(ALIGN_R_MOVE_FAIL);
    return false;
}
bool align_lift_can_descend(void) {
    return ctrl_axis_counts(ARM_AXIS_LIFT) < ARM_LIFT_MAX_PULSES - ARM_SERVO_VEL_MARGIN_C2;
}
// 转臂像素增益模型：k = k0 · w / w_cal（px/°）。增益随框尺度线性缩放。
float align_k_psi_px_per_deg(void) {
    return ARM_VIS_K_PSI * (float)s.w_px / ARM_VIS_CAL_W_PX;
}
// 每次只给一个完整角度目标（不做软件斜坡、不固定重发次数）。
bool align_command_psi_deg(float delta_deg, bool visual, bool quick) {
    const float want = s.psi_deg + delta_deg;
    if (want < ARM_ROT_MIN_DEG || want > ARM_ROT_SOFT_MAX_DEG ||
        !ctrl_rotate_to_deg(want)) { LOG.printf("[AV!] @command_psi want=%.2f cur=%.2f cal=%d\n",(double)want,(double)s.psi_deg,(int)ctrl_is_calibrated()); align_finish(ALIGN_R_MOVE_FAIL); return false; }
    s.psi_direction = delta_deg > 0.0f ? 1 : (delta_deg < 0.0f ? -1 : s.psi_direction);
    s.psi_deg = want; s.psi_cmds++; s.command_ms = millis();
    s.psi_pending = visual; s.psi_quick = quick; s.psi_ms = millis(); s.psi_stable = 0; s.psi_seen = false;
    s.psi_center_since=0;s.psi_center_frames=0;s.fine_margin_ok=false;
    s.psi_window_n=0;s.psi_stable_since=0;
    s.stable_cu = s.cu; s.stable_cv = s.cv;
    if (visual && s.iters < UINT8_MAX) ++s.iters; // 遥测计数饱和，不判失败
    return true;
}
// 转臂到位判定（busy 只是模型估计；真正的放行还要逐帧合格稳定窗，绝不以均值放行）。
bool align_psi_ready(uint32_t now) {
    if (!s.psi_pending) return !ctrl_rotate_busy();
    // 高侧预置只是给最终减角一个同向起点：等伺服把绝对目标走完即可，
    // 结构余振不影响落点，不必再套一整段稳定窗（每段省~1.5s）。
    if (s.psi_quick) {
        // 墙钟观察窗兜的是舵机小步的**机械响应**时间，不是图像管线延迟。
        // 实测（本模块 2026-10-22）：压到「伺服空闲 + 3 个新帧」(≈51ms) 后，粗修循环
        // 会在同一批新帧上重复下发同向步长（帧到即算一步），步长叠加 ⇒ 画面跳环、
        // 粗修步数 8→32/82、整轮 40.1s→43.4/51.8s。故必须以时长兜住机械响应。
        if (now - s.psi_ms < ARM_VIS_PSI_OBSERVE_MS) return false;
        s.psi_pending = false; return true;
    }
    if ((s.cu-s.stable_cu)*s.psi_direction >= ALIGN_PSI_SEEN_PX) s.psi_seen=true;
    if (!s.psi_seen && now-s.psi_ms>ARM_VIS_PSI_RESPONSE_TIMEOUT_MS) {
        if(ctrl_rotate_busy())return false; // 估算仍在运动时不得覆盖目标
        // 小步视觉位移不足不能证明故障，继续测量/修正。
        s.psi_pending=false; return true;
    }
    if(ctrl_rotate_busy() || !s.psi_seen || now-s.psi_ms<ARM_VIS_PSI_OBSERVE_MS){
        s.psi_window_n=0;s.psi_stable_since=0;return false;
    }
    const uint32_t sample_ms=now-s_frame_age; // 接收时间，不把 FIFO 补消费时刻当独立采样时间
    while(s.psi_window_n && sample_ms-s.psi_window_ms[0]>ARM_VIS_PSI_WINDOW_MS+ALIGN_PSI_WINDOW_SLACK_MS){
        --s.psi_window_n;
        memmove(s.psi_window_u,s.psi_window_u+1,s.psi_window_n*sizeof(float));
        memmove(s.psi_window_ms,s.psi_window_ms+1,s.psi_window_n*sizeof(uint32_t));
    }
    if(s.psi_window_n==ALIGN_PSI_WINDOW_CAP){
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
    // 窗口两半均值之差 / 半窗时长 = 漂移速率（px/s）：2000 = 2（半窗）×1000（ms→s），单位换算不是阈值。
    const float drift=fabsf(left/nl-right/nr)*2000.0f/(sample_ms-s.psi_window_ms[0]);
    if(drift>ARM_VIS_PSI_DRIFT_PX_S || sd>ARM_VIS_PSI_STABLE_SD_PX){
        s.psi_stable_since=0;
        // 硬上限：车身偏移时相机离转轴远，臂摆完画面要晃很久，漂移判据可能几秒不过。
        // 超时即按当前窗放行——精度由 SETTLE 逐新帧的验收兜底，不靠这里无限等。
        if(now-s.psi_ms<ARM_VIS_PSI_SETTLE_CAP_MS)return false;
        s.psi_pending=false;return true;
    }
    if(s.psi_stable_since==0)s.psi_stable_since=now;
    if(now-s.psi_stable_since<ARM_VIS_SETTLE_MS)return false;
    s.psi_pending=false;return true;
}
bool align_shape_ok(uint16_t w_px, uint16_t h_px) {
    if (w_px == 0 || h_px == 0) return false;
    return (float)(w_px > h_px ? w_px : h_px) <= (float)(w_px < h_px ? w_px : h_px) * ARM_VIS_BOX_ASPECT_MAX;
}
// 截断判定的唯一依据 = **形状 + 尺寸不合格**。
// 半环是长方形(≈2:1)被宽高比门拦下、碎片被尺寸门拦下，这两条才是真防御；
// "贴边"在本几何下必然误伤：参考点在 129.65（偏左），框宽 254 时正确对中的左距
// 本来就只有 2.15px，正确解天然贴左边，u 稍偏负就判截断 ⇒ 把正确解判成不合格是本末倒置。
// 返回值 = 需要回收的方向位（0 = 无需回收）。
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
    if (align_shape_ok(it.w_px, it.h_px) &&
        it.w_px >= ARM_VIS_ACQUIRE_MIN_PX && it.h_px >= ARM_VIS_ACQUIRE_MIN_PX) return 0;
    // 不合格的框：给出"往哪边回收"的方向。
    return (uint8_t)(near | clipped);
}
bool align_is_ring(const arm_cam_item_t &it) {
    if (!(it.flags & ARM_CAM_IF_VALID) || (it.flags & ARM_CAM_IF_IS_BALL)) return false;
    // 计数口径：贴边/低分/半环都算，但"明显不是环"的细长条不算——车身偏移后画面边缘
    // 会出现 26×244 这类背景伪框（长短边比 9.4），把它当环会让单环验收永远不成立。
    // 半环是长方形≈2.0，仍在计数内，半环防御一点没放宽。
    const uint16_t a = it.w_px > it.h_px ? it.w_px : it.h_px;
    const uint16_t b = it.w_px < it.h_px ? it.w_px : it.h_px;
    return b > 0 && (float)a / (float)b <= ARM_VIS_COUNT_ASPECT_MAX;
}
// 只在新 VISION_RESULT 上调用。计数包含贴边/低分的其他有效环，不靠过滤凑单环。
// 首选完整大框；只有贴边框时允许粗保视，不允许拿截断中心精修。
// 一旦锁定，丢失时停车等待原目标，绝不自动改追另一环。
bool align_read_target(void) {
    const arm_cam_item_t *items=s_frame_items;const uint8_t n=s_frame_n;
    if(s_frame_age>ARM_CAM_FRAME_TTL_MS)return false;
    s.n_rings = 0;
    // ── 低位剔除小环 ─────────────────────────────────────────────────
    // 三个圆环同尺寸同一平面，正常情况下框尺寸差不应大。取本帧最大框作参照：
    // 另一个检出的宽和高**都**比它小 ARM_VIS_DROP_SMALL_PX 以上 ⇒ 不是同一个环
    // （背景/更远的误检），剔除。半环只在一个方向上小（长边仍在），不会被剔除。
    // 只在低位（最大框已达测量尺度）启用：高位误检率大幅上升，那时剔除规则会被
    //    大误检框带着跑，反而更危险。
    uint16_t maxw = 0, maxh = 0;
    uint8_t n_ringish = 0;   // 本帧环类候选个数：判断"是不是只剩它一个"
    for (uint8_t i = 0; i < n; ++i) {
        const arm_cam_item_t &it = items[i];
        if (!align_is_ring(it)) continue;
        ++n_ringish;
        if (it.w_px > maxw) maxw = it.w_px;
        if (it.h_px > maxh) maxh = it.h_px;
    }
    const bool drop_small = maxw >= (uint16_t)(ARM_VIS_TARGET_W_PX - ARM_VIS_RANGE_TOL_PX);
    uint8_t dropped = 0;
    int best = -1; float best_dist = 1.0e9f;
    uint32_t area_max = 0; bool full_found = false;
    bool lock_ready = false;   // 本帧已选出"可直接锁定"的候选（完整框，或交接模式的单候选贴边兜底）
    for (uint8_t i = 0; i < n; ++i) {
        const arm_cam_item_t &it = items[i];
        if (!align_is_ring(it)) continue;
        if (drop_small && (int)maxw - (int)it.w_px > (int)ARM_VIS_DROP_SMALL_PX &&
                          (int)maxh - (int)it.h_px > (int)ARM_VIS_DROP_SMALL_PX) { ++dropped; continue; }
        ++s.n_rings;
        if (it.score_pct < ARM_VIS_MIN_SCORE || it.w_px == 0 || it.h_px == 0) continue;
        if (s.have_target) {
            // 正常逐帧尺度变化很小；不能把邻近的小框认作刚才的大目标。
            // 半环收回视野时短边会恢复近2倍，不能按完整框尺度门把原目标跟丢。
            const bool recovering = s.target_edge;
            // 新候选贴边不等于原目标正在恢复；完整框不能突然长到 1.6..3 倍换成背景。
            const float low = recovering ? ALIGN_TRACK_MIN_FRAC_EDGE : ALIGN_TRACK_MIN_FRAC;
            const float high = recovering ? ALIGN_TRACK_MAX_FRAC_EDGE : ALIGN_TRACK_MAX_FRAC;
            if (it.w_px < s.w_px * low || it.w_px > s.w_px * high ||
                it.h_px < s.h_px * low || it.h_px > s.h_px * high) continue;
            // 关联代价 = 位置差 + **尺寸差**（软代价，不硬拒）。
            // 检出框本来就有正常抖动、相机又在动，所以不能用"形状必须合格"这种理想假设；
            // 只按中心距离选也不行：同一帧里 255 的方形框和 204~225 的长条框（都是 ring 类）
            // 相距仅 45px 都在跟踪门内，关联会在两者间来回跳，粗修振荡 ±20px。
            // 把尺寸差按权重计入代价，就会一直跟着"既在附近、尺度也连续"的那个框。
            const float dx = it.cu_px-s.cu, dy=it.cv_px-s.cv;
            const float dw = (float)it.w_px-(float)s.w_px, dh = (float)it.h_px-(float)s.h_px;
            const float cost = dx*dx + dy*dy + ARM_VIS_ASSOC_SIZE_W*(dw*dw + dh*dh);
            // 关联门只用来拦"改选到另一环"，不因交接而收紧：拿它去卡已锁定目标的
            // 帧间跳动，贴边目标一跳就丢、退回"停车等原目标"的死等。
            const float gate = ARM_VIS_TRACK_GATE_PX;
            if (cost < best_dist && cost <= gate * gate) { best_dist = cost; best = i; }
        } else if (s.handoff && ARM_VIS_HANDOFF_LOCK) {
            // 交接启动：**只按"完整框"锁定，且只认第一个**，绝不按"离参考点最近"选。
            // 交接角常同时看到两个环的完整框，而"离参考点最近"会锁到上一轮刚对过的那个环
            // （它在交接角恰好更靠近参考点），于是扫描原地打转。
            // 正确语义：交接是"我在这个角看见了环"，锁谁由**首个完整框**决定；
            // 是否新环由对中结果的角度去重判定（见 getring），不在这里猜。
            const bool full = edge_sides(it) == 0 && align_shape_ok(it.w_px, it.h_px) &&
                              it.w_px >= ARM_VIS_ACQUIRE_MIN_PX && it.h_px >= ARM_VIS_ACQUIRE_MIN_PX;
            if (full && best < 0) { best = i; best_dist = 0.0f; s.handoff_full_locked = true; lock_ready = true; }
            // 当帧**只有一个**环候选、它虽被边缘裁切但不小于采集门时，不能空等：
            // 裁切框的中心偏、方向不偏，粗段照样能把它拉回画面，进框后自动升级为完整框。
            // 多个候选时仍然只认完整框 —— 防"在交接角锁到上一轮刚对过的那个环"。
            else if (!s.handoff_full_locked && best < 0 && n_ringish == 1 &&
                     it.w_px >= ARM_VIS_ACQUIRE_MIN_PX && it.h_px >= ARM_VIS_ACQUIRE_MIN_PX) {
                best = i; best_dist = 0.0f; lock_ready = true;
            }
        } else {
            const bool full = edge_sides(it) == 0 && align_shape_ok(it.w_px, it.h_px) &&
                              it.w_px >= ARM_VIS_ACQUIRE_MIN_PX && it.h_px >= ARM_VIS_ACQUIRE_MIN_PX;
            const uint32_t area = (uint32_t)it.w_px * it.h_px;
            if ((full && !full_found) || (full == full_found && (best < 0 || area > area_max))) {
                best = i; area_max = area; full_found = full; lock_ready = full;
            }
        }
    }
    if (dropped && (uint32_t)(millis() - s.drop_log_ms) > ALIGN_DROP_LOG_MS) {
        s.drop_log_ms = millis();
        LOG.printf("[AV] 低位剔除小环 %u 个（本帧最大 %ux%u，阈值 %dpx）\n",
                      (unsigned)dropped, maxw, maxh, (int)ARM_VIS_DROP_SMALL_PX);
    }
    if (best < 0) return false;
    // ACQUIRE 只等"可锁定候选出现"这个事件；ARM_VIS_ACQUIRE_FULL_MS 仅作兜底上限。
    // 可锁定条件（完整框 / 交接模式的单候选贴边兜底）与原来一字不变——原来交接分支
    // 从不置 full_found，导致该门在链式三环恒等满 500ms（与"先等完整可信目标"的意图相反）。
    if(s.state==ALIGN_ACQUIRE && !s.have_target && !lock_ready && millis()-s.t_state<ARM_VIS_ACQUIRE_FULL_MS) return false;
    const arm_cam_item_t &t = items[best];
    if (edge_sides(t) == 0 && !align_shape_ok(t.w_px, t.h_px)) {
        // 非截断的异常大框不能改写可信跟踪锚；否则原目标恢复后被尺寸门拒绝。
        return false; // 丢失窗口统一停轴/限时，不逐帧打印
    }
    s.have_target = true; s.cu = t.cu_px; s.cv = t.cv_px;
    s.u = (float)t.cu_px - ARM_VIS_CX_PX; s.v = (float)t.cv_px - ARM_VIS_CY_PX;
    s.w_px = t.w_px; s.h_px = t.h_px; s.ring_no = t.ring_no;
    s.edge_sides = edge_sides(t);
    s.target_edge = s.edge_sides != 0; // 近边预警位不能单独否定完整精准框
    return true;
}
// 粗段的水平带：下降前按预期大框预留左右余量；参考点偏左，不能照搬对称 40px 窗口。
float align_coarse_u_band_px(void) {
    const float half = fmaxf((float)s.w_px, ARM_VIS_TARGET_W_PX) * 0.5f;
    return fmaxf(ALIGN_COARSE_U_BAND_MIN_PX, fminf(ARM_VIS_COARSE_PX,
        fminf(ARM_VIS_CX_PX - half - ARM_VIS_EDGE_MARGIN_PX,
              ARM_VIS_IMAGE_W_PX - ARM_VIS_CX_PX - half - ARM_VIS_EDGE_MARGIN_PX)));
}
// 单环是验收条件，但"一帧多环"常常是边缘伪框的瞬时闪烁。按形状异常同一套纪律处理：
// 先停轴、不计验收、等下一帧；只有持续 ARM_VIS_MULTI_HOLD_MS 才退回下降/失败。
bool align_multi_persist(uint32_t now) {
    if (align_single_large()) { s.bad_rings_ms = 0; return false; }
    if (s.bad_rings_ms == 0) s.bad_rings_ms = now;
    return (now - s.bad_rings_ms) > ARM_VIS_MULTI_HOLD_MS;
}
bool align_coarse_needed(void) {
    // 粗段只负责"大致居中"：转臂死区约 0.3°≈2..3px，在粗段用 0.2° 级步长追 ±2px
    // 是追不到的。精确对齐交给精修段（那里才有量到 1px 的手段）。
    const float band = fmaxf(align_coarse_u_band_px(), ARM_VIS_COARSE_EXIT_PX);
    return s.target_edge || fabsf(s.u) > band || fabsf(s.v) > ARM_VIS_COARSE_V_PX;
}
bool align_single_large(void) {
    const float min_side = ARM_VIS_TARGET_W_PX * ARM_VIS_BOX_MIN_FRAC;
    // ⚠ 这里**不判半径带**：半径属于验收判据，不属于行进/入口准入。
    // 判在这里会让"看到的不是想要的环"变成"不许动"，而对中本身要靠移动才能收敛到
    // 目标环（成功轮次在环2 半径与环3 半径之间来回穿越）。半径是否对只在
    // 到点复核的最终验收判一次。
    return s.n_rings == 1 && !s.target_edge && align_shape_ok(s.w_px, s.h_px) &&
           (s.scale_ready || s.w_px >= ARM_VIS_TARGET_W_PX - ARM_VIS_RANGE_TOL_PX) &&
           s.w_px >= min_side && s.h_px >= min_side &&
           s.w_px <= ARM_VIS_BOX_MAX_PX && s.h_px <= ARM_VIS_BOX_MAX_PX;
}
bool align_centered(void) {
    // 横向必须收进停准带（量化≈3.7px 已够）；纵向允许更宽 —— 伸缩残余由位姿反算补掉。
    return fabsf(s.u) <= ARM_VIS_DZ_PX && fabsf(s.v) <= ARM_VIS_DZ_V_PX;
}
// 纵向连续速度：残差按增益折算速度并限幅；进带即给 0。
// 退出连续速度模式由上层显式 release（速度模式没有自动停车）。
bool align_drive_extend(float band_px, float gain) {
    const float vd = fabsf(s.v) <= band_px ? 0.0f :
        clampf(s.v * gain, -ARM_VIS_V_D_MAX, ARM_VIS_V_D_MAX);
    // ⚠ 这里**不许**按"期望半径带"夹带：成功轮次的 align 本来就在环3 半径(d≈44)
    // 与环2 半径(d≈99)之间来回穿越，而夹带恰好禁止这段穿越（d 与 R 反相），
    // 会把 d 冻在带边界、每拍给 0 速度。半径带只能做**结果验收**。
    return align_velocity(ARM_AXIS_EXTEND, vd);
}
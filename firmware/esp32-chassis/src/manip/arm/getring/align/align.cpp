// ── align 实现：预测到位 → 取一帧 → 超差就修正，直到进带 ────────────────
// 控制律刻意做成最简版（迁移骨架）：
//   水平：Δψ = −u_px / k_ψ(w)   （对 u>0 是减 ψ，符号来自实机实测方向）
//   纵向：Δd = +v_px / 2.7      （低位实测区间 2.5~2.9 px/mm）
//   升降：不参与修正（保持预测值）
// 精度带沿用用户口径 ±2px，框宽高下限 198px（＝目标尺度 220×0.90）。
//
// ⚠ 与旧 arm_vis 的差距（如实标注，不要误以为已经等价）：
//   · 没有机械沉降窗、没有多帧独立样本、没有单环排他与完整框判据；
//   · 没有回差/空程补偿；
//   · 到位后只取一帧，帧不新鲜就等下一拍。
//   因此它目前只适合做骨架与联调，**不能**直接替代已实机验证的旧对中。
//   待补：多帧窗口、单环判据、回差在线估计（可参考旧 arm_vis_fine.cpp）。

#include "manip/arm/getring/align/align.h"

#include <Arduino.h>
#include <math.h>
#include <string.h>

#include "manip/arm/ctrl/ctrl.h"
#include "link/arm_cam.h"
#include "chassis_config.h"

static arm_next_align_status_t s;
static arm_ring_pose_result_t r;
static bool have;    // 是否有待交付的结果（take 后清）

bool arm_next_align_init(void) {
    memset(&s, 0, sizeof(s));
    s.state = ALIGN_IDLE;
    have = false;
    return true;
}

void arm_next_align_tick(void) {
    // ① 等机械到位；到位后转入取帧。
    if (s.state == ALIGN_APPROACH) {
        if (arm_next_ctrl_pose_busy()) return;
        s.state = ALIGN_OBSERVE;
    }
    if (s.state != ALIGN_OBSERVE && s.state != ALIGN_CORRECT) return;

    // ② 只消费新鲜帧：过期帧对应的是旧位姿，用它决策等于按历史画面动机构。
    arm_cam_item_t it[ARM_CAM_MAX_ITEMS];
    uint8_t  n = 0;
    uint32_t age = 0, id = 0;
    if (!arm_cam_pop(it, &n, &age, &id) || age > ARM_CAM_FRAME_TTL_MS) return;

    for (uint8_t i = 0; i < n; i++) {
        // 只认"有效且不是物料球"的项；同一帧内出现多个候选时按顺序取第一个。
        if (!(it[i].flags & ARM_CAM_IF_VALID) || it[i].flags & ARM_CAM_IF_IS_BALL) continue;

        s.residual_u_px = it[i].cu_px - ARM_VIS_CX_PX;
        s.residual_v_px = it[i].cv_px - ARM_VIS_CY_PX;
        s.width_px  = it[i].w_px;
        s.height_px = it[i].h_px;
        s.ring_count = 1;   // 迁移骨架：未做单环排他，固定按 1 记

        // ③ 进带即交付：中心 ±2px（用户 2026-10-10 定案）且框达到测量尺度。
        if (fabsf(s.residual_u_px) <= 2.0f &&
            fabsf(s.residual_v_px) <= 2.0f &&
            it[i].w_px >= 198 && it[i].h_px >= 198) {
            s.final_pose = s.predicted_pose;
            // ⚠ 迁移骨架：track_id / ring_no 暂不填充（保持零值），
            //    result 的这两项在接通 getring 逐个对齐时一并补上。
            r.pose = s.final_pose;
            r.pose_valid = true;
            r.verified   = true;
            r.residual_u_px   = s.residual_u_px;
            r.residual_v_px   = s.residual_v_px;
            r.final_width_px  = it[i].w_px;
            r.final_height_px = it[i].h_px;
            r.final_ring_count = 1;
            r.source_frame_id = id;
            r.elapsed_ms = millis();
            have = true;
            s.state = ALIGN_DONE;
            return;
        }

        // ④ 超差：按残差修正一维再回 APPROACH（一次只改一个自由度，改完重测）。
        s.state = ALIGN_CORRECT;
        arm_pose_t p = s.predicted_pose;
        // u>0 ⇒ 目标在画面右侧 ⇒ 减小转臂命令角把视野往右移。
        // k 由框尺度与模型增益给出；取 max(w,h)，理由同 scan（被裁切的那一维不是直径）。
        // ⚠ 已知隐患（迁移期未改，保持与已提交实机版本一致）：框尺度为 0 时 k=0 会
        //    除零，结果发散后由 safe 的量程校验挡下（拒绝而非放行）。待补"检出框有效
        //    才修正"的前置判据时一并修。
        p.rotate_cmd_deg -= s.residual_u_px /
            (ARM_VIS_K_PSI * ((it[i].w_px > it[i].h_px ? it[i].w_px : it[i].h_px) / (float)ARM_VIS_CAL_W_PX));
        p.retract_mm += s.residual_v_px / 2.7f;

        s.predicted_pose = p;
        // ⚠ 迁移骨架：这里不检查下发结果（被拒时不置 FAILED），与已提交版本一致；
        //    补失败处理属于行为变更，应单独验证后再改。
        arm_next_ctrl_pose_start(&p);
        s.state = ALIGN_APPROACH;
        return;
    }
}

bool arm_next_align_start(const arm_next_align_request_t *q) {
    if (!q || arm_next_align_busy()) return false;

    memset(&s, 0, sizeof(s));
    have = false;

    // 预测位姿起点 = 扫描观测时的机构位姿 + 该环的粗略方位角：
    // 扫描是在某个 lower/retract 上看见它的，就地从该构型起对齐，
    // 否则环可能直接不在视野里（旧实现踩过：只带角不带半径 ⇒ ACQUIRE 空转）。
    s.predicted_pose.lower_mm       = q->hint.observe_lower_mm;
    s.predicted_pose.retract_mm     = q->hint.observe_retract_mm;
    s.predicted_pose.rotate_cmd_deg = q->hint.bearing_deg;
    s.state = ALIGN_APPROACH;
    s.elapsed_ms = millis();
    return arm_next_ctrl_pose_start(&s.predicted_pose);
}

void arm_next_align_abort(void) {
    arm_next_ctrl_stop();
    s.state = ALIGN_FAILED;
}

bool arm_next_align_busy(void) {
    return s.state == ALIGN_APPROACH || s.state == ALIGN_OBSERVE || s.state == ALIGN_CORRECT;
}

bool arm_next_align_get_status(arm_next_align_status_t *out) {
    if (out) *out = s;
    return true;
}

bool arm_next_align_result_available(void) {
    return have;
}

// 取走结果：成功取走后清标志，避免同一结果被重复交付给抓取流程。
bool arm_next_align_take_result(arm_ring_pose_result_t *out) {
    if (!have) return false;
    if (out) *out = r;
    have = false;
    return true;
}

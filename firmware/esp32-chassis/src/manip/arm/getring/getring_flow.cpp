// ── getring 流程推进：环2 → 环3 → 环1 递推 ───────────────────────────────
// 职责：把"入口位姿 → scan（去位姿 + 一次开环粗定位）→ align 精对齐 → 入表"这段
//       状态机跑完；环2 完成接环3，环3 完成递推环1 并结束。
// 为什么入口位姿由调用方/累计平均给：这是"位姿复用"的唯一合法形态——复用只决定
//       粗修起点，精度永远由 align 的最终视觉确认给（不拿历史位姿当结果）。
// 单位：mm / 度 / px / ms；运动只下发 mm 与度，像素只在"交给 align"时透传观测。
// 依赖：getring_internal.h、scan.h、align.h、link/arm_cam.h。
// 禁止：不做像素→位姿换算；不做安全判定；不设累计时间/次数放弃判据。

#include <Arduino.h>
#include "link/usb_tx.h"
#include <math.h>
#include <string.h>
#include "chassis_config.h"
#include "manip/arm/ctrl/ctrl.h"
#include "manip/arm/getring/getring_internal.h"

static const float GR_DEG2RAD = 0.017453292519943295f;
static const float GR_RAD2DEG = 57.29577951308232f;
// 伸缩外端余量（mm）：伸缩读数 0 = 伸长端机械限位，顶死会持续堵转。
// 入口种子只做"把目标拉进视野"，留 10mm 余量（依据 docs/实测/2026-10-22-臂测量锁死修复与验收.md）。
static const float GR_EXT_OUT_MARGIN_MM = 10.0f;

// ── 入口位姿的来源（按优先级）────────────────────────────────────────────
// ① 调用方显式给（到站事务给 0x16 观测构型）② 累计平均 ③ 默认扫描入口
static void entry_default(scan_config_t *cfg) {
    memset(cfg, 0, sizeof(*cfg));
    cfg->rotate_start_deg = ARM_SCAN_ENTRY_PSI_DEG;
    cfg->lower_mm   = (float)ARM_SCAN_ENTRY_LIFT_COUNTS / ARM_LIFT_COUNTS_PER_MM;
    cfg->retract_mm = (float)ARM_SCAN_ENTRY_RETRACT_COUNTS / ARM_EXTEND_COUNTS_PER_MM;
}

static bool entry_from_average(uint8_t ring_no, scan_config_t *cfg) {
    float psi = 0.0f, d = 0.0f;
    if (!getring_entry_pose(ring_no, &psi, &d)) return false;
    memset(cfg, 0, sizeof(*cfg));
    cfg->rotate_start_deg = psi;
    cfg->retract_mm = d;
    // 入口高度：环在同一个工作平面上，平均样本来自精定位交付（工作深度）
    cfg->lower_mm = (float)ARM_LIFT_GROUND_CONTACT_COUNTS / ARM_LIFT_COUNTS_PER_MM;
    return true;
}

// 由环2 实测位姿推环3 的入口：三环共线等距 ⇒ 环3 = 环2 − 环心距·单位方向。
// 单位方向用"环线参考角"（车按站点摆正时环3→环1 的臂系方位，站点标定常量）；
// 没有参考角时退化为"沿环2 自身方位推"——它只当种子，偏差由 scan 粗定位与 align 吸收。
static bool entry_ring3_from_ring2(scan_config_t *cfg) {
    getring_ring_t r2;
    if (!getring_ring_by_no(2u, &r2)) return false;
    const float R2 = ring_radius_mm(r2.pose.retract_mm);
    if (!(R2 > 0.0f)) return false;
    const float psi2 = r2.pose.rotate_cmd_deg;
    const float dir = isfinite(s_gr_st_req.line_ref_psi_deg) ? s_gr_st_req.line_ref_psi_deg : psi2;
    const float p2x = R2 * cosf(psi2 * GR_DEG2RAD), p2y = R2 * sinf(psi2 * GR_DEG2RAD);
    const float ux = cosf(dir * GR_DEG2RAD), uy = sinf(dir * GR_DEG2RAD);
    const float p3x = p2x - ARM_RING_PITCH_MM * ux;
    const float p3y = p2y - ARM_RING_PITCH_MM * uy;
    const float R3 = sqrtf(p3x * p3x + p3y * p3y);
    if (!(R3 > 0.0f)) return false;
    float d3 = ring_d_of_radius_mm(R3);
    if (!isfinite(d3)) return false;
    if (d3 < GR_EXT_OUT_MARGIN_MM) d3 = GR_EXT_OUT_MARGIN_MM;
    memset(cfg, 0, sizeof(*cfg));
    cfg->rotate_start_deg = getring_norm_psi_deg(atan2f(p3y, p3x) * GR_RAD2DEG);
    cfg->retract_mm = d3;
    cfg->lower_mm = (float)ARM_LIFT_GROUND_CONTACT_COUNTS / ARM_LIFT_COUNTS_PER_MM;
    LOG.printf("[GR] 环3 入口（环2 + 环心距 %.0f + 参考线角 %.2f°）：ψ=%.2f° d=%.2fmm t=%lums\n",
               (double)ARM_RING_PITCH_MM, (double)dir,
               (double)cfg->rotate_start_deg, (double)cfg->retract_mm,
               (unsigned long)millis());
    return true;
}

// ── 起某一环的发现流程 ───────────────────────────────────────────────────
// 待启动的环号（0=没有）：上一环对中收尾时轴还没停稳 ⇒ 排队，下一拍再起，
// 让 tick 的启动分支与"扫描状态机"彻底分开（否则会把上一轮的 SCAN_DONE 当本轮结果）。
static uint8_t s_start_pending = 0;

void getring_flow_start_ring(uint8_t ring_no) {
    if (!getring_axes_ready()) { getring_fail(3u); return; }
    if (!getring_axes_idle()) {                // 轴在收尾：排队，下一拍再起（不是失败）
        s_start_pending = ring_no;
        s_gr.state = GETRING_SCANNING;
        return;
    }
    s_start_pending = 0;

    // 环2 特例：0x16 刚把环2 驱到参考像素、臂就停在观测构型上 ⇒ **就地起对中**，
    // 不做粗定位位移（scan 的开环增益与视觉模型不是同一份口径，多走一步只会把
    // 残余推大）。只有调试路径（调用方没给观测构型）才走"入口位姿 + 粗定位"。
    if (ring_no == 2u && s_gr_st_req.have_ring2_entry) {
        align_request_t ar;
        memset(&ar, 0, sizeof(ar));
        ar.rotate_cmd_deg = s_gr_st_req.ring2_entry.rotate_start_deg;
        ar.retract_mm = 0.0f;   // 保持当前半径（0x16 观测构型）
        ar.track_id = 0;
        if (!align_start(&ar)) {
            LOG.println("[GR!] 环2 就地精定位启动被拒（构型/器件准入）");
            getring_fail(3u);
            return;
        }
        s_gr_st_ring = ring_no;
        s_gr_aligning = true;
        s_gr.state = GETRING_ALIGNING;
        LOG.printf("[GR] 环2 就地精定位（0x16 观测构型 ψ=%.1f°） t=%lums\n",
                   (double)ar.rotate_cmd_deg, (unsigned long)millis());
        return;
    }

    scan_config_t cfg;
    bool have = false;
    if (ring_no == 2u) {
        if (entry_from_average(2u, &cfg)) { have = true; }
        else { entry_default(&cfg); have = true; }
    } else {
        if (s_gr_st_req.have_ring3_entry) { cfg = s_gr_st_req.ring3_entry; have = true; }
        else if (entry_from_average(3u, &cfg)) { have = true; }
        else have = entry_ring3_from_ring2(&cfg);
    }
    if (!have) {
        LOG.println("[GR!] 环入口位姿不可用（缺环2 实测且无参考线角）");
        getring_fail(3u);
        return;
    }
    // 选框倾向由本轮目标环决定：环3 = 环列外端（取半径最大），环2 = 内侧邻环（取最小）。
    cfg.select_outer = (ring_no == 3u) ? 1u : 0u;
    s_gr_st_ring = ring_no;
    s_gr_aligning = false;
    if (!scan_begin(&cfg)) {
        LOG.printf("[GR!] 扫描启动被拒（窗口/构型/器件准入）环%u ψ=%.1f° d=%.1fmm\n",
                   (unsigned)ring_no, (double)cfg.rotate_start_deg, (double)cfg.retract_mm);
        getring_fail(3u);
        return;
    }
    s_gr.state = GETRING_SCANNING;
    LOG.printf("[GR] 环%u 发现：入口 ψ=%.1f° d=%.1fmm z=%.1fmm\n",
               (unsigned)ring_no, (double)cfg.rotate_start_deg, (double)cfg.retract_mm,
               (double)cfg.lower_mm);
}

// ── scan 完成 → 交给 align（保半径就地起对中）────────────────────────────
void getring_flow_scan_done(void) {
    scan_status_t st = {};
    scan_get_status(&st);
    align_request_t ar;
    memset(&ar, 0, sizeof(ar));
    ar.rotate_cmd_deg = st.psi_cmd;   // 粗定位后的当前命令角
    ar.retract_mm = 0.0f;             // <=0：保持当前半径（scan 已在该环可见的半径上）
    ar.track_id = 0;
    if (!align_start(&ar)) {
        LOG.println("[GR!] 精对齐启动被拒（构型/器件准入）");
        getring_fail(3u);
        return;
    }
    s_gr_aligning = true;
    s_gr.state = GETRING_ALIGNING;
    LOG.printf("[GR] 环%u 粗定位完成 → 对中（ψ=%.1f°）\n",
               (unsigned)s_gr_st_ring, (double)st.psi_cmd);
}

// ── align 推进/收结果 ────────────────────────────────────────────────────
void getring_flow_align_step(void) {
    if (align_busy()) return;

    if (!align_result_available()) {
        const align_status_t *as = align_get_status();
        if (as->reason == ALIGN_R_OFFLINE || as->reason == ALIGN_R_MOVE_FAIL ||
            as->reason == ALIGN_R_ABORTED) {
            LOG.printf("[GR!] 环%u 精对齐真实故障（state=%u reason=%u）\n",
                       (unsigned)s_gr_st_ring, (unsigned)as->state, (unsigned)as->reason);
            getring_fail(as->reason == ALIGN_R_ABORTED ? 2u : 3u);
            return;
        }
        // 观测类失败（没框/多环/未通过最终确认）：丢弃观测、重新发现同一环。
        // 这不是"重试配额"：推进判据始终是观测本身；放弃由操作员 0x02 决定。
        LOG.printf("[GR] 环%u 观测未成（state=%u reason=%u）⇒ 丢弃观测重新发现\n",
                   (unsigned)s_gr_st_ring, (unsigned)as->state, (unsigned)as->reason);
        s_gr_aligning = false;
        getring_flow_start_ring(s_gr_st_ring);
        return;
    }

    arm_ring_pose_result_t res;
    memset(&res, 0, sizeof(res));
    if (!align_take_result(&res) || !res.pose_valid || !res.verified) {
        LOG.println("[GR] 精对齐结果未通过最终确认 ⇒ 丢弃观测重新发现");
        s_gr_aligning = false;
        getring_flow_start_ring(s_gr_st_ring);
        return;
    }
    if (res.ring_no != 0u && res.ring_no != s_gr_st_ring) {
        LOG.printf("[GR!] 视觉环号=%u 与本轮目标环%u 不一致（按流程环号入表；"
                   "反复出现需核对视野/环号识别）\n",
                   (unsigned)res.ring_no, (unsigned)s_gr_st_ring);
    }
    if (!getring_ring_table_add(s_gr_st_ring, &res.pose, true)) {
        getring_fail(3u);
        return;
    }
    getring_entry_note(s_gr_st_ring, res.pose.rotate_cmd_deg, res.pose.retract_mm);
    LOG.printf("[GR] 环%u 精确位姿 ψ=%.2f° d=%.2fmm z=%.2fmm（%u/3） t=%lums\n",
               (unsigned)s_gr_st_ring, (double)res.pose.rotate_cmd_deg,
               (double)res.pose.retract_mm, (double)res.pose.lower_mm,
               (unsigned)s_gr_ring_n, (unsigned long)millis());

    if (s_gr_st_ring == 2u) {
        s_gr_ring2_res = res;
        s_gr_aligning = false;
        getring_flow_start_ring(3u);
        if (s_gr.state == GETRING_FAILED) s_gr_active = false;
        return;
    }
    s_gr_ring3_res = res;
    if (!getring_ring1_derive()) { getring_fail(3u); return; }
    s_gr.state = GETRING_DONE;
    s_gr_active = false;
    s_gr.poses_verified = s_gr_ring_n;
    LOG.println("[GR] 本站三环位姿完成：环2/环3 实测 + 环1 递推（3/3）");
}

// ── 状态机推进 ───────────────────────────────────────────────────────────
void getring_tick(void) {
    if (!s_gr_active) return;
    getring_update_elapsed();

    // 排队中的下一环：等上一环收尾（轴停稳）再起，与扫描状态机分开判。
    if (s_start_pending != 0u) {
        if (!getring_axes_idle()) return;
        const uint8_t ring = s_start_pending;
        s_start_pending = 0;
        getring_flow_start_ring(ring);
        return;
    }

    if (s_gr.state == GETRING_SCANNING) {
        if (scan_busy()) return;
        scan_status_t st = {};
        scan_get_status(&st);
        if (st.state == SCAN_FAIL) {
            LOG.printf("[GR!] 环%u 扫描失败 reason=%u\n",
                       (unsigned)s_gr_st_ring, (unsigned)st.reason);
            getring_fail(st.reason == SCAN_R_ABORTED ? 2u : 3u);
            return;
        }
        if (st.state != SCAN_DONE) return;
        getring_flow_scan_done();
        return;
    }
    if (s_gr.state == GETRING_ALIGNING) { getring_flow_align_step(); return; }
}

// ── 公共小工具 ───────────────────────────────────────────────────────────
void getring_fail(uint8_t reason) {
    s_start_pending = 0;
    s_gr.state = GETRING_FAILED;
    s_gr.reason = reason;
    s_gr_active = false;
    s_gr_aligning = false;
}

bool getring_axes_ready(void) { return ctrl_is_present() && ctrl_is_calibrated(); }
bool getring_axes_idle(void)  { return !ctrl_is_busy() && !ctrl_rotate_busy(); }

void getring_update_elapsed(void) {
    if (s_gr_active) s_gr.elapsed_ms = millis() - s_gr_t0;
    s_gr.poses_verified = s_gr_ring_n;
}

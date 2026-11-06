// ── getring 流程推进：环2 → 环3 → 环1（三环全实测）──────────────────────
// 职责：把"入口位姿 → scan（去位姿 + 一次开环粗定位）→ align 精对齐 → 入表"这段
//       状态机跑完；环2 完成接环3，环3 完成接环1（入口 = 环2/环3 实测的递推点）。
//       三环都取视觉实测值；环1 实测未成时退回递推值并如实标注 verified=false。
// 为什么入口位姿只当种子：复用只决定粗修起点，精度永远由 align 的最终视觉确认给
//       （不拿历史位姿/递推值当结果）。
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
// 伸缩外端余量 GR_EXT_OUT_MARGIN_MM 的唯一口径在 ring_geom.h（环3 与环1 的入口共用）。

// ── 环3 唯一的入口来源：环2 实测 + 环心距 + 环线参考角 ────────────────────
// 由环2 实测位姿推环3 的入口：三环共线等距 ⇒ 环3 = 环2 − 环心距·单位方向。
// 单位方向用"环线参考角"（车按站点摆正时环3→环1 的臂系方位，站点标定常量）；
// 没有参考角时退化为"沿环2 自身方位推"——它只当种子，偏差由 scan 粗定位与 align 吸收。
// 环2 没实测到就没有环3 入口：不存在示教位姿/累计平均兜底。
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
    cfg->lower_mm = ARM_ALIGN_OBS_LOWER_MM;   // 扫描入口 = 三环观测高度（与 align 预置同高，不再抽动）
    LOG.printf("[GR] 环3 入口（环2 + 环心距 %.0f + 参考线角 %.2f°）：ψ=%.2f° d=%.2fmm t=%lums\n",
               (double)ARM_RING_PITCH_MM, (double)dir,
               (double)cfg->rotate_start_deg, (double)cfg->retract_mm,
               (unsigned long)millis());
    return true;
}

// ── 环1 唯一的入口来源：环2/环3 实测的递推点 ─────────────────────────────
// 三环严格共线等距 ⇒ 环1 = 环2 沿"环3→环2"方向再推一个环心距。递推只当**入口种子**，
// 结果由 align 的最终视觉确认给（环1 现在也实测，不再是"只递推不测"）。
// 没有环2/环3 实测就没有环1 入口：不存在示教位姿/累计平均兜底。
static bool entry_ring1_from_rings23(scan_config_t *cfg) {
    if (!s_gr_ring2_res.pose_valid || !s_gr_ring3_res.pose_valid) {
        LOG.println("[GR!] 环1 入口：缺环2/环3 实测结果");
        return false;
    }
    if (!getring_predict_ring1_from(s_gr_ring3_res, s_gr_ring2_res)) return false;
    memset(cfg, 0, sizeof(*cfg));
    cfg->rotate_start_deg = s_gr_pred_psi_deg;
    float d1 = s_gr_pred_d_mm;
    if (d1 < GR_EXT_OUT_MARGIN_MM) d1 = GR_EXT_OUT_MARGIN_MM;
    cfg->retract_mm = d1;
    cfg->lower_mm = s_gr_pred_z_mm;
    // 选框倾向：环1 与环3 同属"大半径端"（实测 R≈250mm），环2 在内侧（R≈205mm）⇒ 取观测半径最大。
    cfg->select_outer = 1u;
    LOG.printf("[GR] 环1 入口（递推 ψ=%.2f° d=%.2fmm）：scan 粗定位后对中 t=%lums\n",
               (double)cfg->rotate_start_deg, (double)cfg->retract_mm,
               (unsigned long)millis());
    return true;
}

// ── "认对环"不变量：新测到的点必须离已实测的环足够远 ─────────────────────
// 三环物理间距 = 150mm（硬约束）⇒ 任何"离已实测环不到半间距（75mm）"的结果都是锁到了
// 同一个环/相邻环，不是本轮目标（实测：环1 那一步曾锁到环2，Δψ −36.7°、Δd +53mm）。
// 判据只用物理间距，不用环号识别（视觉环号会误读，见 align 的核对只是打印）。
static bool ring_pose_xy_of(const arm_pose_t &p, float *x_mm, float *y_mm) {
    const float R = ring_radius_mm(p.retract_mm);
    if (!(R > 0.0f) || !isfinite(p.rotate_cmd_deg)) return false;
    const float a = p.rotate_cmd_deg * GR_DEG2RAD;
    *x_mm = R * cosf(a);
    *y_mm = R * sinf(a);
    return true;
}

static bool ring_distinct_from_measured(const arm_ring_pose_result_t &res) {
    float nx = 0.0f, ny = 0.0f;
    if (!ring_pose_xy_of(res.pose, &nx, &ny)) return true;   // 口径异常留给后续判定
    for (uint8_t no = 1u; no <= 3u; ++no) {
        if (no == s_gr_st_ring) continue;
        getring_ring_t r;
        if (!getring_ring_by_no(no, &r) || !r.verified) continue;
        float px = 0.0f, py = 0.0f;
        if (!ring_pose_xy_of(r.pose, &px, &py)) continue;
        if (hypotf(nx - px, ny - py) < ARM_RING_PITCH_MM * 0.5f) return false;
    }
    return true;
}

// ── 环1 实测未成 ⇒ 退回递推值 ─────────────────────────────────────────────
// 环1 实测是**增强项**：入口本身就来自递推，测不到不改变事务结果，退回递推并如实标注
// verified=false（大声打印）。环2/环3 是必需量，仍按原语义（观测类失败原地重发现）处理。
// 这不是"重试配额"：只做一次退回，不循环、不按次数/时长判失败。
static void ring1_fallback(const char *why) {
    LOG.printf("[GR!] 环1 实测未成（%s）⇒ 退回递推值（verified=false） t=%lums\n",
               why, (unsigned long)millis());
    if (!getring_ring1_derive()) { getring_fail(3u); return; }
    (void)getring_rings_refine();
    s_gr.state = GETRING_DONE;
    s_gr_active = false;
    s_gr_aligning = false;
    s_gr.poses_verified = s_gr_ring_n;
    LOG.println("[GR] 本站三环位姿完成：环2/环3 实测 + 环1 递推（3/3，环1 未实测）");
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

    // 环2：入口 = **0x16 观测构型**（常量 ALIGN_OBS_*），就地起对中、不做粗定位位移。
    // 0x16 只动底盘不动臂 ⇒ 它收敛时环2 已在参考像素附近、臂也在该构型上；再摆一次
    // "入口位姿"只会把残余推大（scan 的开环增益与视觉模型不是同一份口径）。
    if (ring_no == 2u) {
        align_request_t ar;
        memset(&ar, 0, sizeof(ar));
        ar.rotate_cmd_deg = ALIGN_OBS_PSI_DEG;
        ar.retract_mm = 0.0f;   // 保持当前读数（= 0x16 观测构型的伸缩读数）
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

    // 环1：入口 = 环2/环3 实测的递推点（三环共线等距）→ scan 粗定位 → align 实测。
    if (ring_no == 1u) {
        scan_config_t cfg1;
        if (!entry_ring1_from_rings23(&cfg1)) {
            ring1_fallback("入口不可用");
            return;
        }
        s_gr_st_ring = ring_no;
        s_gr_aligning = false;
        if (!scan_begin(&cfg1)) {
            ring1_fallback("扫描启动被拒");
            return;
        }
        s_gr.state = GETRING_SCANNING;
        LOG.printf("[GR] 环1 发现：入口 ψ=%.1f° d=%.1fmm z=%.1fmm\n",
                   (double)cfg1.rotate_start_deg, (double)cfg1.retract_mm,
                   (double)cfg1.lower_mm);
        return;
    }

    // 环3：入口只由环2 实测推；没有环2 就没有环3 入口。
    scan_config_t cfg;
    if (!entry_ring3_from_ring2(&cfg)) {
        LOG.println("[GR!] 环3 入口不可用（环2 未入表）");
        getring_fail(3u);
        return;
    }
    // 选框倾向：环3 = 环列外端（取观测半径最大的可信框）。
    cfg.select_outer = 1u;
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
        // 环1 例外：它是增强项（入口来自递推），测不到就退回递推值，不原地打转。
        // 「某位置无稳定环检出」：这一**槽位**本轮连续新帧零候选 ⇒ 这就是用户要求识别的那种情况，
        // 不再原地重扫，把"哪个槽位没有检出"交给底盘：环1 位/环3 位缺 ⇒ 朝那一端平移 150mm 重来；
        // 环2 位缺 ⇒ 没有可判的方向，如实失败。视觉环号不参与。
        if (as->reason == ALIGN_R_NO_RING) {
            LOG.printf("[GR!] 环%u 位无稳定环检出（连续新帧零候选）⇒ 判该位置无环（诊断交底盘）\n",
                       (unsigned)s_gr_st_ring);
            s_gr.diag_kind = GETRING_DIAG_NO_TARGET;
            s_gr.diag_step_ring = s_gr_st_ring;
            getring_fail(4u);
            return;
        }
        LOG.printf("[GR] 环%u 观测未成（state=%u reason=%u）⇒ %s\n",
                   (unsigned)s_gr_st_ring, (unsigned)as->state, (unsigned)as->reason,
                   (s_gr_st_ring == 1u) ? "退回递推值" : "丢弃观测重新发现");
        s_gr_aligning = false;
        if (s_gr_st_ring == 1u) { ring1_fallback("对中观测未成"); return; }
        getring_flow_start_ring(s_gr_st_ring);
        return;
    }

    arm_ring_pose_result_t res;
    memset(&res, 0, sizeof(res));
    if (!align_take_result(&res) || !res.pose_valid || !res.verified) {
        if (s_gr_st_ring == 1u) {
            ring1_fallback("结果未通过最终确认");
            return;
        }
        LOG.println("[GR] 精对齐结果未通过最终确认 ⇒ 丢弃观测重新发现");
        s_gr_aligning = false;
        getring_flow_start_ring(s_gr_st_ring);
        return;
    }
    if (res.ring_no != 0u && res.ring_no != s_gr_st_ring) {
        // 视觉环号**只打印、绝不当判据**：相机侧的环号是会把正确的环报成邻环的（2026-11-06 实机：
        // 环1 实测被报成环2、环2 实测被报成环3）。认对环只按物理间距/几何不变量判，环号不作闸门。
        LOG.printf("[GR!] 视觉环号=%u 与本轮目标环%u 不一致（只记录：环号不作判据；"
                   "认对环看物理间距）\n",
                   (unsigned)res.ring_no, (unsigned)s_gr_st_ring);
    }
    // 物理"认对环"不变量：新点离已实测环不足半间距 ⇒ 锁到相邻/同一个环
    if (!ring_distinct_from_measured(res)) {
        LOG.printf("[GR!] 环%u 测到的点距已实测环 < %.0fmm（锁到相邻/同一个环）⇒ %s\n",
                   (unsigned)s_gr_st_ring, (double)(ARM_RING_PITCH_MM * 0.5f),
                   (s_gr_st_ring == 1u) ? "退回递推值" : "丢弃观测重新发现");
        s_gr_aligning = false;
        if (s_gr_st_ring == 1u) { ring1_fallback("锁到相邻环"); return; }
        getring_flow_start_ring(s_gr_st_ring);
        return;
    }
    if (!getring_ring_table_add(s_gr_st_ring, &res.pose, true)) {
        getring_fail(3u);
        return;
    }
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
    if (s_gr_st_ring == 3u) {
        s_gr_ring3_res = res;
        s_gr_aligning = false;
        // 环3 完成 ⇒ 环1 实测（入口 = 环2/环3 实测递推点）
        getring_flow_start_ring(1u);
        if (s_gr.state == GETRING_FAILED) s_gr_active = false;
        return;
    }

    // 环1 实测完成：与递推入口做对照（Δψ/Δd 就是"三环全测"相对"只递推"的收益量）
    s_gr_ring1_res = res;
    if (s_gr_pred_psi_deg != 0.0f) {
        LOG.printf("[GR] 环1 实测 vs 递推：ψ %.2f→%.2f°（Δ%+.2f°） d %.2f→%.2fmm（Δ%+.2fmm）\n",
                   (double)s_gr_pred_psi_deg, (double)res.pose.rotate_cmd_deg,
                   (double)(res.pose.rotate_cmd_deg - s_gr_pred_psi_deg),
                   (double)s_gr_pred_d_mm, (double)res.pose.retract_mm,
                   (double)(res.pose.retract_mm - s_gr_pred_d_mm));
    }
    (void)getring_rings_refine();
    s_gr.state = GETRING_DONE;
    s_gr_active = false;
    s_gr_aligning = false;
    s_gr.poses_verified = s_gr_ring_n;
    LOG.println("[GR] 本站三环位姿完成：环2/环3/环1 全实测（3/3）");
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
            // 「该位置无稳定环检出」（连续新帧无可信环框）：用户要求识别的那种情况 ⇒ 置**槽位**诊断，
            // 交底盘按槽位决定朝哪一端平移（环1 位 ⇒ 环1 端；环3 位 ⇒ 环3 端；环2 位 ⇒ 如实失败）。
            if (st.reason == SCAN_R_NO_RING) {
                LOG.printf("[GR!] 环%u 位无稳定环检出（连续新帧无可信环框）⇒ 判该位置无环（诊断交底盘）\n",
                           (unsigned)s_gr_st_ring);
                s_gr.diag_kind = GETRING_DIAG_NO_TARGET;
                s_gr.diag_step_ring = s_gr_st_ring;
                getring_fail(4u);
                return;
            }
            // 环1：增强项，扫描不成退回递推值（STOP/中止仍按真实中止上报）
            if (s_gr_st_ring == 1u && st.reason != SCAN_R_ABORTED) {
                ring1_fallback("扫描失败");
                return;
            }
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

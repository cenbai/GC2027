// ── getring 环2 扫弧：环2 可能出现弧 + 逐站找环2 ────────────────────────
// 职责：由环3 精确位姿 + 环心距 + 臂可达半径带推出环2 的位置弧；沿弧逐站（先内向、
//       再外向）运动并取帧；看到环2 就地先开环居中、再交 align；环2 对中成功或
//       全部站扫完即结束。
// 单位：mm（半径/伸缩读数）、度（转臂命令角）；弧参数 t∈[0,1]（0=外端，1=内端）。
// 依赖：getring_internal.h、ctrl.h（唯一运动入口）、link/arm_cam.h（观测）。
// 禁止：不做环号校验、不按半径带否决候选（无环号帧只按观测半径带**择优**，带外就是
//       不命中、继续扫下一站）；不套安全地图（工作深度口径不同）；不设次数/超时门——
//       扫完仍无环2 时由上层决定如实失败。
#include <Arduino.h>
#include "link/usb_tx.h"
#include <math.h>
#include <string.h>
#include "chassis_config.h"
#include "link/arm_cam.h"
#include "manip/arm/ctrl/ctrl.h"
#include "manip/arm/getring/getring_internal.h"

static uint32_t s_sweep_unnum_ms;   // 无环号退回判据的日志节流（与 scan 共用同一节流窗）

static float getring_clampf_local(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

// 转臂命令角归一化到 [0,360)：atan2f 返回 (-180,180]，环列转过 180° 时会给负角，
// 而转臂量程是 0..ARM_ROT_SOFT_MAX_DEG ⇒ 负角命令会被拒。归一化后才与量程同口径。
float getring_norm_psi_deg(float deg) {
    if (!isfinite(deg)) return deg;
    while (deg < 0.0f) deg += 360.0f;
    while (deg >= 360.0f) deg -= 360.0f;
    return deg;
}

void getring_ring2_arc_from_ring3(const arm_ring_pose_result_t &r3,
                                 ring_arc_t out[2]) {
    out[0].valid = out[1].valid = false;
    const float psi3 = r3.pose.rotate_cmd_deg;
    const float R3 = ARM_VIS_R0_MM - r3.pose.retract_mm;   // 环3 距升降轴
    const float G = ARM_RING_PITCH_MM;
    // 扫弧可达的伸缩上限：机械软限位与实测可缩回极限取小（深位缩回会顶底盘）。
    const float d_soft = (float)ARM_EXTEND_MAX_PULSES / ARM_EXTEND_COUNTS_PER_MM;
    const float d_max = (ARM_RING2_SWEEP_RETRACT_MAX_MM < d_soft)
                            ? ARM_RING2_SWEEP_RETRACT_MAX_MM : d_soft;
    const float Rhi = ARM_VIS_R0_MM;          // 伸缩读数 0（伸长端）
    const float Rlo = ARM_VIS_R0_MM - d_max;  // 伸缩到扫弧可达极限
    if (!(R3 > 0.0f) || !(G > 0.0f)) return;

    // 环2 相对环3 的位移方向角 φ（相对环3 方位）满足：
    //   R² = R3² + G² + 2·R3·G·cosφ ∈ [Rlo², Rhi²]
    // ⇒ cosφ ∈ [clo, chi]
    const float den = 2.0f * R3 * G;
    float clo = (Rlo * Rlo - R3 * R3 - G * G) / den;
    float chi = (Rhi * Rhi - R3 * R3 - G * G) / den;
    if (clo > chi) { const float t = clo; clo = chi; chi = t; }
    clo = getring_clampf_local(clo, -1.0f, 1.0f);
    chi = getring_clampf_local(chi, -1.0f, 1.0f);
    if (clo > chi) return;
    const float phi_lo = acosf(chi);   // 相对角下界（rad）
    const float phi_hi = acosf(clo);   // 相对角上界（rad）

    // 环2 只出现在环3 的同一侧（环列是一条直线、环3 是端点）⇒ 只算先验侧一条弧。
    for (int side = 0; side < 2; ++side) {
        const float sgn = (side == 0) ? -1.0f : 1.0f;
        if (sgn != ARM_RING2_ARC_SIDE) continue;
        const float phis[2] = { sgn * phi_lo, sgn * phi_hi };
        float psis[2], ds[2], rs[2];
        bool ok = true;
        for (int k = 0; k < 2; ++k) {
            const float vdir = psi3 * ARM_DEG2RAD + phis[k];  // 位移方向
            const float px = R3 * cosf(psi3 * ARM_DEG2RAD) + G * cosf(vdir);
            const float py = R3 * sinf(psi3 * ARM_DEG2RAD) + G * sinf(vdir);
            const float R = sqrtf(px * px + py * py);
            psis[k] = getring_norm_psi_deg(atan2f(py, px) / ARM_DEG2RAD);
            rs[k] = R;
            ds[k] = ARM_VIS_R0_MM - R;
            if (R < Rlo - ARM_RING2_ARC_EDGE_TOL_MM || R > Rhi + ARM_RING2_ARC_EDGE_TOL_MM) ok = false;
        }
        if (!ok) continue;
        out[side].valid = true;
        out[side].sign = sgn;
        out[side].phi_lo = phi_lo; out[side].phi_hi = phi_hi;
        out[side].psi_a = psis[0]; out[side].psi_b = psis[1];
        out[side].d_a_mm = ds[0]; out[side].d_b_mm = ds[1];
        out[side].r_a_mm = rs[0]; out[side].r_b_mm = rs[1];
    }
}
// ── 环2 扫掠：沿上述弧（环2 可能出现的位置）逐站画弧、逐站取帧找环2 ────
// 臂端沿"以环3 为圆心、环心距为半径"的圆走 → 环2 必在该圆上，走一遍就能看到。
// 扫弧路径：先从弧中点出发向内端（伸缩加大、半径变小）扫，再反向扫到外端。
// 扫弧路径容量 = 弧中点 + 内段站 + 外段站（站点序列见 getring_sweep_build_path）
#define RING2_SWEEP_PATH_MAX (1 + ARM_RING2_SWEEP_INNER_STEPS + ARM_RING2_SWEEP_OUTER_STEPS)
static float   s_path_t[RING2_SWEEP_PATH_MAX];   // 弧参数 t ∈ [0,1]：0=外端(d=0)，1=内端(d_max)
static uint8_t s_path_n;
getring_sweep_t s_gr_sweep;
void getring_sweep_cam_off(void) {
    arm_cam_set_capture_mode(ARM_CAP_STANDBY);
    arm_cam_clear_queue();
}

// 弧参数 t（0=外端 d=0，1=内端 d_max）处的（ψ, 伸缩读数）
static void getring_sweep_station(const ring_arc_t &arc, float t, float *psi, float *d_mm) {
    const float deg2rad = ARM_DEG2RAD;
    const float phi = arc.phi_lo + (arc.phi_hi - arc.phi_lo) * t;       // rad（相对角）
    const float vdir = s_gr_sweep.psi3_deg * deg2rad + arc.sign * phi;     // 环2−环3 位移方向
    const float px = s_gr_sweep.R3_mm * cosf(s_gr_sweep.psi3_deg * deg2rad) +
                     ARM_RING_PITCH_MM * cosf(vdir);
    const float py = s_gr_sweep.R3_mm * sinf(s_gr_sweep.psi3_deg * deg2rad) +
                     ARM_RING_PITCH_MM * sinf(vdir);
    const float R = sqrtf(px * px + py * py);
    const float d_soft = (float)ARM_EXTEND_MAX_PULSES / ARM_EXTEND_COUNTS_PER_MM;
    const float d_max = (ARM_RING2_SWEEP_RETRACT_MAX_MM < d_soft)
                            ? ARM_RING2_SWEEP_RETRACT_MAX_MM : d_soft;
    *psi = getring_norm_psi_deg(atan2f(py, px) / deg2rad);
    *d_mm = getring_clampf_local(ARM_VIS_R0_MM - R, 0.0f, d_max);
}

static void getring_sweep_build_path(void) {
    uint8_t n = 0;
    s_path_t[n++] = 0.5f;                                  // 先到弧中点
    for (int k = 1; k <= ARM_RING2_SWEEP_INNER_STEPS; ++k)     // 中点 → 内端
        s_path_t[n++] = 0.5f + 0.5f * (float)k / (float)ARM_RING2_SWEEP_INNER_STEPS;
    for (int k = 1; k <= ARM_RING2_SWEEP_OUTER_STEPS; ++k)     // 内端 → 中点 → 外端
        s_path_t[n++] = 1.0f - (float)k / (float)ARM_RING2_SWEEP_OUTER_STEPS;
    s_path_n = n;
}
static bool getring_sweep_next_valid_arc(void) {
    while (s_gr_sweep.arc_i < 2 && !s_gr_sweep.arc[s_gr_sweep.arc_i].valid) ++s_gr_sweep.arc_i;
    return s_gr_sweep.arc_i < 2;
}

// 开始扫弧：相机切周期采集，准备逐站运动。返回 false=无可用弧（直接交付环3）。
bool getring_sweep_begin(const arm_ring_pose_result_t &res, const ring_arc_t arc[2]) {
    if (!arc[0].valid && !arc[1].valid) return false;
    s_gr_sweep.running = true;
    s_gr_sweep.ring3 = res;
    s_gr_sweep.arc[0] = arc[0];
    s_gr_sweep.arc[1] = arc[1];
    s_gr_sweep.psi3_deg = res.pose.rotate_cmd_deg;
    s_gr_sweep.R3_mm = ARM_VIS_R0_MM - res.pose.retract_mm;
    s_gr_sweep.arc_i = 0; s_gr_sweep.step = 0; s_gr_sweep.moving = false; s_gr_sweep.hits = 0;
    s_gr_sweep.aligning_ring2 = false; s_gr_sweep.ring2_aligned = false; s_gr_sweep.station_psi = 0.0f;
    getring_sweep_build_path();
    for (int i = 0; i < 2; ++i) {
        ring_arc_t &a = s_gr_sweep.arc[i];
        if (!a.valid) continue;
        float psi_o = 0.0f, d_o = 0.0f, psi_m = 0.0f, d_m = 0.0f, psi_i = 0.0f, d_i = 0.0f;
        getring_sweep_station(a, 0.0f, &psi_o, &d_o);   // 外端
        getring_sweep_station(a, 0.5f, &psi_m, &d_m);   // 中点
        getring_sweep_station(a, 1.0f, &psi_i, &d_i);   // 内端
        LOG.printf("[GR] 扫弧 弧%d：中点 ψ=%.1f°(d=%.1f) → 内端 ψ=%.1f°(d=%.1f) → 外端 ψ=%.1f°(d=%.1f)\n",
                      i, (double)psi_m, (double)d_m, (double)psi_i, (double)d_i,
                      (double)psi_o, (double)d_o);
    }
    // 保持对中结束时的深度（视觉工作高度）直接扫弧；不额外抬升降。
    arm_cam_set_capture_mode(ARM_CAP_PERIODIC);
    arm_cam_clear_queue();
    LOG.println("[GR] 扫弧开始：从中点出发先向内弧扫，再扫外弧");
    return true;
}

// 扫弧一拍：下发下一站 → 等轴停 → 取最新帧找环2 → 下一站；两条弧走完交付环3。
void getring_sweep_step(void) {
    if (!s_gr_sweep.running) return;
    if (ctrl_axis_failed(ARM_AXIS_LIFT) || ctrl_axis_failed(ARM_AXIS_EXTEND)) {
        getring_sweep_cam_off();
        getring_fail(3);
        return;
    }
    if (s_gr_sweep.moving) {
        if (!getring_axes_idle()) return;               // 本站还在动
        s_gr_sweep.moving = false;

        // 上一拍是"看到环2 后先居中"：居中已到位 ⇒ 现在起对中（用居中后的位姿作种子）。
        if (s_gr_sweep.hit_center_pending) {
            s_gr_sweep.hit_center_pending = false;
            memset(&s_gr_hint, 0, sizeof(s_gr_hint));
            s_gr_hint.bearing_deg = ctrl_rotate_command_deg();   // 居中后的实际命令角
            s_gr_hint.observe_retract_mm = 0.0f;                 // <=0：保持当前半径
            s_gr_hint_accept_r_mm = getring_expected_r_for(2u);   // 环2 带（锚在实测环3 半径上）
            s_gr_relocate_tried = false;                      // 新目标 ⇒ 重新给一次几何先验机会
            s_gr_hint_valid = true;
            if (getring_start_align(&s_gr_hint)) {
                s_gr_aligning = true;
                s_gr_sweep.aligning_ring2 = true;
                getring_sweep_cam_off();
                s_gr.state = GETRING_ALIGNING;
                LOG.printf("[GR] 环2 已居中 → 起对中（ψ=%.1f° 期望R=%.1f）\n",
                              (double)ctrl_rotate_command_deg(), (double)ARM_RING2_EXPECT_R_MM);
            } else {
                // 轴还在收尾：保留标记，下拍再试（不是失败）。
                s_gr_sweep.hit_center_pending = true;
            }
            return;
        }

        // 取最新一帧：记录本站在视场里的环号，环号 2 即环2 候选。
        arm_cam_item_t items[ARM_CAM_MAX_ITEMS];
        uint8_t n = 0, m = 0;
        uint32_t age = 0, fid = 0;
        bool have = false;
        while (arm_cam_pop(items, &n, &age, &fid)) { m = n; have = true; }
        const float cur_d = (float)ctrl_axis_counts(ARM_AXIS_EXTEND) / ARM_EXTEND_COUNTS_PER_MM;
        char rings[32];
        int rl = 0;
        bool hit2 = false;
        // 本帧有没有"带环号"的候选：有 ⇒ 只按环号判环2（与只认环号时逐字一致）；
        // 没有 ⇒ 相机端未做环号分类（正常配置），走下面的观测半径带退回判据。
        bool have_numbered = false;
        for (uint8_t i = 0; i < m; ++i) {
            if (!(items[i].flags & ARM_CAM_IF_VALID)) continue;
            if (items[i].ring_no != 0 && rl < (int)sizeof(rings) - 2)
                rings[rl++] = (char)('0' + (items[i].ring_no % 10));
            if (items[i].ring_no != 0) have_numbered = true;
            if (items[i].ring_no == 2) hit2 = true;
        }
        rings[rl] = 0;
        // ── 退回：本帧没有任何带环号的候选 ⇒ 用"可信框 + 观测半径落在环2 期望带"择优 ──
        // 期望 R2 取**本环实测环3 − 环间距**（现场推导，不用标称绝对值）；带宽复用
        // ARM_ALIGN_RADIUS_BAND_MM（与 align 最终验收同口径，不新增第二个带宽常量）。
        // 带内取面积最大者；带外就是不命中、继续扫下一站（不否决、不失败）。
        const arm_cam_item_t *unnum_box = NULL;
#if SWEEP_ACCEPT_UNNUMBERED
        if (!have_numbered) {
            const float r2_exp = ring_radius_mm(s_gr_sweep.ring3.pose.retract_mm) - ARM_RING_SPACING_MM;
            uint32_t unnum_best_area = 0;
            uint8_t unnum_n = 0;
            float sel_r = 0.0f, sel_dr = 0.0f;        // 命中候选（带内面积最大）的观测R/ΔR
            float near_r = 0.0f, near_dr = 1.0e9f;    // 带外时最近候选，供现场看 ΔR 分布
            for (uint8_t i = 0; i < m; ++i) {
                const arm_cam_item_t &it = items[i];
                if (!(it.flags & ARM_CAM_IF_VALID)) continue;
                if (it.flags & ARM_CAM_IF_IS_BALL) continue;   // 物料不是环（与 scan 候选同口径）
                if (!getring_box_trustworthy(it)) continue;    // 可信判据唯一来源：ring_geom.h
                const float dv = it.cv_px - (float)ARM_VIS_IMAGE_H_PX * 0.5f;
                const float w_sel = (float)(it.w_px > it.h_px ? it.w_px : it.h_px);
                const float r_est = ring_radius_observed_mm(cur_d, dv, w_sel);
                if (r_est <= 0.0f) continue;
                ++unnum_n;
                const float dr = fabsf(r_est - r2_exp);
                if (dr < near_dr) { near_dr = dr; near_r = r_est; }
                if (dr <= ARM_ALIGN_RADIUS_BAND_MM) {
                    const uint32_t area = (uint32_t)it.w_px * it.h_px;
                    if (unnum_box == NULL || area > unnum_best_area) {
                        unnum_box = &it; unnum_best_area = area;
                        sel_r = r_est; sel_dr = dr;
                    }
                }
            }
            // 限流日志：现场据此看退回判据的 ΔR 分布（候选数/观测R/期望R/ΔR/是否命中）。
            if (unnum_n > 0) {
                const uint32_t now = millis();
                if (now - s_sweep_unnum_ms > SCAN_LOG_THROTTLE_MS) {
                    s_sweep_unnum_ms = now;
                    const bool hit = (unnum_box != NULL);
                    LOG.printf("[GR] 扫弧 弧%u 站%u：本帧无环号候选（相机侧可能关掉了环号分类），"
                                  "按半径带择优 候选=%u 观测R=%.1f 期望R=%.1f ΔR=%.1f %s\n",
                                  (unsigned)s_gr_sweep.arc_i, (unsigned)s_gr_sweep.step,
                                  (unsigned)unnum_n, (double)(hit ? sel_r : near_r),
                                  (double)r2_exp, (double)(hit ? sel_dr : near_dr),
                                  hit ? "命中环2" : "带外");
                }
            }
            if (unnum_box) hit2 = true;
        }
#else
        (void)unnum_box;
#endif
        if (hit2) {
            if (s_gr_sweep.hits < 255) ++s_gr_sweep.hits;
            LOG.printf("[GR] 扫弧 弧%u 站%u：看到环2（d=%.1fmm）\n",
                          (unsigned)s_gr_sweep.arc_i, (unsigned)s_gr_sweep.step, (double)cur_d);
        } else {
            LOG.printf("[GR] 扫弧 弧%u 站%u：环=%s\n", (unsigned)s_gr_sweep.arc_i,
                          (unsigned)s_gr_sweep.step, have ? rings : "无帧");
        }
        (void)age; (void)fid;
        if (++s_gr_sweep.step >= s_path_n) {
            s_gr_sweep.step = 0;
            ++s_gr_sweep.arc_i;
        }
        // 扫到环2 ⇒ 就地接入对中，拿到环2 精确坐标后继续扫完剩余弧。
        if (hit2 && !s_gr_sweep.ring2_aligned && !s_gr_sweep.aligning_ring2 &&
            getring_sweep_next_valid_arc()) {
            // ⚠ 先做一次开环居中（与扫描同一组实测增益），再起对中：扫弧站看到的环2
            // 常贴在画面边缘，直接交给 align 会因"贴边"一路纵向回收到伸缩软限位才失败；
            // 居中后候选在画面中心附近，精修窗才拿得到可信的 u/v。
            const arm_cam_item_t *hit_box = NULL;
            if (have_numbered) {
                // 有环号候选：只捞 ring_no==2（与只认环号时逐字一致）。
                uint8_t best_area = 0;
                for (uint8_t i = 0; i < m; ++i) {
                    if (!(items[i].flags & ARM_CAM_IF_VALID)) continue;
                    if (items[i].ring_no != 2) continue;
                    if (items[i].w_px == 0 || items[i].h_px == 0) continue;
                    const uint32_t area = (uint32_t)items[i].w_px * items[i].h_px;
                    if (area > best_area) { best_area = area; hit_box = &items[i]; }
                }
            } else {
                hit_box = unnum_box;   // 退回路径已按"带内面积最大"选好
            }
            if (hit_box) {
                scan_center_box(hit_box);
                // 居中是一段真实运动：标成"本站还在动"，下拍等它停稳再起对中。
                s_gr_sweep.moving = true;
                s_gr_sweep.hit_center_pending = true;
                LOG.printf("[GR] 扫弧站看到环2（cu=%.0f cv=%.0f）→ 先开环居中再对中\n",
                              (double)hit_box->cu_px, (double)hit_box->cv_px);
                return;
            }
            // 拿不到框（理论上不会走到：hit2 就是从框里来的）：退回按站角起对中。
            memset(&s_gr_hint, 0, sizeof(s_gr_hint));
            s_gr_hint.bearing_deg = s_gr_sweep.station_psi;   // 当前站角作粗方位
            s_gr_hint.observe_retract_mm = 0.0f;           // <=0：保持当前半径
            s_gr_hint_accept_r_mm = getring_expected_r_for(2u);   // 同为环2 对中（只是方位来自站角）
            s_gr_relocate_tried = false;
            s_gr_hint_valid = true;
            if (getring_start_align(&s_gr_hint)) {
                s_gr_aligning = true;
                s_gr_sweep.aligning_ring2 = true;
                getring_sweep_cam_off();
                s_gr.state = GETRING_ALIGNING;
                LOG.printf("[GR] 扫弧站看到环2 → 就地起对中（ψ=%.1f°）\n",
                              (double)s_gr_sweep.station_psi);
                return;
            }
        }
        if (!getring_sweep_next_valid_arc()) {
            getring_sweep_cam_off();
            s_gr_sweep.running = false;
            getring_ring_table_add(s_gr_sweep.ring3);
            if (s_gr_chain_mode) {
                // 链式：环2 是整条链的必需一环，扫完所有站都没找到 ⇒ 如实失败。
                // 不静默结束：少一环等于少放一个物料，必须让上层知道（赛时仍要能
                // 继续跑剩下的环，但状态必须如实反映）。
                LOG.printf("[GR!] 链式：扫完全部弧仍未找到环2（命中 %u 次）⇒ 链中止\n",
                              (unsigned)s_gr_sweep.hits);
                getring_fail(3);
                return;
            }
            LOG.printf("[GR] 搜环结束：环2 命中 %u 次，环3 入表（不交付取放序列）\n",
                          (unsigned)s_gr_sweep.hits);
            s_gr.state = GETRING_DONE;
            s_gr_active = false;
        }
        return;
    }
    if (!getring_sweep_next_valid_arc()) {          // 没有弧可扫（只入环表，不交付）
        getring_sweep_cam_off();
        s_gr_sweep.running = false;
        getring_ring_table_add(s_gr_sweep.ring3);
        if (s_gr_chain_mode) {
            LOG.println("[GR!] 链式：无可扫弧，环2 无法定位 ⇒ 链中止");
            getring_fail(3);
            return;
        }
        LOG.println("[GR] 搜环结束：无可用扫弧，环3 入表（不交付取放序列）");
        s_gr.state = GETRING_DONE;
        s_gr_active = false;
        return;
    }
    const uint8_t arc_i = s_gr_sweep.arc_i;
    const float t = (s_gr_sweep.step < s_path_n) ? s_path_t[s_gr_sweep.step] : 0.0f;
    float psi = 0.0f, d_mm = 0.0f;
    getring_sweep_station(s_gr_sweep.arc[arc_i], t, &psi, &d_mm);
    LOG.printf("[GR] 扫弧-> 弧%u 站%u/%u t=%.2f ψ=%.1f° d=%.1fmm\n",
                  (unsigned)arc_i, (unsigned)s_gr_sweep.step + 1, (unsigned)s_path_n,
                  (double)t, (double)psi, (double)d_mm);
    s_gr_sweep.station_psi = psi;
    // 站点半径上限已在 getring_ring2_arc_from_ring3 里按"深位缩回会顶底盘"的实测值封顶
    // （ARM_RING2_SWEEP_RETRACT_MAX_MM），这里不再重复叠一层几何地图判定：
    // 那张地图是"降到底盘高度以下"的口径，套到工作深度上会拒掉实测可用的站点。
    // 过渡档：站点到位后立刻取帧观测，伸缩终端位姿不参与接触 ⇒ 短拍停稳即可。
    const bool ok = ctrl_retract_to_mm(d_mm, ARM_SETTLE_TRANSIT) && ctrl_rotate_to_deg(psi);
    if (!ok) {
        // 单站命令被拒：不让整条搜索中断，跳过该站继续画弧。
        LOG.println("[GR!] 扫弧站命令被拒，跳过该站");
        if (++s_gr_sweep.step >= s_path_n) { s_gr_sweep.step = 0; ++s_gr_sweep.arc_i; }
        return;
    }
    s_gr_sweep.moving = true;
}
// 环2 对中结束（成功/失败）后回到扫弧，继续画完剩余弧段。
void getring_sweep_resume_after_align(void) {
    s_gr_sweep.aligning_ring2 = false;
    s_gr_aligning = false;
    s_gr_hint_valid = false;
    arm_cam_set_capture_mode(ARM_CAP_PERIODIC);
    arm_cam_clear_queue();
    s_gr.state = GETRING_SWEEPING;
}

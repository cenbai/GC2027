// ── getring 几何先验与预测：环表 / 逐环期望半径 / 环1 预测 / 三环验收 ──────
// 职责：记录本轮已定位环；给出逐环期望半径（环3 标定值，环2 = 实测环3 − 环间距，
//       环1 = 几何递推）；由 P1 = 2·P2 − P3 预测环1 位姿；打印三环等距/共线验收量。
// 单位：mm（半径/读数/间距）、度（转臂命令角）；平面坐标为臂系极坐标换算到直角坐标。
// 依赖：getring_internal.h、ring_geom.h（半径↔读数唯一换算）。
// 禁止：不启动运动、不碰像素；半径验收判据只在 align 的到点复核里。
#include <Arduino.h>
#include "link/usb_tx.h"
#include <math.h>
#include <string.h>
#include "chassis_config.h"
#include "link/arm_cam.h"
#include "manip/arm/ctrl/ctrl.h"
#include "manip/arm/getring/getring_internal.h"

// ── 逐环期望半径（**唯一取用点**）────────────────────────────────────
// 环3 用标定绝对值（本轮锚点：定位环3 时还没有任何实测）；环2 用"本环实测的环3
// 半径 − 环间距"现场推导；环1 用几何递推值。
// 为什么不直接用 ARM_RING2_EXPECT_R_MM：那个绝对值把标定当时的**伸缩零点**一起
// 写死了，零点/装配漂移后它变成"永远差一截的门"（正确观测被拒、偏差小的隔壁环
// 反而通过 ⇒ 三环塌缩）。环间距是差值，对零点漂移不敏感，才是稳定的判据。
float s_gr_R3_obs_mm;   // 本环实测的环3 平面半径（0 = 尚未定位到环3）
float getring_expected_r_for(uint8_t ring) {
    if (ring == 3u) return ARM_RING3_EXPECT_R_MM;
    if (ring == 2u) {
        const bool anchored = (s_gr_R3_obs_mm > GETRING_R_ANCHOR_MIN_MM) && isfinite(s_gr_R3_obs_mm);
        return anchored ? (s_gr_R3_obs_mm - ARM_RING_SPACING_MM) : ARM_RING2_EXPECT_R_MM;
    }
    return s_gr_pred_r_mm;
}
void getring_ring_table_clear(void) {
    memset(s_gr_rings, 0, sizeof(s_gr_rings));
    s_gr_ring_n = 0;
}
void getring_ring_table_add(const arm_ring_pose_result_t &res) {
    if (s_gr_ring_n >= GETRING_RING_SLOTS) return;   // 满：不覆盖已定位结果
    getring_ring_t &r = s_gr_rings[s_gr_ring_n];
    r.ring_no = res.ring_no;
    r.pose = res.pose;
    r.verified = res.verified;
    ++s_gr_ring_n;
}
// 环1 预测（不做对中）：三环共线等距，环2 是环1/环3 的中点 ⇒ P1 = 2·P2 − P3。
// 纯几何递推，只输出预测的（ψ, 伸缩读数, 半径, 深度），不写环表、不下发运动。
void getring_predict_ring1_from(const arm_ring_pose_result_t &r3res,
                               const arm_ring_pose_result_t &r2res) {
    const float deg2rad = ARM_DEG2RAD;
    const float R3v = ring_radius_mm(r3res.pose.retract_mm);
    const float R2v = ring_radius_mm(r2res.pose.retract_mm);
    const float a3 = r3res.pose.rotate_cmd_deg * deg2rad;
    const float a2 = r2res.pose.rotate_cmd_deg * deg2rad;
    const float p3x = R3v * cosf(a3), p3y = R3v * sinf(a3);
    const float p2x = R2v * cosf(a2), p2y = R2v * sinf(a2);
    const float p1x = 2.0f * p2x - p3x, p1y = 2.0f * p2y - p3y;
    const float R1 = sqrtf(p1x * p1x + p1y * p1y);
    const float psi1 = getring_norm_psi_deg(atan2f(p1y, p1x) / deg2rad);
    // 反算预测伸缩读数（ring_geom.h 的严格反函数，不在这里重抄标定式）
    const float d1 = ring_d_of_radius_mm(R1);
    const float z1 = r2res.pose.lower_mm;    // 三环同一平面：沿用环2 的深度
    LOG.printf("[GR] 环1 预测（P1=2P2−P3）：ψ=%.2f° d=%.2fmm r=%.1fmm z=%.2fmm\n",
                  (double)psi1, (double)d1, (double)R1, (double)z1);
    s_gr_pred_psi_deg = psi1; s_gr_pred_d_mm = d1; s_gr_pred_z_mm = z1; s_gr_pred_r_mm = R1;
}

// 环1 预测 + 移动（非链式口径：搜索阶段走完一次完整链）。
void getring_predict_ring1(void) {
    const getring_ring_t *r3 = NULL;
    const getring_ring_t *r2 = NULL;
    for (uint8_t i = 0; i < s_gr_ring_n; ++i) {
        if (s_gr_rings[i].ring_no == 3) r3 = &s_gr_rings[i];
        else if (s_gr_rings[i].ring_no == 2) r2 = &s_gr_rings[i];
    }
    // 环号优先（视觉环号只作核对/择优）；ring_no==0 = 相机端未做环号分类，属正常配置，
    // 不是误读。搜索阶段固定按"环3 → 环2 → 环1"的顺序入表 ⇒ 按入表顺序补缺即可。
    if (!r3 && s_gr_ring_n > 0) r3 = &s_gr_rings[0];
    if (!r2 && s_gr_ring_n > 1) r2 = &s_gr_rings[1];
    if (!r3 || !r2) return;
    arm_ring_pose_result_t a = {}, b = {};
    a.pose = r3->pose; b.pose = r2->pose;
    getring_predict_ring1_from(a, b);
    // 移动到预测位置（先径向到位再转臂，避免深位大角度横摆带载扫过底盘），
    // 到位后接对中做精修（预测只做粗种子）。
    LOG.println("[GR] → 移动到环1 预测位，随后对中环1");
    // 同链式：安全高度上改半径/角度，工作深度的下降交给 align 的预置③。
    const float safe_z = (float)ARM_LIFT_TURNTABLE_SAFE_PULSES / ARM_LIFT_COUNTS_PER_MM;
    // 过渡档：预测位只是对中的粗种子（下一步是视觉观测），两轴终端位姿不参与接触。
    const bool ok_l = ctrl_lower_to_mm(safe_z, ARM_SETTLE_TRANSIT);
    const bool ok_d = ctrl_retract_to_mm(s_gr_pred_d_mm, ARM_SETTLE_TRANSIT);
    const bool ok_p = ctrl_rotate_to_deg(s_gr_pred_psi_deg);
    if (!ok_l || !ok_d || !ok_p) {
        LOG.printf("[GR!] 环1 预测位命令被拒（lift=%d ext=%d rot=%d）\n",
                      (int)ok_l, (int)ok_d, (int)ok_p);
    }
}

// 完整验收：环1 预测误差 + 三环共线/等距自检（都在机械臂极坐标口径内）。
void getring_log_chain_acceptance(const arm_ring_pose_result_t &r1) {
    const float deg2rad = ARM_DEG2RAD;
    const float Rp = ring_radius_mm(s_gr_pred_d_mm), Ra = ring_radius_mm(r1.pose.retract_mm);
    const float ppx = Rp * cosf(s_gr_pred_psi_deg * deg2rad);
    const float ppy = Rp * sinf(s_gr_pred_psi_deg * deg2rad);
    const float apx = Ra * cosf(r1.pose.rotate_cmd_deg * deg2rad);
    const float apy = Ra * sinf(r1.pose.rotate_cmd_deg * deg2rad);
    LOG.printf("[GR] 环1 预测误差：Δψ=%.2f° Δd=%.2fmm 平面=%.2fmm\n",
                  (double)(r1.pose.rotate_cmd_deg - s_gr_pred_psi_deg),
                  (double)(r1.pose.retract_mm - s_gr_pred_d_mm),
                  (double)sqrtf((apx-ppx)*(apx-ppx) + (apy-ppy)*(apy-ppy)));
    // 显式用"环3/环2/环1"各自的对中结果配对（视觉环号会误读，不能拿环号查表）。
    const float R3v = ring_radius_mm(s_gr_ring3_res.pose.retract_mm);
    const float R2v = ring_radius_mm(s_gr_ring2_res.pose.retract_mm);
    const float a3 = s_gr_ring3_res.pose.rotate_cmd_deg * deg2rad;
    const float a2 = s_gr_ring2_res.pose.rotate_cmd_deg * deg2rad;
    const float a1 = r1.pose.rotate_cmd_deg * deg2rad;
    const float p3x = R3v*cosf(a3), p3y = R3v*sinf(a3);
    const float p2x = R2v*cosf(a2), p2y = R2v*sinf(a2);
    const float p1x = Ra*cosf(a1),  p1y = Ra*sinf(a1);
    const float d32 = sqrtf((p3x-p2x)*(p3x-p2x) + (p3y-p2y)*(p3y-p2y));
    const float d21 = sqrtf((p2x-p1x)*(p2x-p1x) + (p2y-p1y)*(p2y-p1y));
    const float resx = p1x - 2.0f*p2x + p3x, resy = p1y - 2.0f*p2y + p3y;
    LOG.printf("[GR] 三环验收：间距 3-2=%.1fmm 2-1=%.1fmm 共线残差=%.2fmm\n",
                  (double)d32, (double)d21, (double)sqrtf(resx*resx + resy*resy));
}

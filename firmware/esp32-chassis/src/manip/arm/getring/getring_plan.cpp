// ── getring 几何与环表：环表 / 环1 递推 / 三环共线等距约束 ────────────────
// 职责：保存本站已获得的环位姿；由实测环3/环2 给环1 的入口种子（P1 = P2 + 150·û）；
//       三环齐全后按"严格共线 + 相邻 150mm"做几何自检与约束纠偏（写回环表）。
// 入口由 0x16 观测构型提供（见 getring_flow.cpp），本文件不参与入口决策。
// 单位：mm / 度。平面坐标为臂系极坐标（原点=升降轴、x=转臂命令角 0°）。
// 依赖：getring_internal.h、ring_geom.h（半径↔读数唯一换算）。
// 禁止：不启动运动、不碰像素；不设任何"结果的验收门"（选环在观测阶段完成）。

#include <Arduino.h>
#include "link/usb_tx.h"
#include <math.h>
#include <string.h>
#include "chassis_config.h"
#include "manip/arm/getring/getring_internal.h"

static const float GR_DEG2RAD = 0.017453292519943295f;
static const float GR_RAD2DEG = 57.29577951308232f;

float getring_norm_psi_deg(float deg) {
    while (deg < 0.0f) deg += 360.0f;
    while (deg >= 360.0f) deg -= 360.0f;
    return deg;
}

// ── 环表 ─────────────────────────────────────────────────────────────────
void getring_ring_table_clear(void) {
    memset(s_gr_rings, 0, sizeof(s_gr_rings));
    s_gr_ring_n = 0;
}

// 按**物理环号**入表：环2/环3 来自实测、环1 来自递推（verified=false 如实标注）。
// 已存在的同号条目就地更新（重发现场景），不重复计数。
bool getring_ring_table_add(uint8_t ring_no, const arm_pose_t *pose, bool verified) {
    if (!pose || ring_no < 1u || ring_no > (uint8_t)GETRING_RING_SLOTS) return false;
    getring_ring_t &r = s_gr_rings[ring_no - 1u];
    if (r.ring_no == 0u) ++s_gr_ring_n;
    r.ring_no = ring_no;
    r.pose = *pose;
    r.verified = verified;
    return true;
}

// ── 环1 递推：三环共线等距 ─────────────────────────────────────────────
// 物理真值：三环严格共线、相邻间距 = ARM_RING_PITCH_MM(150)。因此环1 只用两件事：
// 方向（由实测环2/环3 的连线给）与间距（用物理真值，**不用实测间距**）。
// 为什么不能"2·P2 − P3"：那等价于把实测 |P2−P3| 当成环1→环2 的间距。实测间距每次停靠
// 在 142.5~151.6mm 之间抖（半径口径误差 + 视觉残差），这 9mm 抖动会整份记进环1 位置，
// 再叠上环2 误差的 2 倍放大 ⇒ 台架实测平面误差 13.3mm。间距取真值后降到 8.1mm，
// Δψ 3.05°→1.66°（同一次停靠，环1 用 0x2E 就地复测作真值）。
// 返回值 false = 两点重合（点集退化），调用方按真实失败处理。
bool getring_predict_ring1_from(const arm_ring_pose_result_t &r3res,
                                const arm_ring_pose_result_t &r2res) {
    const float R3v = ring_radius_mm(r3res.pose.retract_mm);
    const float R2v = ring_radius_mm(r2res.pose.retract_mm);
    const float a3 = r3res.pose.rotate_cmd_deg * GR_DEG2RAD;
    const float a2 = r2res.pose.rotate_cmd_deg * GR_DEG2RAD;
    const float p3x = R3v * cosf(a3), p3y = R3v * sinf(a3);
    const float p2x = R2v * cosf(a2), p2y = R2v * sinf(a2);
    const float dx = p2x - p3x, dy = p2y - p3y;
    const float gap = sqrtf(dx * dx + dy * dy);
    if (!(gap > 1.0f)) {
        LOG.println("[GR!] 环1 递推：环2/环3 实测点重合（点集退化，不递推）");
        return false;
    }
    const float p1x = p2x + ARM_RING_PITCH_MM * dx / gap;
    const float p1y = p2y + ARM_RING_PITCH_MM * dy / gap;
    const float R1 = sqrtf(p1x * p1x + p1y * p1y);
    const float psi1 = getring_norm_psi_deg(atan2f(p1y, p1x) * GR_RAD2DEG);
    // 反算预测伸缩读数（ring_geom.h 的严格反函数，不在这里重抄标定式）
    float d1 = ring_d_of_radius_mm(R1);
    // 伸缩外端余量：d 越小越外伸，0 = 伸长端机械限位（顶死堵转）⇒ 递推点也留余量，
    // 与环3/环1 入口种子同一口径（GR_EXT_OUT_MARGIN_MM 唯一来源 ring_geom.h）。
    if (d1 < GR_EXT_OUT_MARGIN_MM) {
        LOG.printf("[GR] 环1 递推伸缩读数 %.2fmm 越外端余量 ⇒ 夹到 %.2fmm\n",
                   (double)d1, (double)GR_EXT_OUT_MARGIN_MM);
        d1 = GR_EXT_OUT_MARGIN_MM;
    }
    const float z1 = ARM_ALIGN_OBS_LOWER_MM;   // 环1 扫描入口 = 三环观测高度（环表 lower_mm 是放置高度，不能当观测高度用）
    s_gr_pred_psi_deg = psi1; s_gr_pred_d_mm = d1; s_gr_pred_z_mm = z1; s_gr_pred_r_mm = R1;
    // 实测间距一并打印：它是"认对环/摆位正常"的体检量（物理恒 150），只诊断不判失败。
    LOG.printf("[GR] 环1 递推（方向=实测两点，间距=%.0fmm 物理真值；实测间距 %.2fmm）："
                  "ψ=%.2f° d=%.2fmm r=%.1fmm z=%.2fmm\n",
               (double)ARM_RING_PITCH_MM, (double)gap,
               (double)psi1, (double)d1, (double)R1, (double)z1);
    return true;
}

// 三环序列：i=0 → 环3、i=1 → 环2、i=2 → 环1（沿"环3→环2→环1"方向）。
// 与 getring_ring_get() 的入表顺序一致（GR_ORDER），两者都只表达物理相邻关系。
static const uint8_t GR_REFINE_SEQ[GETRING_RING_SLOTS] = {3u, 2u, 1u};

// 递推环1 并写入环表。配对用**实测环2/环3 结果**（视觉环号会误读，不用环号查表）。
bool getring_ring1_derive(void) {
    if (!s_gr_ring2_res.pose_valid || !s_gr_ring3_res.pose_valid) {
        LOG.println("[GR!] 环1 递推：缺环2/环3 实测结果（不递推）");
        return false;
    }
    if (!getring_predict_ring1_from(s_gr_ring3_res, s_gr_ring2_res)) return false;
    arm_pose_t p1 = {};
    p1.rotate_cmd_deg = s_gr_pred_psi_deg;
    p1.retract_mm = s_gr_pred_d_mm;
    p1.lower_mm = s_gr_pred_z_mm;
    if (!getring_ring_table_add(1u, &p1, false)) return false;
    LOG.printf("[GR] 环1 递推入表：ψ=%.2f° d=%.2fmm z=%.2fmm（未实测） t=%lums\n",
               (double)p1.rotate_cmd_deg, (double)p1.retract_mm, (double)p1.lower_mm,
               (unsigned long)millis());
    return true;
}

// ── 三环几何自检 + 共线等距约束纠偏 ─────────────────────────────────────
// 物理前提（硬约束，环是场地固定件）：三环严格共线、相邻环心距 = ARM_RING_PITCH_MM(150)。
// 三个实测点因此可做"一条直线 + 固定间距"的最小二乘约束：
//   ① 自检：实测相邻间距必须落在 150 ± STATION_HEADING_PITCH_TOL_MM（与航向两点定线
//      "认对环"同一判据、同一常量，不新造容差）。判据的物理依据是硬约束本身；
//      **实测间距的抖动是测量误差，不是形状证据**（2026-10-30 归因修正、2026-11-03 记录）。
//   ② 方向 û：环1 已实测 ⇒ 取最长基线 P3→P1（约 300mm），否则取 P3→P2（150mm）；
//   ③ 投影：t_i = (P_i − O)·û（O = 实测点形心），约束解 t_i* = a + i·150，i=0/1/2 = 环3/环2/环1，
//      a 由实测点最小二乘给（a = mean(t_i − i·150)）；
//   ④ 反投影 P_i* = O + t_i*·û，换回 (ψ, d) 写回环表，逐环打印 Δψ/Δd。
// 不纠偏的情形（如实打印、保留实测值）：间距自检不过 / 半径口径异常 / 基线退化。
// 为什么不用"绝对期望半径"当门：那是把标定时刻的伸缩零点写死的固定门（align.h 已否决）。
bool getring_rings_refine(void) {
    getring_ring_t *tab[GETRING_RING_SLOTS];
    for (uint8_t i = 0; i < (uint8_t)GETRING_RING_SLOTS; ++i) {
        const uint8_t no = GR_REFINE_SEQ[i];
        tab[i] = &s_gr_rings[no - 1u];
        if (tab[i]->ring_no != no) {
            LOG.println("[GR!] 三环自检：环表不全，跳过约束纠偏");
            return false;
        }
    }
    float x[GETRING_RING_SLOTS], y[GETRING_RING_SLOTS];
    for (uint8_t i = 0; i < (uint8_t)GETRING_RING_SLOTS; ++i) {
        const float R = ring_radius_mm(tab[i]->pose.retract_mm);
        if (!(R > 0.0f)) {
            LOG.printf("[GR!] 三环自检：环%u 半径口径异常，跳过约束纠偏\n",
                       (unsigned)GR_REFINE_SEQ[i]);
            return false;
        }
        const float a = tab[i]->pose.rotate_cmd_deg * GR_DEG2RAD;
        x[i] = R * cosf(a);
        y[i] = R * sinf(a);
    }

    // ① 自检：实测相邻间距（物理恒 150mm）
    const bool r1_measured = tab[2]->verified;
    const float gap23 = hypotf(x[1] - x[0], y[1] - y[0]);
    const float gap12 = hypotf(x[2] - x[1], y[2] - y[1]);
    const float tol = STATION_HEADING_PITCH_TOL_MM;
    bool ok = fabsf(gap23 - ARM_RING_PITCH_MM) <= tol;
    if (r1_measured) ok = ok && (fabsf(gap12 - ARM_RING_PITCH_MM) <= tol);
    // 共线残差：环2 到环3—环1 连线的垂距（环1 未实测时无三点，记 0）
    float coll_mm = 0.0f;
    if (r1_measured) {
        const float vx = x[2] - x[0], vy = y[2] - y[0];
        const float vn = hypotf(vx, vy);
        if (vn > 1.0f) coll_mm = fabsf((x[1] - x[0]) * vy - (y[1] - y[0]) * vx) / vn;
    }
    LOG.printf("[GR] 三环自检：间距 3-2=%.2f 2-1=%.2fmm（物理 %.0f±%.0f，认对环判据）"
               "共线残差=%.2fmm 环1%s实测\n",
               (double)gap23, (double)gap12, (double)ARM_RING_PITCH_MM, (double)tol,
               (double)coll_mm, r1_measured ? "已" : "未");
    if (!ok) {
        LOG.println("[GR!] 三环自检不过（间距偏离物理 150mm 超 150±30mm 认对环判据）⇒ 不纠偏，保留实测值");
        return false;
    }

    // ② 方向：最长基线优先
    float ux, uy;
    if (r1_measured) { ux = x[2] - x[0]; uy = y[2] - y[0]; }
    else             { ux = x[1] - x[0]; uy = y[1] - y[0]; }
    const float un = hypotf(ux, uy);
    if (!(un > 1.0f)) {
        LOG.println("[GR!] 三环自检：基线退化，跳过约束纠偏");
        return false;
    }
    ux /= un; uy /= un;

    // ③ 形心与约束直线的最小二乘偏移（只用实测点定基准）
    float ox = 0.0f, oy = 0.0f;
    uint8_t nm = 0;
    for (uint8_t i = 0; i < (uint8_t)GETRING_RING_SLOTS; ++i) {
        if (!tab[i]->verified) continue;
        ox += x[i]; oy += y[i]; ++nm;
    }
    if (nm == 0) return false;
    ox /= (float)nm; oy /= (float)nm;
    float a0 = 0.0f;
    for (uint8_t i = 0; i < (uint8_t)GETRING_RING_SLOTS; ++i) {
        if (!tab[i]->verified) continue;
        const float t = (x[i] - ox) * ux + (y[i] - oy) * uy;
        a0 += t - (float)i * ARM_RING_PITCH_MM;
    }
    a0 /= (float)nm;

    // ④ 反投影并写回环表
    for (uint8_t i = 0; i < (uint8_t)GETRING_RING_SLOTS; ++i) {
        const float t = a0 + (float)i * ARM_RING_PITCH_MM;
        const float px = ox + t * ux, py = oy + t * uy;
        const float R = hypotf(px, py);
        if (!(R > 0.1f)) {
            LOG.println("[GR!] 三环纠偏：半径退化，保留实测值");
            return false;
        }
        float d = ring_d_of_radius_mm(R);
        if (!isfinite(d)) {
            LOG.println("[GR!] 三环纠偏：读数反算非法，保留实测值");
            return false;
        }
        if (d < GR_EXT_OUT_MARGIN_MM) d = GR_EXT_OUT_MARGIN_MM;
        arm_pose_t np = tab[i]->pose;
        np.rotate_cmd_deg = getring_norm_psi_deg(atan2f(py, px) * GR_RAD2DEG);
        np.retract_mm = d;
        const float dpsi = np.rotate_cmd_deg - tab[i]->pose.rotate_cmd_deg;
        const float dd = np.retract_mm - tab[i]->pose.retract_mm;
#if ARM_RING_REFINE_APPLY
        tab[i]->pose = np;
        LOG.printf("[GR] 三环纠偏：环%u Δψ=%+.2f° Δd=%+.2fmm ⇒ ψ=%.2f° d=%.2fmm%s\n",
                   (unsigned)GR_REFINE_SEQ[i], (double)dpsi, (double)dd,
                   (double)np.rotate_cmd_deg, (double)np.retract_mm,
                   tab[i]->verified ? "" : "（递推点）");
#else
        // 只测不纠（ARM_RING_REFINE_APPLY=0）：量出纠偏会拉多少，但保留实测值。
        LOG.printf("[GR] 三环纠偏[只测不纠]：环%u 将 Δψ=%+.2f° Δd=%+.2fmm ⇒ 目标 ψ=%.2f° d=%.2fmm%s\n",
                   (unsigned)GR_REFINE_SEQ[i], (double)dpsi, (double)dd,
                   (double)np.rotate_cmd_deg, (double)np.retract_mm,
                   tab[i]->verified ? "" : "（递推点）");
        (void)np;
#endif
    }
    return true;
}



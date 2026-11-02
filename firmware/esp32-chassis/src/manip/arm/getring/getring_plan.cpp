// ── getring 几何与环表：环表 / 环1 递推 ─────────────────────────────────
// 职责：保存本站已获得的环位姿；由实测环3/环2 递推环1（P1 = 2·P2 − P3）。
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
    const float d1 = ring_d_of_radius_mm(R1);
    const float z1 = r2res.pose.lower_mm;    // 三环同一平面：沿用环2 的深度
    s_gr_pred_psi_deg = psi1; s_gr_pred_d_mm = d1; s_gr_pred_z_mm = z1; s_gr_pred_r_mm = R1;
    // 实测间距一并打印：它是"认对环/摆位正常"的体检量（物理恒 150），只诊断不判失败。
    LOG.printf("[GR] 环1 递推（方向=实测两点，间距=%.0fmm 物理真值；实测间距 %.2fmm）："
                  "ψ=%.2f° d=%.2fmm r=%.1fmm z=%.2fmm\n",
               (double)ARM_RING_PITCH_MM, (double)gap,
               (double)psi1, (double)d1, (double)R1, (double)z1);
    return true;
}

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
    LOG.printf("[GR] 环1 递推入表：ψ=%.2f° d=%.2fmm z=%.2fmm（不实测） t=%lums\n",
               (double)p1.rotate_cmd_deg, (double)p1.retract_mm, (double)p1.lower_mm,
               (unsigned long)millis());
    return true;
}



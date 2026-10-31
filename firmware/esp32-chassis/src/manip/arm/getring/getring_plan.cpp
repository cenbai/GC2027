// ── getring 几何与环表：环表 / 环1 递推 / 入口位姿累计平均 ─────────────────
// 职责：保存本站已获得的环位姿；由实测环3/环2 递推环1（P1 = 2·P2 − P3）；
//       维护"入口位姿累计平均"——它**只作下一次定位的入口**，绝不参与结果。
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

// ── 环1 递推：三环共线等距 ⇒ 环2 是环1/环3 的中点 ──────────────────────
// 纯几何递推，只输出预测的（ψ, 伸缩读数, 半径, 深度），不写表、不下发运动。
void getring_predict_ring1_from(const arm_ring_pose_result_t &r3res,
                                const arm_ring_pose_result_t &r2res) {
    const float R3v = ring_radius_mm(r3res.pose.retract_mm);
    const float R2v = ring_radius_mm(r2res.pose.retract_mm);
    const float a3 = r3res.pose.rotate_cmd_deg * GR_DEG2RAD;
    const float a2 = r2res.pose.rotate_cmd_deg * GR_DEG2RAD;
    const float p3x = R3v * cosf(a3), p3y = R3v * sinf(a3);
    const float p2x = R2v * cosf(a2), p2y = R2v * sinf(a2);
    const float p1x = 2.0f * p2x - p3x, p1y = 2.0f * p2y - p3y;
    const float R1 = sqrtf(p1x * p1x + p1y * p1y);
    const float psi1 = getring_norm_psi_deg(atan2f(p1y, p1x) * GR_RAD2DEG);
    // 反算预测伸缩读数（ring_geom.h 的严格反函数，不在这里重抄标定式）
    const float d1 = ring_d_of_radius_mm(R1);
    const float z1 = r2res.pose.lower_mm;    // 三环同一平面：沿用环2 的深度
    s_gr_pred_psi_deg = psi1; s_gr_pred_d_mm = d1; s_gr_pred_z_mm = z1; s_gr_pred_r_mm = R1;
    LOG.printf("[GR] 环1 递推（P1=2P2−P3）：ψ=%.2f° d=%.2fmm r=%.1fmm z=%.2fmm\n",
               (double)psi1, (double)d1, (double)R1, (double)z1);
}

// 递推环1 并写入环表。配对用**实测环2/环3 结果**（视觉环号会误读，不用环号查表）。
bool getring_ring1_derive(void) {
    if (!s_gr_ring2_res.pose_valid || !s_gr_ring3_res.pose_valid) {
        LOG.println("[GR!] 环1 递推：缺环2/环3 实测结果（不递推）");
        return false;
    }
    getring_predict_ring1_from(s_gr_ring3_res, s_gr_ring2_res);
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

// ── 入口位姿累计平均（只作下一次定位的入口，不参与结果）──────────────────
// 为什么平均：同站型下环2/环3 的臂系位姿近似固定（环2 由 0x16 位置矫正钉住、
// 环3 = 环2 + 环心距），单次测量误差不该直接变成下一次的入口误差；按本次上电内
// 的样本做向量平均（方位角按 sin/cos 平均，避免 ±180° 跳变），得到一个稳定入口。
// 为什么只作入口：机械误差、环被碰移、换场地都不会被平均"修正"，所以它绝不当结果。
static float    s_entry_sin[GETRING_RING_SLOTS + 1u];
static float    s_entry_cos[GETRING_RING_SLOTS + 1u];
static float    s_entry_d[GETRING_RING_SLOTS + 1u];
static uint32_t s_entry_n[GETRING_RING_SLOTS + 1u];

void getring_entry_reset(void) {
    memset(s_entry_sin, 0, sizeof(s_entry_sin));
    memset(s_entry_cos, 0, sizeof(s_entry_cos));
    memset(s_entry_d, 0, sizeof(s_entry_d));
    memset(s_entry_n, 0, sizeof(s_entry_n));
}

void getring_entry_note(uint8_t ring_no, float psi_deg, float d_mm) {
    if (ring_no < 1u || ring_no > (uint8_t)GETRING_RING_SLOTS) return;
    if (!isfinite(psi_deg) || !isfinite(d_mm)) return;
    const float r = psi_deg * GR_DEG2RAD;
    s_entry_sin[ring_no] += sinf(r);
    s_entry_cos[ring_no] += cosf(r);
    s_entry_d[ring_no] += d_mm;
    ++s_entry_n[ring_no];
}

bool getring_entry_pose(uint8_t ring_no, float *psi_deg, float *d_mm) {
    if (ring_no < 1u || ring_no > (uint8_t)GETRING_RING_SLOTS) return false;
    if (s_entry_n[ring_no] == 0u) return false;
    const float n = (float)s_entry_n[ring_no];
    if (psi_deg) {
        *psi_deg = getring_norm_psi_deg(atan2f(s_entry_sin[ring_no], s_entry_cos[ring_no]) * GR_RAD2DEG);
    }
    if (d_mm) *d_mm = s_entry_d[ring_no] / n;
    return true;
}

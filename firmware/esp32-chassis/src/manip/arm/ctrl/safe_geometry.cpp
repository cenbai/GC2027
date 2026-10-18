// ── safe_geometry 实现：实测扫掠包络表 + 两档深度上限（纯几何，不碰器件状态）──
// 语义（下降深度 / 收回读数 / 转臂命令角）见 safe_geometry.h 顶部声明。
//
// 数据来源：2026-10-18 实机逐点实测（用户现场给定；每个点都是"末端刚好在底盘
//   投影区外、再往里就进底盘"的转臂角 + 伸缩收回读数）。深度上限两档同样是实测：
//   底盘投影区内 72mm、底盘投影区外 170mm（宏在 config/manip.h 的 ARM_SAFE_* 段）。

#include "manip/arm/ctrl/safe_geometry.h"

#include <math.h>

#include "chassis_config.h"

// ── 实测扫掠包络表：转臂命令角 ψ(°) → 允许的最大收回读数(mm) ────────────
// 收回读数超过该值 ⇒ 末端进入底盘投影区。相邻实测点之间线性插值。
static const struct {
    float psi_deg;
    float retract_mm;
} k_envelope[] = {
    // 90°：实测"底盘外最低安全位"（该位姿实测安全 ⇒ 该读数以下一定在底盘外）。
    // 90–115°：115° 是底盘对角（角点，包络最小值）；这段没有逐点实测，按 90°/115°
    //   两个实测锚点线性插值。为什么不用"直边 d/cos"公式：该公式要全伸出半径 ρ0，
    //   而实测表用 ρ0 − d/cos 拟合不上（RMS 8.5~31mm，表不是单条直边的形状）；
    //   线性插值落在直边曲线的下侧，偏保守。
    { 90.0f,  40.93f},
    {115.0f,  36.09f},
    {125.0f,  42.99f},
    {130.0f,  60.37f},
    {140.0f,  82.15f},
    {150.0f,  99.77f},
    {160.0f, 116.68f},
    {170.0f, 121.39f},
    {180.0f, 126.09f},
    {190.0f, 120.54f},
    {200.0f, 114.96f},
    {210.0f, 102.34f},
    {220.0f,  74.63f},
    {230.0f,  49.43f},
};
static const int k_envelope_count = (int)(sizeof k_envelope / sizeof k_envelope[0]);

float safe_geometry_envelope_mm(float deg) {
    const float first = k_envelope[0].psi_deg;
    const float last = k_envelope[k_envelope_count - 1].psi_deg;
    if (!isfinite(deg) || deg < first || deg > last) return 0.0f;   // 未测角段
    for (int i = 1; i < k_envelope_count; ++i) {
        if (deg <= k_envelope[i].psi_deg) {
            const float p0 = k_envelope[i - 1].psi_deg;
            const float p1 = k_envelope[i].psi_deg;
            const float r0 = k_envelope[i - 1].retract_mm;
            const float r1 = k_envelope[i].retract_mm;
            const float t = (p1 > p0) ? (deg - p0) / (p1 - p0) : 0.0f;
            return r0 + (r1 - r0) * t;
        }
    }
    return k_envelope[k_envelope_count - 1].retract_mm;
}

float safe_geometry_envelope_over_range(float lo, float hi) {
    if (!isfinite(lo) || !isfinite(hi) || !(hi >= lo)) return 0.0f;
    const float first = k_envelope[0].psi_deg;
    const float last = k_envelope[k_envelope_count - 1].psi_deg;
    if (hi < first || lo > last) return 0.0f;   // 与实测区间无交集
    const float a = lo < first ? first : lo;
    const float b = hi > last ? last : hi;
    // 分段线性 ⇒ 区间最小值只可能落在两端点或区间内部的实测折点上。
    float worst = safe_geometry_envelope_mm(a);
    const float at_b = safe_geometry_envelope_mm(b);
    if (at_b < worst) worst = at_b;
    for (int i = 0, n = k_envelope_count; i < n; ++i) {
        const float p = k_envelope[i].psi_deg;
        if (p > a && p < b && k_envelope[i].retract_mm < worst) {
            worst = k_envelope[i].retract_mm;
        }
    }
    return worst;
}

bool safe_geometry_lift_over_chassis(float rotate_cmd_deg, float retract_mm) {
    if (!isfinite(rotate_cmd_deg) || !isfinite(retract_mm)) return true;   // 判不了 ⇒ 保守当作在内
    const float envelope = safe_geometry_envelope_mm(rotate_cmd_deg);
    if (envelope <= 0.0f) return true;    // 未测角段：没有包络 ⇒ 不放开深降
    return retract_mm > envelope;         // 收回超过包络 ⇒ 末端在底盘投影区内
}

float safe_geometry_depth_cap_mm(float rotate_cmd_deg, float retract_mm) {
    return safe_geometry_lift_over_chassis(rotate_cmd_deg, retract_mm)
               ? ARM_SAFE_DEPTH_CHASSIS_MM     // 72mm
               : ARM_SAFE_DEPTH_OUTSIDE_MM;    // 170mm
}

bool safe_geometry_check_pose(float lower_mm, float retract_mm, float rotate_cmd_deg,
                              arm_geo_result_t *why) {
    if (!isfinite(lower_mm) || !isfinite(retract_mm) || !isfinite(rotate_cmd_deg)) {
        if (why) *why = ARM_GEO_DEPTH_LIMIT;
        return false;
    }
    // ① 包络只在"臂已降到可能撞底盘的高度"时才适用：包络表本身是
    //    "降到底盘高度以下、末端不得伸进底盘投影区"的实测数据。
    //    臂在底盘上方（lower_mm ≤ ARM_SAFE_ENVELOPE_MIN_DEPTH_MM）作业时，
    //    伸缩再远也撞不到底盘（车载物料盘取料即此构型），此时不判包络。
    const bool low_enough = lower_mm > ARM_SAFE_ENVELOPE_MIN_DEPTH_MM;
    const bool over = safe_geometry_lift_over_chassis(rotate_cmd_deg, retract_mm);
    if (over && low_enough) {
        if (why) *why = ARM_GEO_SWEEP_ENVELOPE;
        return false;
    }
    // ② 深度上限：按是否在底盘投影区分档（72 / 170）。
    const float cap = over ? ARM_SAFE_DEPTH_CHASSIS_MM : ARM_SAFE_DEPTH_OUTSIDE_MM;
    if (lower_mm > cap) {
        if (why) *why = ARM_GEO_DEPTH_LIMIT;
        return false;
    }
    return true;
}

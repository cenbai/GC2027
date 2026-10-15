// ── safe_geometry 实现：纯几何地图判定（ctrl 私有），不接触任何器件状态 ──
// 语义（下降深度 / 收回读数 / 转臂命令角）见 safe_geometry.h 顶部声明，读比较式前先读那段。
//
// 三个常量都来自实测，定义在 config/manip.h：
//   ARM_SAFE_EDGE_*    ：转臂角↔安全伸缩包络（两实测点 + 直边极坐标解）
//   ARM_SAFE_DEPTH_CHASSIS_MM      ：底盘投影区内的最深下降（105mm）
//   ARM_SAFE_DEPTH_SCAN_WINDOW_MM  ：[140,230] 且 r<=Rm 时的最深下降（144.81mm）

#include "manip/arm/ctrl/safe_geometry.h"

#include <math.h>

#include "chassis_config.h"

static bool in_sweep_window(float deg) {
    return isfinite(deg) &&
           deg >= ARM_SAFE_EDGE_PSI_LO_DEG && deg <= ARM_SAFE_EDGE_PSI_HI_DEG;
}

float safe_geometry_edge_radius_mm(float deg) {
    if (!in_sweep_window(deg)) return 0.0f;   // 区间外：直线模型不成立
    const float c = cosf((deg - ARM_SAFE_EDGE_PSI0_DEG) * 0.017453292519943295f);
    if (!(c > 0.05f)) return 0.0f;            // 贴近法向侧：模型退化
    return ARM_SAFE_EDGE_PERP_MM / c;
}

float safe_geometry_edge_radius_over_range(float lo, float hi) {
    if (!isfinite(lo) || !isfinite(hi) || !(hi >= lo)) return 0.0f;
    // 与 [140,230] 无交集 ⇒ 本模型不适用
    if (hi < ARM_SAFE_EDGE_PSI_LO_DEG || lo > ARM_SAFE_EDGE_PSI_HI_DEG) return 0.0f;
    const float a = lo < ARM_SAFE_EDGE_PSI_LO_DEG ? ARM_SAFE_EDGE_PSI_LO_DEG : lo;
    const float b = hi > ARM_SAFE_EDGE_PSI_HI_DEG ? ARM_SAFE_EDGE_PSI_HI_DEG : hi;
    // Rm 在 ψ=185° 取最小 ⇒ 区间覆盖 185° 就用它，否则取离它较近的端点。
    const float worst =
        (a <= ARM_SAFE_EDGE_PSI0_DEG && ARM_SAFE_EDGE_PSI0_DEG <= b)
            ? ARM_SAFE_EDGE_PSI0_DEG
            : (fabsf(ARM_SAFE_EDGE_PSI0_DEG - a) < fabsf(b - ARM_SAFE_EDGE_PSI0_DEG) ? a : b);
    return safe_geometry_edge_radius_mm(worst);
}

bool safe_geometry_lift_over_chassis(float deg, float retract_mm) {
    if (!isfinite(deg)) return true;                 // 角不可判 ⇒ 保守当作在底盘上方
    // θ<90：夹爪在底盘正上方，无条件（这条一直由既有 100° 护栏保守实现）。
    if (deg < ARM_LIFT_PSI_GUARD_DEG) return true;
    // [140,230]：由 Rm 判 —— r>Rm 即末端缩回进投影区。
    if (in_sweep_window(deg)) {
        const float rm = safe_geometry_edge_radius_mm(deg);
        return rm > 0.0f && isfinite(retract_mm) && retract_mm > rm;
    }
    // 90<θ<140 与 θ>230：用靠内一侧（140°/230°）的临界 Rm 外推。
    const float rm = (deg < ARM_SAFE_EDGE_PSI_LO_DEG)
                         ? safe_geometry_edge_radius_mm(ARM_SAFE_EDGE_PSI_LO_DEG)
                         : safe_geometry_edge_radius_mm(ARM_SAFE_EDGE_PSI_HI_DEG);
    return rm > 0.0f && isfinite(retract_mm) && retract_mm > rm;
}

float safe_geometry_depth_cap_mm(float deg, float retract_mm) {
    // 两个上限都是"允许下降的最大深度"（数值越大允许越深）：
    //   底盘投影区内 ⇒ 105mm；[140,230] 且 r<=Rm ⇒ 144.81mm。
    return safe_geometry_lift_over_chassis(deg, retract_mm)
               ? ARM_SAFE_DEPTH_CHASSIS_MM
               : ARM_SAFE_DEPTH_SCAN_WINDOW_MM;
}

bool safe_geometry_check_pose(float lower_mm, float retract_mm, float rotate_cmd_deg,
                         arm_geo_result_t *why) {
    if (!isfinite(lower_mm) || !isfinite(retract_mm) || !isfinite(rotate_cmd_deg)) {
        if (why) *why = ARM_GEO_DEPTH_LIMIT;
        return false;
    }
    // ① 包络：末端已在底盘投影区内却还想深下降 ⇒ 该先把升降抬上去。
    const bool over = safe_geometry_lift_over_chassis(rotate_cmd_deg, retract_mm);
    if (over && lower_mm > ARM_SAFE_DEPTH_CHASSIS_MM) {
        if (why) *why = ARM_GEO_SWEEP_ENVELOPE;
        return false;
    }
    // ② 深度上限：按是否在底盘投影区分档。
    const float cap = safe_geometry_depth_cap_mm(rotate_cmd_deg, retract_mm);
    if (lower_mm > cap) {
        if (why) *why = ARM_GEO_DEPTH_LIMIT;
        return false;
    }
    return true;
}
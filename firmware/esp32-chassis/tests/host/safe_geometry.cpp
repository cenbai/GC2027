// ── safe 安全地图回归：**纯几何**（不依赖任何器件状态）──────────────────
//
// 本测试直接验证几何判据本身，因此不构造 arm_state_t，也不需要"合法机构"桩——
// 这正是把地图与器件门拆开后的收益：地图可以穷举，不会被器件状态绑住。
//
// ⚠⚠ 坐标/单位语义（本文件所有数值都按这一条读，禁用"上/下""高/低"替代）：
//   · 升降 lower_mm（下降深度）：零点在**上端定位块**（收拢极限）。
//     **数值增大 = 下降 = 离开零点** ⇒ "更深/更低" = 数值更大。
//   · 伸缩 retract_mm（收回读数）：零点在**伸长端机械限位**。
//     **数值增大 = 缩回 = 离开零点** ⇒ 数值越大 = 伸得越短 = 末端越靠近转轴。
//   · 两个深度上限都是"允许下降的**最大深度**"（数值大＝允许更深），不是空间高度：
//       ARM_SAFE_DEPTH_CHASSIS_MM(105mm)       底盘投影区内
//       ARM_SAFE_DEPTH_SCAN_WINDOW_MM(144.81mm) [140,230] 且 r<=Rm（末端在底盘外）
//     ⇒ 144.81 > 105 表示扫描窗口内允许下降得更深，不是"位置更高"。
//   · 包络是**上限**：r <= Rm(ψ)。Rm 在 ψ=185° 取最小 38.891mm、140/230° 取 55mm。
//     历史 r=21.91（扫描）与 r=71.65（取放）都动过，但**跑通不等于安全**，
//     安全只认实测包络与深度上限。
#include <cassert>
#include <cstdio>
#include <cstring>
#include <cmath>
#include "../../src/manip/arm/ctrl/safe_geometry.cpp"

static bool chk(float lower_mm, float retract_mm, float deg, arm_geo_result_t *why) {
    return safe_geometry_check_pose(lower_mm, retract_mm, deg, why);
}

int main() {
    arm_geo_result_t why = ARM_GEO_OK;

    // ① 底盘限制 105mm：θ=40°(<90°) 在底盘投影区内，最多下降 105mm。
    assert(chk(105.0f, 6.66f, 40.0f, &why));       // 恰好 105 ⇒ 放行
    why = ARM_GEO_OK;
    assert(!chk(105.1f, 6.66f, 40.0f, &why));      // 更深 0.1 ⇒ 拒
    assert(why == ARM_GEO_DEPTH_LIMIT || why == ARM_GEO_SWEEP_ENVELOPE);
    // 车载取料姿态（ψ=40°、下降 55.73mm）是已验证动作，必须放行。
    why = ARM_GEO_OK;
    assert(chk(55.73f, 104.19f, 40.0f, &why));

    // ② 扫描窗口限制 144.81mm：[140,230] 且 r<=Rm 时可下降到 144.81mm。
    why = ARM_GEO_OK;
    assert(chk(144.81f, 21.91f, 172.0f, &why));    // 生产扫描高度 ⇒ 放行
    // 同一深度 144.81mm，但 θ=40° 在窗口外 ⇒ 超底盘限制，必须拒。
    why = ARM_GEO_OK;
    assert(!chk(144.81f, 6.66f, 40.0f, &why));
    // 比扫描窗口上限更深（150 > 144.81）⇒ 拒。
    why = ARM_GEO_OK;
    assert(!chk(150.0f, 21.91f, 172.0f, &why));

    // ③ 半径包络（上限）：
    assert(fabsf(safe_geometry_edge_radius_mm(185.0f) - 38.891f) < 0.01f);   // 最紧处
    assert(fabsf(safe_geometry_edge_radius_mm(140.0f) - 55.0f) < 0.05f);     // 实测点
    assert(fabsf(safe_geometry_edge_radius_mm(230.0f) - 55.0f) < 0.05f);     // 实测点
    // 深下降 + r(71.65) > Rm(185°)=38.891 ⇒ 报包络（提示该先把升降抬上去）。
    why = ARM_GEO_OK;
    assert(!chk(144.81f, 71.65f, 185.0f, &why));
    assert(why == ARM_GEO_SWEEP_ENVELOPE);
    // r>Rm 只约束"深下降"：浅于底盘限制 105mm 时不得因包络被拒。
    why = ARM_GEO_OK;
    assert(chk(100.0f, 71.65f, 185.0f, &why));
    // 区间外（转盘 15° 站位）直线模型不成立 ⇒ 返回 0，不构成包络约束。
    assert(safe_geometry_edge_radius_mm(15.0f) == 0.0f);

    // ④ 扫掠区间最紧值：覆盖 185° ⇒ 取 38.891mm；不含 185° ⇒ 取较近端点。
    assert(fabsf(safe_geometry_edge_radius_over_range(140.0f, 230.0f) - 38.891f) < 0.01f);
    assert(fabsf(safe_geometry_edge_radius_over_range(140.0f, 220.0f) - 38.891f) < 0.01f);
    // Rm(180°)=Rm(190°)=38.891/cos(5°)=39.04mm。
    assert(fabsf(safe_geometry_edge_radius_over_range(140.0f, 180.0f) - 39.04f) < 0.05f);
    assert(fabsf(safe_geometry_edge_radius_over_range(190.0f, 230.0f) - 39.04f) < 0.05f);
    assert(safe_geometry_edge_radius_over_range(10.0f, 30.0f) == 0.0f);

    // ⑤ 底盘投影区判定与深度分档一致。
    assert(safe_geometry_lift_over_chassis(40.0f, 6.66f));            // θ<90 无条件算
    assert(!safe_geometry_lift_over_chassis(172.0f, 21.91f));         // 窗口内 r<=Rm ⇒ 不算
    assert(safe_geometry_lift_over_chassis(185.0f, 71.65f));          // 窗口内 r>Rm ⇒ 算
    assert(fabsf(safe_geometry_depth_cap_mm(40.0f, 6.66f) - 105.0f) < 0.01f);
    assert(fabsf(safe_geometry_depth_cap_mm(172.0f, 21.91f) - 144.81f) < 0.05f);

    // ⑥ 非法输入（NaN）一律拒绝，不许穿过程校验（历史踩过）。
    why = ARM_GEO_OK;
    assert(!chk(NAN, 21.91f, 172.0f, &why));
    assert(!chk(100.0f, NAN, 172.0f, &why));
    assert(!chk(100.0f, 21.91f, NAN, &why));

    puts("PASS: safe geometry (chassis 105 / scan-window 144.81 / Rm envelope / NaN)");
    return 0;
}

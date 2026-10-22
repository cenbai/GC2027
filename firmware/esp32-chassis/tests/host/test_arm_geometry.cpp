// 主机回归（arm）1/6：底盘安全地图 / 环-伸缩几何（纯函数，不碰器件）
// 真实源码：ctrl/safe_geometry.cpp（经 ctrl_geometry_ok 公共入口）+ ring_geom.h。
// 断言的是**物理语义**：包络表逐点、相邻点线性插值、未测角段按"底盘投影区内"、
// 72/170 两档深度上限、扫掠区间取最紧点、半径↔伸缩读数严格互逆。
//
// 不测 getring/scan/scan_observe.*：该文件已被裁定为死代码删除。
#include "arm_test_host.h"

#include <cstdio>
#include <cmath>

#include "chassis_config.h"
#include "manip/arm/getring/ring_geom.h"   // 半径↔伸缩读数唯一换算点

static int g_fail = 0;

static bool geo_ok(double lower_mm, double retract_mm, double psi_deg) {
    return ctrl_geometry_ok((float)lower_mm, (float)retract_mm, (float)psi_deg, nullptr);
}

int main(void) {
    // ── 1) 实测扫掠包络表逐点：表内点下方允许，上方拒绝（lower=100mm 已进入包络适用带）──
    // 数值与 safe_geometry.cpp k_envelope[] 同源（2026-10-18 逐点实测）。
    static const struct { float psi, r; } env[] = {
        { 90.0f, 40.93f}, {115.0f, 36.09f}, {125.0f, 42.99f}, {130.0f, 60.37f},
        {140.0f, 82.15f}, {150.0f, 99.77f}, {160.0f, 116.68f}, {170.0f, 121.39f},
        {180.0f, 126.09f}, {190.0f, 120.54f}, {200.0f, 114.96f}, {210.0f, 102.34f},
        {220.0f, 74.63f}, {230.0f, 49.43f},
    };
    for (const auto &p : env) {
        TEST_CHECK(geo_ok(100.0, p.r - 0.5, p.psi));
        TEST_CHECK(!geo_ok(100.0, p.r + 0.5, p.psi));
    }

    // ── 2) 相邻实测点之间线性插值（ψ=135° 在 130/140 之间：60.37→82.15 ⇒ 71.26）──
    TEST_CHECK_NEAR(71.26, 60.37 + (82.15 - 60.37) * 0.5, 0.01);
    TEST_CHECK(geo_ok(100.0, 71.0, 135.0));
    TEST_CHECK(!geo_ok(100.0, 71.5, 135.0));
    // 插值边界必须连续：紧邻实测点的两侧可判据一致
    TEST_CHECK(geo_ok(100.0, 36.0, 115.0));
    TEST_CHECK(!geo_ok(100.0, 36.5, 115.0));

    // ── 3) 未测角段（ψ<90 或 ψ>230）：无实测包络 ⇒ 一律按"底盘投影区内" ──
    // 即：低位只允许 72mm 以内；60mm 可以，100mm 拒绝。
    for (double psi : {0.0, 45.0, 89.9, 230.1, 260.0}) {
        TEST_CHECK(geo_ok(60.0, 0.0, psi));
        TEST_CHECK(!geo_ok(100.0, 0.0, psi));
    }
    // 非有限值一律拒绝（不静默放行）
    TEST_CHECK(!ctrl_geometry_ok(NAN, 0.0f, 180.0f, nullptr));
    TEST_CHECK(!ctrl_geometry_ok(100.0f, NAN, 180.0f, nullptr));
    TEST_CHECK(!ctrl_geometry_ok(100.0f, 0.0f, NAN, nullptr));

    // ── 4) 72/170 两档深度上限（实测不可互换）──
    // 底盘投影区内（收回读数超过包络 126.09）：最深 72mm。
    TEST_CHECK(geo_ok(72.0, 127.0, 180.0));
    TEST_CHECK(!geo_ok(72.5, 127.0, 180.0));
    // 底盘投影区外（收回读数在包络内）：最深 170mm。
    TEST_CHECK(geo_ok(170.0, 120.0, 180.0));
    TEST_CHECK(!geo_ok(170.5, 120.0, 180.0));
    // 包络只在"臂已降到底盘高度以下"（lower>72mm）才适用：低位 65mm + 超包络读数仍放行
    // （车载物料盘取料构型），但 100mm + 超包络读数被拒。
    TEST_CHECK(geo_ok(65.0, 150.0, 180.0));
    TEST_CHECK(!geo_ok(100.0, 150.0, 180.0));

    // ── 5) 扫掠区间：取区间内最紧点（固定半径扫弧的安全判据）──
    // 区间 170..180 的最紧包络 = 121.39（170° 实测点）。
    TEST_CHECK(ctrl_sweep_geometry_ok(100.0f, 121.0f, 170.0f, 180.0f, nullptr));
    TEST_CHECK(!ctrl_sweep_geometry_ok(100.0f, 122.0f, 170.0f, 180.0f, nullptr));
    // 区间 90..115：最紧点 36.09（115°）。
    TEST_CHECK(ctrl_sweep_geometry_ok(100.0f, 36.0f, 90.0f, 115.0f, nullptr));
    TEST_CHECK(!ctrl_sweep_geometry_ok(100.0f, 37.0f, 90.0f, 115.0f, nullptr));
    // 区间与实测包络无交集（0..50°）：只做深度分档，59mm 放行、100mm 拒绝。
    TEST_CHECK(ctrl_sweep_geometry_ok(59.0f, 0.0f, 0.0f, 50.0f, nullptr));
    TEST_CHECK(!ctrl_sweep_geometry_ok(100.0f, 0.0f, 0.0f, 50.0f, nullptr));
    // hi<lo（反向区间）：包络判定退回"只做深度分档"（区间无有效性，不发明新判据），
    // 行为与"与实测区间无交集"一致：60mm 放行、100mm 拒绝。
    TEST_CHECK(ctrl_sweep_geometry_ok(60.0f, 0.0f, 50.0f, 40.0f, nullptr));
    TEST_CHECK(!ctrl_sweep_geometry_ok(100.0f, 0.0f, 50.0f, 40.0f, nullptr));
    // NaN 参数拒绝（判不了 ⇒ 不放行）
    TEST_CHECK(!ctrl_sweep_geometry_ok(NAN, 0.0f, 170.0f, 180.0f, nullptr));

    // ── 6) 半径 ↔ 伸缩读数（ring_geom.h 唯一换算点）──
    // R = R0 − (SCALE·d + OFFSET)：d 是收回读数，d 增大 ⇒ R 减小。
    TEST_CHECK_NEAR(ARM_VIS_R0_MM - ARM_RING_D_OFFSET_MM, ring_radius_mm(0.0f), 1e-4);
    TEST_CHECK_NEAR(237.4, ring_radius_mm(44.09f), 0.02);
    TEST_CHECK_NEAR(186.2, ring_radius_mm(100.66f), 0.02);
    // 严格互逆：任意半径 → 读数 → 半径，误差 < 1e-4mm。
    for (float R : { 282.0f, 237.4f, 186.2f, 150.0f, 40.0f }) {
        const float d = ring_d_of_radius_mm(R);
        TEST_CHECK_NEAR(R, ring_radius_mm(d), 1e-4);
    }
    // 标定口径反查：环3/环2 的标称读数。
    TEST_CHECK_NEAR(44.09, ring_d_of_radius_mm(ARM_RING3_EXPECT_R_MM), 0.02);
    TEST_CHECK_NEAR(100.66, ring_d_of_radius_mm(ARM_RING2_EXPECT_R_MM), 0.02);
    // px/mm 纵向增益：kd = 1/(OD/w) = w/OD；非法 w 必须返回 0（调用方按无效处理）。
    TEST_CHECK_NEAR(1.0, ring_kd_px_per_mm(ARM_RING_OD_MM), 1e-4);
    TEST_CHECK_NEAR(2.0, ring_kd_px_per_mm(2.0f * ARM_RING_OD_MM), 1e-4);
    TEST_CHECK(ring_kd_px_per_mm(0.0f) == 0.0f);
    TEST_CHECK(ring_kd_px_per_mm(1.0f) == 0.0f);
    // 观测半径：v=0 ⇒ 就是当前读数的半径；v>0（框在下方）⇒ 需要更大读数 ⇒ R 更小。
    const float d_now = 44.09f;
    const float w = 219.77f;
    TEST_CHECK_NEAR(ring_radius_mm(d_now), ring_radius_observed_mm(d_now, 0.0f, w), 1e-3);
    TEST_CHECK(ring_radius_observed_mm(d_now, 10.0f, w) < ring_radius_mm(d_now));
    TEST_CHECK(ring_radius_observed_mm(d_now, -10.0f, w) > ring_radius_mm(d_now));
    TEST_CHECK(ring_radius_observed_mm(d_now, 10.0f, 0.0f) == 0.0f);   // w 非法 ⇒ 无法估算

    // ── 7) 环间距锚定（口径单一来源）──
    // 环2 期望半径 = 环3 实测半径 − 环间距（零点漂移对差值无影响）；标定常量必须自洽。
    TEST_CHECK_NEAR(ARM_RING_SPACING_MM,
                    ARM_RING3_EXPECT_R_MM - ARM_RING2_EXPECT_R_MM, 1e-4);
    // 环心距（三环等距 150mm）与环外径/间距是两个独立几何量，不许混用。
    TEST_CHECK_NEAR(150.0, ARM_RING_PITCH_MM, 1e-4);
    TEST_CHECK_NEAR(95.0, ARM_RING_OD_MM, 1e-4);

    return arm_host_finish("test_arm_geometry", g_fail);
}
#include "manip/arm/vision_servo/vision_servo.h"

#include <cmath>
#include <cstdio>

static int g_fail = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); ++g_fail; } } while (0)
static bool near(float a, float b, float eps = 0.001f) { return std::fabs(a-b) <= eps; }

int main() {
    {
        const float u[3] = {1.0f, 2.0f, 3.0f};
        const float v[3] = {4.0f, 4.0f, 4.0f};
        arm_vs_window_t w;
        CHECK(arm_vs_window_stats(u, v, 3, &w));
        CHECK(near(w.mean_u, 2.0f) && near(w.mean_v, 4.0f));
        CHECK(near(w.sigma_u, std::sqrt(2.0f/3.0f)) && near(w.sigma_v, 0.0f));
        CHECK(arm_vs_window_ok(w.mean_u, w.mean_v, w.sigma_u, w.sigma_v, 2, 4, 1));
        CHECK(!arm_vs_window_ok(w.mean_u, w.mean_v, w.sigma_u, w.sigma_v, 1, 4, 1));
        CHECK(!arm_vs_window_stats(nullptr, v, 3, &w));
        CHECK(!arm_vs_window_stats(u, v, 0, &w));
    }
    CHECK(near(arm_vs_kpsi_by_width(4.66f, 148.0f, 148.0f), 4.66f));
    CHECK(arm_vs_kpsi_by_width(4.66f, 0.0f, 148.0f) == 0.0f);
    CHECK(arm_vs_kpsi_by_width(4.66f, NAN, 148.0f) == 0.0f);

    arm_vs_control_t c;
    arm_vs_control_reset(&c, 2.70f);
    // 三环与原料共用同一个“当前位姿 + 残余”估计器，不附带实际对齐含义。
    float est_psi = 0.0f, est_d = 0.0f;
    CHECK(arm_vs_estimate_pose(180.0f, 65.0f, 20.0f, -10.0f, 4.0f, 2.0f,
                               0.0f, 120.0f, &est_psi, &est_d));
    CHECK(near(est_psi, 175.0f) && near(est_d, 60.0f));
    CHECK(arm_vs_estimate_pose(180.0f, 119.0f, 0.0f, 10.0f, 4.0f, 2.0f,
                               0.0f, 120.0f, &est_psi, &est_d));
    CHECK(near(est_d, 120.0f));
    CHECK(!arm_vs_estimate_pose(180.0f, 65.0f, 20.0f, -10.0f, 0.0f, 2.0f,
                                0.0f, 120.0f, &est_psi, &est_d));

    CHECK(near(arm_vs_kd(&c, 1.40f), 2.70f));
    CHECK(near(arm_vs_coarse_kpsi(&c, 4.0f), 4.0f));
    const float model_step = arm_vs_coarse_rotation_step(&c, 40.0f, 4.0f);
    CHECK(model_step < 0.0f);
    CHECK(near(model_step, -ARM_VIS_COARSE_DAMP * ARM_VIS_COARSE_MAX_PX / 4.0f));

    // 正 Δψ 使 err_u 增大：有效割线被采信，实测阻尼替代模型阻尼。
    arm_vs_learn_coarse(&c, 40.0f, 180.0f, 65.0f, 44.0f, 181.0f, 65.0f);
    CHECK(near(c.coarse_gain, 4.0f));
    CHECK(near(arm_vs_coarse_rotation_step(&c, 40.0f, 4.0f),
               model_step / ARM_VIS_COARSE_DAMP * ARM_VS_COARSE_DAMP_MEASURED));
    // 伸缩耦合、过小角增量和非法斜率均不得污染已学增益。
    arm_vs_learn_coarse(&c, 44.0f, 181.0f, 65.0f, 60.0f, 182.0f, 70.0f);
    arm_vs_learn_coarse(&c, 44.0f, 181.0f, 65.0f, 44.1f, 181.1f, 65.0f);
    arm_vs_learn_coarse(&c, 44.0f, 181.0f, 65.0f, 40.0f, 182.0f, 65.0f);
    CHECK(near(c.coarse_gain, 4.0f));

    arm_vs_observe_fine(&c, 100.0f, 65.0f);
    arm_vs_observe_fine(&c, 97.0f, 66.0f);
    CHECK(near(c.kd_est, 2.79f));
    arm_vs_observe_fine(&c, 97.0f, 66.1f); // 位移不足：只移动上一窗锚点，不更新估计
    CHECK(near(c.kd_est, 2.79f));
    arm_vs_control_reset(&c, 1.40f);
    CHECK(!c.kd_have_prev && near(c.kd_est, 1.40f));

    CHECK(arm_vs_fine_rotation_step(0.0f, 4.66f) == 0.0f);
    CHECK(arm_vs_fine_rotation_step(20.0f, 4.66f) < 0.0f);
    CHECK(arm_vs_fine_rotation_step(-20.0f, 4.66f) > 0.0f);
    CHECK(near(arm_vs_fine_rotation_step(10000.0f, 4.66f),
               -ARM_VIS_FINE_CONT_STEP_MAX_DEG));

    // 生产配置必须让“动作门以上、大残差门以下”的阻尼分支真实可达。
    CHECK(ARM_VIS_FINE_V_BIG_PX > ARM_VIS_FINE_V_ACT_PX);
    const float small_v = ARM_VIS_FINE_V_ACT_PX + 1.0f;
    const float large_v = ARM_VIS_FINE_V_BIG_PX + 1.0f;
    const arm_vs_pulse_t small = arm_vs_extension_pulse(small_v, 2.0f, false);
    const arm_vs_pulse_t large = arm_vs_extension_pulse(large_v, 2.0f, false);
    CHECK(near(small.signed_distance_mm, ARM_VIS_FINE_D_DAMP * small_v / 2.0f));
    CHECK(near(large.signed_distance_mm, ARM_VIS_FINE_D_DAMP_BIG * large_v / 2.0f));
    CHECK(small.speed_mm_s >= ARM_VIS_FINE_D_MM_S_MIN && small.speed_mm_s <= ARM_VIS_FINE_D_MM_S);
    CHECK(small.duration_ms >= ARM_VIS_FINE_D_PULSE_MS && small.duration_ms <= ARM_VIS_FINE_D_PULSE_MAX_MS);
    CHECK(arm_vs_extension_pulse(-10.0f, 2.0f, true).signed_distance_mm < 0.0f);
    CHECK(arm_vs_extension_pulse(0.0f, 2.0f, false).duration_ms == 0);
    CHECK(arm_vs_extension_pulse(10.0f, 0.0f, false).duration_ms == 0);

    // 小残差动作门：同一公共脉冲实现必须走小残差阻尼，且大残差门=2×动作门。
    const arm_vs_pulse_t raw_small = arm_vs_extension_pulse_cfg(3.0f, 2.0f, 2.0f, 0.0f);
    const arm_vs_pulse_t raw_large = arm_vs_extension_pulse_cfg(5.0f, 2.0f, 2.0f, 0.0f);
    CHECK(near(raw_small.signed_distance_mm, ARM_VIS_FINE_D_DAMP * 3.0f / 2.0f));
    CHECK(near(raw_large.signed_distance_mm, ARM_VIS_FINE_D_DAMP_BIG * 5.0f / 2.0f));
    CHECK(arm_vs_extension_pulse_cfg(3.0f, 2.0f, 0.0f, 0.0f).duration_ms == 0);

    if (g_fail == 0) { std::printf("test_arm_vision_servo: PASS\n"); return 0; }
    std::printf("test_arm_vision_servo: %d failure(s)\n", g_fail);
    return 1;
}

// 主机回归 6/7：KF 基础设施（真实 src/est/Chassis_KF.cpp；白盒 #include 以复用静态矩阵工具）
// 纯逻辑模块：本测试不引入 Arduino/FreeRTOS 桩，直接 g++ 编译（证明无嵌入式依赖）。
// 覆盖：解析对照（直线/90°转/转弯后直行）、F 的 π/180 因子、P 对称正定/trace 单调、
//       mask 语义与创新诊断索引、bias 可观测性（有/无航向量测对照）、
//       NEES Monte-Carlo 一致性、PlanBound（零 Q/3σ 随 Q 单调/U 形/名义路程/非法计划）。
// 容差来源：解析式对照用 1e-3~1e-4 相对误差（float32）；MC 用 0.2（≈8 倍朴素标准误）。
#include <cstdio>
#include <cmath>
#include <cstring>
#include <vector>
#include <random>
#include <algorithm>

#include "../../src/est/Chassis_KF.cpp"

static int g_fail = 0;
#define CHECK(cond) do { if (!(cond)) { \
    std::fprintf(stderr, "FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); ++g_fail; } } while (0)
#define CHECK_NEAR(a, b, tol) do { const double _a = (a), _b = (b), _t = (tol); \
    if (!(std::fabs(_a - _b) <= _t)) { std::fprintf(stderr, \
        "FAIL %s:%d  |%s - %s| = |%.9f - %.9f| > %g\n", \
        __FILE__, __LINE__, #a, #b, _a, _b, _t); ++g_fail; } } while (0)

static const double DEG2RAD = 3.14159265358979323846 / 180.0;

static chassis_kf_params_t zero_params(void) {
    chassis_kf_params_t p;
    std::memset(&p, 0, sizeof p);
    return p;
}

static chassis_kf_params_t make_params(float q_odom, float q_head, float q_scale, float q_bias,
                                       float r_xy, float r_h,
                                       float p0_xy, float p0_h, float p0_b) {
    chassis_kf_params_t p;
    p.q_odom_mm2_per_mm = q_odom;
    p.q_heading_deg2_per_s = q_head;
    p.q_scale = q_scale;
    p.q_bias_dps2_per_s = q_bias;
    p.r_station_xy_mm2 = r_xy;
    p.r_station_heading_deg2 = r_h;
    p.p0_xy_mm2 = p0_xy;
    p.p0_heading_deg2 = p0_h;
    p.p0_bias_dps2 = p0_b;
    return p;
}

// 测试侧独立实现的 4×4 Cholesky（不复用被测代码）：只判 SPD。
static bool chol4_spd(const float P[4][4]) {
    double L[4][4] = {{0}};
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j <= i; ++j) {
            double sum = (double)P[i][j];
            for (int k = 0; k < j; ++k) sum -= L[i][k] * L[j][k];
            if (i == j) {
                if (!(sum > 0.0) || !std::isfinite(sum)) return false;
                L[i][i] = std::sqrt(sum);
            } else {
                if (!(L[j][j] > 0.0)) return false;
                L[i][j] = sum / L[j][j];
            }
        }
    }
    return true;
}

static double max_sym_err(const float P[4][4]) {
    double m = 0.0;
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
            m = std::fmax(m, std::fabs((double)P[i][j] - (double)P[j][i]));
    return m;
}

static float trace4(const float P[4][4]) {
    return P[0][0] + P[1][1] + P[2][2] + P[3][3];
}

// ══ 1) 预测：直线解析对照（状态 + 关键协方差项手算）══════════════════════
static void test_predict_straight_analytic(void) {
    chassis_kf_params_t p = make_params(0, 0, 0, 0, 0, 0, 100.0f, 4.0f, 1.0f);
    chassis_kf_t kf;
    Chassis_KF_Init(&kf, &p);
    Chassis_KF_Predict(&kf, 100.0f, 0.0f, 0.0f, 0.1f);

    CHECK_NEAR(kf.x[0], 100.0, 1e-3);
    CHECK_NEAR(kf.x[1], 0.0, 1e-6);
    CHECK_NEAR(kf.x[2], 0.0, 1e-6);
    CHECK(kf.n_predict == 1);

    // F[1][2]=fx·π/180=1.7453293；P11 = 100 + F12²·P22 = 112.1847
    const double f12 = 100.0 * DEG2RAD;
    CHECK_NEAR(kf.P[0][0], 100.0, 1e-3);
    CHECK_NEAR(kf.P[1][1], 100.0 + f12 * f12 * 4.0, 1e-2);
    CHECK_NEAR(kf.P[1][2], f12 * 4.0, 1e-3);
    CHECK_NEAR(kf.P[2][3], -0.1 * 1.0, 1e-6);          // ∂θ/∂bias = -dt
    CHECK_NEAR(kf.P[3][3], 1.0, 1e-6);
    CHECK(max_sym_err(kf.P) < 1e-6);
    CHECK(chol4_spd(kf.P));

    // Q 手算：q_scale=0.01、dh=0.5° ⇒ Qθθ += (0.005)²=2.5e-5；q_head·dt=0.01·0.5=0.005
    chassis_kf_params_t q = make_params(0.0004f, 0.01f, 0.01f, 1e-4f, 25, 0.25f, 100, 4, 1);
    chassis_kf_t k2;
    Chassis_KF_Init(&k2, &q);
    const float p22_before = k2.P[2][2];
    Chassis_KF_Predict(&k2, 0.0f, 0.0f, 5.0f, 0.1f);   // dh = 0.5°
    // 手算：P22⁻ = F22²·P22 + F23²·P33 + Qθθ = P22 + dt²·P33 + q_head·dt + (dh·q_scale)²
    const float dh = 0.5f;
    const float qh = 0.1f * 0.1f * p.p0_bias_dps2 + q.q_heading_deg2_per_s * 0.1f +
                     (dh * q.q_scale) * (dh * q.q_scale);
    // 容差 1e-6：float32 在 P22≈4 处 ulp≈4.8e-7，手算与实现各一次舍入
    CHECK_NEAR(k2.P[2][2] - p22_before, qh, 1e-6);
    CHECK_NEAR(k2.P[2][3], -0.1f * 1.0f, 1e-7);             // F23·P33 = -dt·Pbb
    CHECK_NEAR(k2.P[3][3], 1.0 + q.q_bias_dps2_per_s * 0.1, 1e-7);
}

// ══ 2) 90° 原地转 + 转弯后直行（与 Map.cpp 积分口径一致）══════════════════
static void test_turn_then_straight_map_consistency(void) {
    chassis_kf_params_t z = zero_params();
    chassis_kf_t kf;
    Chassis_KF_Init(&kf, &z);

    Chassis_KF_Predict(&kf, 0.0f, 0.0f, 90.0f, 1.0f);   // 原地转 90°（heading 0→90）
    CHECK_NEAR(kf.x[2], 90.0, 1e-5);
    CHECK_NEAR(kf.x[0], 0.0, 1e-6);
    CHECK_NEAR(kf.x[1], 0.0, 1e-6);

    Chassis_KF_Predict(&kf, 100.0f, 0.0f, 0.0f, 1.0f);  // heading 90=south：车头前 = 场地 +y
    CHECK_NEAR(kf.x[0], 0.0, 1e-3);
    CHECK_NEAR(kf.x[1], 100.0, 1e-3);

    // 带 bias=5dps：rate=0、dt=1 ⇒ heading 90→85；下一段用 85° 方向积分
    kf.x[3] = 5.0f;
    Chassis_KF_Predict(&kf, 0.0f, 0.0f, 0.0f, 1.0f);
    CHECK_NEAR(kf.x[2], 85.0, 1e-4);
    Chassis_KF_Predict(&kf, 100.0f, 0.0f, 0.0f, 1.0f);
    CHECK_NEAR(kf.x[0], 100.0 * std::cos(85.0 * DEG2RAD), 1e-2);
    CHECK_NEAR(kf.x[1], 100.0 + 100.0 * std::sin(85.0 * DEG2RAD), 1e-2);

    // 车体左移 dy_l>0 在 heading=0 时应走场地 -y（Map 同口径：fy = dx·sinh − dy·cosh）
    chassis_kf_t k3;
    Chassis_KF_Init(&k3, &z);
    Chassis_KF_Predict(&k3, 0.0f, 50.0f, 0.0f, 1.0f);
    CHECK_NEAR(k3.x[0], 0.0, 1e-6);
    CHECK_NEAR(k3.x[1], -50.0, 1e-4);
}

// ══ 3) π/180 因子：1° 航向标准差 × 1m 行程 = 17.45mm（漏因子会低估 ~3283 倍）══
static void test_jacobian_pi_over_180(void) {
    chassis_kf_params_t p = make_params(0, 0, 0, 0, 0, 0, 0, 1.0f, 0);   // heading 1σ=1°
    chassis_kf_t kf;
    Chassis_KF_Init(&kf, &p);
    Chassis_KF_Predict(&kf, 1000.0f, 0.0f, 0.0f, 0.1f);
    const double expected = 1000.0 * DEG2RAD;   // F[1][2]
    CHECK_NEAR(kf.P[1][1], expected * expected, 1e-2);
    CHECK_NEAR(std::sqrt((double)kf.P[1][1]), 17.4533, 0.01);
}

// ══ 4) bias 可观测性：有航向量测收敛 / 无航向量测不收敛（不可观测）════════
static void test_bias_observability(void) {
    chassis_kf_params_t p = make_params(0, 0, 0, 0, 25.0f, 0.25f, 1.0f, 1.0f, 1.0f);
    const float b_true = 2.0f;
    const float dt = 0.1f;

    // 有航向量测：每 10 拍一次 heading 绝对量测（mask=H）
    chassis_kf_t kf;
    Chassis_KF_Init(&kf, &p);
    float h_true = 0.0f;
    for (int cyc = 0; cyc < 80; ++cyc) {
        for (int k = 0; k < 10; ++k) {
            Chassis_KF_Predict(&kf, 0.0f, 0.0f, 0.0f, dt);   // rate_meas=0
            h_true += (0.0f - b_true) * dt;                  // 真航向按 -bias 漂
        }
        CHECK(Chassis_KF_UpdateStation(&kf, 0.0f, 0.0f, h_true, CHASSIS_KF_M_H));
    }
    CHECK_NEAR(kf.x[3], b_true, 0.05);                       // bias 估计收敛到 2dps±0.05
    CHECK_NEAR(kf.x[2], h_true, 0.3);

    // 无航向量测（只有位置 X 量测、车不动）：bias 不可观测，估计保持 0，航向持续漂
    chassis_kf_t k2;
    Chassis_KF_Init(&k2, &p);
    float h2_true = 0.0f;
    for (int cyc = 0; cyc < 80; ++cyc) {
        for (int k = 0; k < 10; ++k) {
            Chassis_KF_Predict(&k2, 0.0f, 0.0f, 0.0f, dt);
            h2_true += (0.0f - b_true) * dt;
        }
        CHECK(Chassis_KF_UpdateStation(&k2, 0.0f, 0.0f, 0.0f, CHASSIS_KF_M_X));
    }
    CHECK_NEAR(k2.x[3], 0.0, 1e-6);                          // 不可观测：bias 不动
    CHECK(std::fabs(k2.x[2] - h2_true) > 50.0f);             // 航向估计与真值越漂越远
}

// ══ 5) mask 语义 + 创新诊断索引 ══════════════════════════════════════════
static void test_mask_and_innovation(void) {
    chassis_kf_params_t p = make_params(0, 0, 0, 0, 25.0f, 0.25f, 100.0f, 4.0f, 1.0f);
    chassis_kf_t kf;
    Chassis_KF_Init(&kf, &p);
    Chassis_KF_Reset(&kf, 10.0f, 20.0f, 30.0f);
    CHECK_NEAR(kf.x[2], 30.0, 1e-6);   // Reset 里 wrap180

    // 仅 X：x 被拉向观测，y/heading/bias 不变（初始 P 对角 ⇒ 交叉增益 0）
    CHECK(Chassis_KF_UpdateStation(&kf, 15.0f, 0.0f, 0.0f, CHASSIS_KF_M_X));
    CHECK(kf.x[0] > 10.0f && kf.x[0] < 15.0f);
    CHECK_NEAR(kf.x[1], 20.0, 1e-6);
    CHECK_NEAR(kf.x[2], 30.0, 1e-6);
    CHECK_NEAR(kf.x[3], 0.0, 1e-6);

    // 仅 heading 更新 + 创新诊断索引：innovation[2]=wrap(40-30)=10，其余分量为 0；
    // S[2][2] = P22_prior + R_H = 4 + 0.25（前提 P22 尚未被改过）。
    const float p22_before = kf.P[2][2];
    CHECK(Chassis_KF_UpdateStation(&kf, 0.0f, 0.0f, 40.0f, CHASSIS_KF_M_H));
    // 手算：K = P22/(P22+R) = 4/4.25；x2⁺ = 30 + K·10 = 39.4118（KF 不完全信任观测）
    const float k_hand = p22_before / (p22_before + 0.25f);
    CHECK_NEAR(kf.x[2], 30.0f + k_hand * 10.0f, 1e-3);
    float z[3], S[3][3];
    CHECK(Chassis_KF_LastInnovation(&kf, z, S));
    CHECK_NEAR(z[0], 0.0, 1e-6);
    CHECK_NEAR(z[1], 0.0, 1e-6);
    CHECK_NEAR(z[2], 10.0, 1e-4);
    CHECK_NEAR(S[2][2], p22_before + 0.25f, 1e-4);
    CHECK_NEAR(S[0][0], 0.0, 1e-6);
    CHECK_NEAR(S[0][2], 0.0, 1e-6);
    CHECK(kf.innovation_mask == CHASSIS_KF_M_H);

    // mask=0 / 非法位：返回 false 且状态与协方差完全不变、诊断作废
    chassis_kf_t before = kf;
    CHECK(!Chassis_KF_UpdateStation(&kf, 1.0f, 2.0f, 3.0f, 0));
    CHECK(!Chassis_KF_UpdateStation(&kf, 1.0f, 2.0f, 3.0f, 0x80));
    CHECK(std::memcmp(&before.x, &kf.x, sizeof kf.x) == 0);
    CHECK(std::memcmp(&before.P, &kf.P, sizeof kf.P) == 0);
    CHECK(!kf.innovation_valid);
    CHECK(!Chassis_KF_LastInnovation(&kf, z, S));

    // S 奇异（P=0 且 R=0 ⇒ S=0）：Cholesky 失败 → 返回 false、状态/协方差不变、诊断作废。
    // 这覆盖"数值退化"分支：调用方如实报"未更新"，不产生伪造更新。
    chassis_kf_t kz;
    chassis_kf_params_t pz = zero_params();
    Chassis_KF_Init(&kz, &pz);
    kz.x[0] = 5.0f;
    kz.x[1] = 6.0f;
    kz.x[2] = 7.0f;
    chassis_kf_t kz_before = kz;
    CHECK(!Chassis_KF_UpdateStation(&kz, 1.0f, 2.0f, 3.0f, CHASSIS_KF_M_X));
    CHECK(std::memcmp(&kz_before.x, &kz.x, sizeof kz.x) == 0);
    CHECK(std::memcmp(&kz_before.P, &kz.P, sizeof kz.P) == 0);
    CHECK(!kz.innovation_valid);
    // 退化 P 的 NEES 返回 NAN（不允许悄悄给 0/大数）
    CHECK(std::isnan(Chassis_KF_NEES(&kz, 1.0f, 2.0f, 3.0f)));

    // heading 残差 wrap：观测 170°、估计 -170° ⇒ ν = wrap(340°) = -20°
    chassis_kf_t k3;
    Chassis_KF_Init(&k3, &p);
    Chassis_KF_Reset(&k3, 0, 0, -170.0f);
    CHECK(Chassis_KF_UpdateStation(&k3, 0, 0, 170.0f, CHASSIS_KF_M_H));
    CHECK(Chassis_KF_LastInnovation(&k3, z, S));
    CHECK_NEAR(z[2], -20.0, 1e-3);
}

// ══ 6) 协方差健康：对称正定、预测 trace 增、更新 trace 减（200 拍 + 定期量测）══
static void test_covariance_health(void) {
    chassis_kf_params_t p = chassis_kf_params_t();
    std::memset(&p, 0, sizeof p);
    p = Chassis_KF_DefaultParams();      // 占位初值（只用于数值健康检查，不作判据）
    chassis_kf_t kf;
    Chassis_KF_Init(&kf, &p);
    bool all_spd = true;
    bool predict_grows = true;
    bool update_shrinks = true;
    for (int i = 0; i < 200; ++i) {
        const float t_before = trace4(kf.P);
        Chassis_KF_Predict(&kf, 5.0f, 2.0f, 1.5f, 0.02f);
        if (!(trace4(kf.P) > t_before)) predict_grows = false;
        if ((i + 1) % 10 == 0) {
            const float t_upd = trace4(kf.P);
            CHECK(Chassis_KF_UpdateStation(&kf, kf.x[0] + 2.0f, kf.x[1] - 2.0f,
                                           kf.x[2] + 0.3f,
                                           CHASSIS_KF_M_X | CHASSIS_KF_M_Y | CHASSIS_KF_M_H));
            if (!(trace4(kf.P) < t_upd)) update_shrinks = false;
        }
        if (max_sym_err(kf.P) > 1e-5 || !chol4_spd(kf.P)) all_spd = false;
    }
    CHECK(all_spd);
    CHECK(predict_grows);
    CHECK(update_shrinks);
    std::printf("  cov: trace=%.4f sym_err=%.2e SPD=%d\n", (double)trace4(kf.P),
                max_sym_err(kf.P), (int)all_spd);
}

// ══ 7) NEES Monte-Carlo 一致性（无偏模型 ⇒ mean(NEES)≈3，3 自由度 χ²）══════
static void test_nees_monte_carlo(void) {
    chassis_kf_params_t p = make_params(4.0e-4f, 0.01f, 0.0f, 1.0e-4f,
                                        25.0f, 0.25f, 100.0f, 1.0f, 0.01f);
    const float dt = 0.02f, dx = 5.0f, rate = 1.0f;
    const int N_RUN = 500, T = 20;
    std::mt19937 rng(20261021u);
    std::normal_distribution<double> nd(0.0, 1.0);
    double sum_nees = 0.0;
    int n_valid = 0;
    for (int run = 0; run < N_RUN; ++run) {
        chassis_kf_t kf;
        Chassis_KF_Init(&kf, &p);
        double x = std::sqrt((double)p.p0_xy_mm2) * nd(rng);
        double y = std::sqrt((double)p.p0_xy_mm2) * nd(rng);
        double h = std::sqrt((double)p.p0_heading_deg2) * nd(rng);
        double b = std::sqrt((double)p.p0_bias_dps2) * nd(rng);
        const double q_xy_step = (double)p.q_odom_mm2_per_mm * std::sqrt((double)dx * dx);
        const double q_h_step = (double)p.q_heading_deg2_per_s * dt;
        const double q_b_step = (double)p.q_bias_dps2_per_s * dt;
        for (int k = 0; k < T; ++k) {
            const double h_prior = h;
            const double dh_true = (rate - b) * dt;
            h += dh_true + std::sqrt(q_h_step) * nd(rng);
            b += std::sqrt(q_b_step) * nd(rng);
            x += dx * std::cos(h_prior * DEG2RAD) + std::sqrt(q_xy_step) * nd(rng);
            y += dx * std::sin(h_prior * DEG2RAD) + std::sqrt(q_xy_step) * nd(rng);
            Chassis_KF_Predict(&kf, dx, 0.0f, rate, dt);
            const float nees = Chassis_KF_NEES(&kf, (float)x, (float)y, (float)h);
            if (std::isfinite(nees)) { sum_nees += nees; ++n_valid; }
        }
    }
    CHECK(n_valid == N_RUN * T);
    const double mean = (n_valid > 0) ? sum_nees / n_valid : -1.0;
    std::printf("  NEES: mean=%.3f over M=%d samples (χ²(3) mean=3, 区间 [2.8,3.2])\n",
                mean, n_valid);
    CHECK(mean > 2.8 && mean < 3.2);
}

// ══ 8) PlanBound：零 Q=3√p0、3σ 随 Q 单调、U 形 max≥end、名义路程一致 ══════
static chassis_path_t build_plan(const std::vector<chassis_wp_t> &wps, float speed,
                                 float sx, float sy, float sh) {
    chassis_path_t plan;
    const bool ok = Chassis_Path_Build(&plan, wps.data(), (uint8_t)wps.size(), speed,
                                       sx, sy, sh);
    CHECK(ok);
    return plan;
}

static void test_plan_bound(void) {
    std::vector<chassis_wp_t> straight = {{1000.0f, 0.0f}};
    chassis_path_t plan = build_plan(straight, 600.0f, 0, 0, 0);

    // 零 Q + 零 heading/bias 不确定度 ⇒ 位置 3σ 恒 = 3√p0 = 30mm；名义路程 = 1000mm
    chassis_kf_params_t pz = make_params(0, 0, 0, 0, 25, 0.25f, 100.0f, 0, 0);
    chassis_kf_bound_t b;
    CHECK(Chassis_KF_PlanBound(&plan, &pz, &b));
    CHECK_NEAR(b.nominal_dist_mm, 1000.0, 0.5);
    CHECK_NEAR(b.end_sigma3_along_mm, 30.0, 1e-3);
    CHECK_NEAR(b.end_sigma3_cross_mm, 30.0, 1e-3);
    CHECK_NEAR(b.max_sigma3_cross_mm, 30.0, 1e-3);

    // 3σ 随 Q 单调（q_odom：0 → 小 → 默认 → 大）
    float prev_cross = -1.0f, prev_along = -1.0f;
    const float qs[4] = {0.0f, 1.0e-5f, 4.0e-4f, 4.0e-3f};
    for (int i = 0; i < 4; ++i) {
        chassis_kf_params_t pq = make_params(qs[i], 0.01f, 0.01f, 1e-4f,
                                            25, 0.25f, 100.0f, 1.0f, 0.01f);
        chassis_kf_bound_t bq;
        CHECK(Chassis_KF_PlanBound(&plan, &pq, &bq));
        if (i > 0 && qs[i] > qs[i - 1]) {
            CHECK(bq.end_sigma3_cross_mm > prev_cross);
            CHECK(bq.end_sigma3_along_mm > prev_along);
        }
        prev_cross = bq.end_sigma3_cross_mm;
        prev_along = bq.end_sigma3_along_mm;
        std::printf("  PlanBound q_odom=%.0e: cross3σ=%.2fmm along3σ=%.2fmm dist=%.1fmm\n",
                    (double)qs[i], (double)bq.end_sigma3_cross_mm,
                    (double)bq.end_sigma3_along_mm, (double)bq.nominal_dist_mm);
    }

    // 名义路程与 Chassis_Path 速度积分一致（1ms 独立数值积分）
    {
        chassis_kf_params_t pd = Chassis_KF_DefaultParams();
        chassis_kf_bound_t bd;
        CHECK(Chassis_KF_PlanBound(&plan, &pd, &bd));
        double dist = 0.0;
        for (float t = 0.0f; t < plan.total_s; t += 0.001f) {
            chassis_path_out_t o;
            Chassis_Path_At(&plan, t, &o);
            dist += std::hypot((double)o.vx_field_mm_s, (double)o.vy_field_mm_s) * 0.001;
        }
        CHECK_NEAR(bd.nominal_dist_mm, dist, 0.5);
        std::printf("  PlanBound default params: dist=%.1f (1ms integral %.1f) cross3σ=%.2fmm\n",
                    (double)bd.nominal_dist_mm, dist, (double)bd.end_sigma3_cross_mm);
    }

    // U 形腿（两个 90° 圆弧）：全程最大横向 3σ ≥ 腿末横向 3σ
    std::vector<chassis_wp_t> u = {{300.0f, 0.0f}, {300.0f, 400.0f}, {0.0f, 400.0f}};
    chassis_path_t up = build_plan(u, 600.0f, 0, 0, 0);
    chassis_kf_params_t pu = make_params(4.0e-4f, 0.01f, 0.01f, 1e-4f,
                                         25, 0.25f, 100.0f, 1.0f, 0.01f);
    chassis_kf_bound_t bu;
    CHECK(Chassis_KF_PlanBound(&up, &pu, &bu));
    CHECK(bu.max_sigma3_cross_mm >= bu.end_sigma3_cross_mm);
    std::printf("  PlanBound U-leg: max_cross=%.2fmm end_cross=%.2fmm\n",
                (double)bu.max_sigma3_cross_mm, (double)bu.end_sigma3_cross_mm);

    // 非法计划：未编译 / 空指针 / 零时长 ⇒ false
    chassis_path_t unbuilt;
    std::memset(&unbuilt, 0, sizeof unbuilt);
    chassis_kf_bound_t bo;
    CHECK(!Chassis_KF_PlanBound(&unbuilt, &pz, &bo));
    CHECK(!Chassis_KF_PlanBound(&plan, &pz, nullptr));
    CHECK(!Chassis_KF_PlanBound(nullptr, &pz, &bo));

    // params=NULL ⇒ 用 Config 占位默认（离线工具便利）
    chassis_kf_bound_t bdef;
    CHECK(Chassis_KF_PlanBound(&plan, nullptr, &bdef));
    CHECK(bdef.nominal_dist_mm > 900.0f);
}

// ══ 9) 生命周期/参数/无全局状态 ═════════════════════════════════════════════
static void test_lifecycle_and_isolation(void) {
    chassis_kf_params_t p = make_params(4e-4f, 0.01f, 0.01f, 1e-4f, 25, 0.25f, 100, 1, 0.01f);
    chassis_kf_t a, b;
    Chassis_KF_Init(&a, &p);
    Chassis_KF_Init(&b, &p);
    CHECK_NEAR(Chassis_KF_DefaultParams().q_odom_mm2_per_mm, KF_Q_ODOM_MM2_PER_MM, 1e-9);

    Chassis_KF_Reset(&a, 1.0f, 2.0f, 270.0f);    // 270 归一到 -90
    CHECK_NEAR(a.x[2], -90.0, 1e-6);
    CHECK_NEAR(a.P[0][0], 100.0, 1e-6);          // P 回 P0
    CHECK_NEAR(a.P[3][3], 0.01, 1e-9);
    a.n_predict = 7;
    Chassis_KF_Reset(&a, 0, 0, 0);
    CHECK(a.n_predict == 7);                     // 诊断计数不随重锚清零（头文件契约定）

    // 预测不推进 dt<=0；两实例互不影响（无全局状态）
    const chassis_kf_t b_snapshot = b;
    a.x[3] = 3.0f;
    Chassis_KF_Predict(&a, 10.0f, 0.0f, 0.0f, 0.0f);
    Chassis_KF_Predict(&a, 10.0f, 0.0f, 0.0f, -1.0f);
    CHECK(a.n_predict == 7);   // dt<=0 早退：不推进、不计数（保留 Reset 前计数）
    CHECK(std::memcmp(&b, &b_snapshot, sizeof b) == 0);

    // SetParams 只改参数、不动状态/协方差
    chassis_kf_t c = a;
    chassis_kf_params_t p2 = make_params(1e-3f, 0.02f, 0, 0, 9, 0.5f, 4, 2, 0.5f);
    Chassis_KF_SetParams(&c, &p2);
    CHECK(std::memcmp(&c.x, &a.x, sizeof a.x) == 0);
    CHECK(std::memcmp(&c.P, &a.P, sizeof a.P) == 0);
    CHECK_NEAR(c.params.q_odom_mm2_per_mm, 1e-3f, 1e-12);
}

// ══ 10) 零偏权威：上游零偏换值后残差状态必须归零 ═══════════════════════════
static void test_bias_authority_reset(void) {
    chassis_kf_params_t p = make_params(4e-4f, 0.01f, 0.01f, 1e-4f, 25, 0.25f, 100, 1, 0.01f);
    chassis_kf_t k;
    Chassis_KF_Init(&k, &p);

    // 造一个脏零偏 + 与航向/位置的交叉协方差（模拟"播种航向误差被 b 通道吸收"）
    k.x[3] = 0.5989f;
    k.P[3][3] = 5.8e-4f;
    k.P[2][3] = k.P[3][2] = -0.38f;
    k.P[0][3] = k.P[3][0] = 1.0f;

    Chassis_KF_ResetBias(&k);
    CHECK_NEAR(k.x[3], 0.0, 1e-12);
    CHECK_NEAR(k.P[3][3], 0.01, 1e-9);
    for (int i = 0; i < CHASSIS_KF_N; ++i) {
        if (i == 3) continue;
        CHECK_NEAR(k.P[3][i], 0.0, 1e-9);
        CHECK_NEAR(k.P[i][3], 0.0, 1e-9);
    }
    CHECK_NEAR(k.P[0][0], 100.0, 1e-9);   // 位置/航向协方差不被动
    CHECK_NEAR(k.P[2][2], 1.0, 1e-9);

    // 重锚也不再把脏零偏带过界：Reset 保留 b，随后 ResetBias 是唯一清除点
    k.x[3] = 0.3f; k.P[3][3] = 1e-3f;
    Chassis_KF_Reset(&k, 5.0f, 6.0f, 10.0f);
    CHECK_NEAR(k.x[3], 0.3, 1e-6);
    Chassis_KF_ResetBias(&k);
    CHECK_NEAR(k.x[3], 0.0, 1e-12);
    CHECK_NEAR(k.P[3][3], 0.01, 1e-9);
}

int main(void) {
    std::printf("== test_kf ==\n");
    test_predict_straight_analytic();
    test_turn_then_straight_map_consistency();
    test_jacobian_pi_over_180();
    test_bias_observability();
    test_mask_and_innovation();
    test_covariance_health();
    test_nees_monte_carlo();
    test_plan_bound();
    test_lifecycle_and_isolation();
    test_bias_authority_reset();
    if (g_fail == 0) { std::printf("PASS test_kf\n"); return 0; }
    std::printf("FAIL test_kf: %d assertion(s)\n", g_fail);
    return 1;
}
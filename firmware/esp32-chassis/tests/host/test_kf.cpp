// 主机回归：航向 KF（真实 src/est/Chassis_KF.cpp；白盒 #include 以直接构造内部状态）
// 纯逻辑模块：本测试不引入 Arduino/FreeRTOS 桩，直接 g++ 编译（证明无嵌入式依赖）。
// 状态只剩 [heading_deg, gyro_bias_dps]（CHASSIS_KF_N=2）：位置预测/位置量测/离线误差预算
// 不在估计层（Map 位置 = 里程计纯积分）。覆盖：
//   1) 参考序列等价：旧 4 状态 [x,y,heading,bias] 实现（commit a730d11）在同一组
//      Predict/UpdateHeading/Reset/ResetBias/±180 wrap 序列上的输出逐点固化在下面；
//      2 状态实现必须逐数值一致（离线新旧实现比对 max|diff| = 0，bit-exact；本测试容差
//      1e-6 相对只为覆盖不同编译器/浮点环境的最后 1~2 ulp）。
//   2) 预测解析对照（Q 手算、∂θ/∂bias=−dt、P01 对称化）；
//   3) ±180 wrap（状态推进、Reset、创新 ν、NEES 残差）；
//   4) 量测更新（ν/S 诊断、Joseph 后验手算、S 数值退化拒绝且状态不变）；
//   5) bias 可观测性（有航向量测收敛 / 无航向量测不可观测）；
//   6) 协方差健康（预测 trace 增、更新 trace 减、对称正定）；
//   7) NEES_Heading 1 自由度 Monte-Carlo 一致性（无偏期望 1）；
//   8) 生命周期/参数/无全局状态 + 结构形状（2 状态、params 6 项）。
// 容差来源：参考序列 1e-6 相对（float32）；MC 用 ±0.1（约 7 倍朴素标准误）。
#include <cstdio>
#include <cmath>
#include <cstring>
#include <random>

#include "../../src/est/Chassis_KF.cpp"

static int g_fail = 0;
#define CHECK(cond) do { if (!(cond)) { \
    std::fprintf(stderr, "FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); ++g_fail; } } while (0)
#define CHECK_NEAR(a, b, tol) do { const double _a = (double)(a), _b = (double)(b), _t = (tol); \
    if (!(std::fabs(_a - _b) <= _t)) { std::fprintf(stderr, \
        "FAIL %s:%d  |%s - %s| = |%.9f - %.9f| > %g\n", \
        __FILE__, __LINE__, #a, #b, _a, _b, _t); ++g_fail; } } while (0)
// 相对容差（参考值量级差异大：heading~1e2、P~1e-4）：tol = rel · max(1, |ref|)
#define CHECK_REL(a, b, rel) do { const double _a = (double)(a), _b = (double)(b); \
    const double _t = (rel) * (std::fabs(_b) > 1.0 ? std::fabs(_b) : 1.0); \
    if (!(std::fabs(_a - _b) <= _t)) { std::fprintf(stderr, \
        "FAIL %s:%d  |%s - %s| = |%.9g - %.9g| > %g\n", \
        __FILE__, __LINE__, #a, #b, _a, _b, _t); ++g_fail; } } while (0)

// ── 参考序列元素：旧 4 状态实现（commit a730d11）逐点输出 ─────────────────
// 字段 = {heading_deg, bias_dps, P_θθ, P_θb, P_bθ, P_bb, ν, S, innovation_valid, n_predict}
struct KfRef { float h, b, p00, p01, p10, p11, nu, S; int has_innov; unsigned n_predict; };

static const KfRef kRefSeqA[] = {
    {-170.0f, 0.0f, 0.330000013f, 0.0f, 0.0f, 9.99999975e-05f, 0.0f, 0.0f, 0, 0},
    {-170.014999f, 0.0f, 0.330060035f, -1.99999999e-06f, -1.99999999e-06f, 0.000100009995f, 0.0f, 0.0f, 0, 1},
    {-170.029999f, 0.0f, 0.330120146f, -4.00019962e-06f, -4.00019962e-06f, 0.000100019992f, 0.0f, 0.0f, 0, 2},
    {-170.044998f, 0.0f, 0.330180347f, -6.00059957e-06f, -6.00059957e-06f, 0.000100029989f, 0.0f, 0.0f, 0, 3},
    {-169.798996f, 0.0f, 0.330240637f, -8.0011996e-06f, -8.0011996e-06f, 0.000100039986f, 0.0f, 0.0f, 0, 4},
    {-169.552994f, 0.0f, 0.330301017f, -1.00019988e-05f, -1.00019988e-05f, 0.000100049983f, 0.0f, 0.0f, 0, 5},
    {179.55928f, 0.000329696486f, 0.154420659f, -4.67608425e-06f, -4.67608425e-06f, 0.000100049823f, -20.4470215f, 0.620301008f, 1, 5},
    {179.619278f, 0.000329696486f, 0.154480889f, -6.67708082e-06f, -6.67708082e-06f, 0.00010005982f, -20.4470215f, 0.620301008f, 1, 6},
    {179.679276f, 0.000329696486f, 0.154541209f, -8.67827748e-06f, -8.67827748e-06f, 0.000100069818f, -20.4470215f, 0.620301008f, 1, 7},
    {179.9646f, 0.0003136741f, 0.10081619f, -5.66134349e-06f, -5.66134349e-06f, 0.00010006965f, 0.820739746f, 0.444541216f, 1, 7},
    {179.9646f, 0.0f, 0.10081619f, 0.0f, 0.0f, 9.99999975e-05f, 0.820739746f, 0.444541216f, 1, 7},
    {179.939606f, 0.0f, 0.100876227f, -1.99999999e-06f, -1.99999999e-06f, 0.000100009995f, 0.820739746f, 0.444541216f, 1, 8},
    {179.914612f, 0.0f, 0.100936346f, -4.00019962e-06f, -4.00019962e-06f, 0.000100019992f, 0.820739746f, 0.444541216f, 1, 9},
    {179.889618f, 0.0f, 0.100996546f, -6.00059957e-06f, -6.00059957e-06f, 0.000100029989f, 0.820739746f, 0.444541216f, 1, 10},
    {179.899994f, 0.0f, 0.330000013f, 0.0f, 0.0f, 0.000100029989f, 0.0f, 0.0f, 0, 10},
    {171.899994f, 0.0f, 0.330181599f, -5.00149963e-06f, -5.00149963e-06f, 0.000100054989f, 0.0f, 0.0f, 0, 11},
    {163.899994f, 0.0f, 0.330363691f, -1.00042489e-05f, -1.00042489e-05f, 0.000100079989f, 0.0f, 0.0f, 0, 12},
    {155.899994f, 0.0f, 0.33054629f, -1.50082487e-05f, -1.50082487e-05f, 0.00010010499f, 0.0f, 0.0f, 0, 13},
    {96.8269196f, 0.00268217642f, 0.154474244f, -7.01380668e-06f, -7.01380668e-06f, 0.000100104626f, -110.899994f, 0.620546281f, 1, 13},
    {96.8268661f, 0.00268217642f, 0.154534563f, -9.0158992e-06f, -9.0158992e-06f, 0.000100114623f, -110.899994f, 0.620546281f, 1, 14},
    {96.8268127f, 0.00268217642f, 0.154594973f, -1.10181918e-05f, -1.10181918e-05f, 0.00010012462f, -110.899994f, 0.620546281f, 1, 15},
    {129.225067f, 0.000373108545f, 0.100839078f, -7.18693627e-06f, -7.18693627e-06f, 0.000100124344f, 93.1731873f, 0.444594979f, 1, 15},
    {129.225067f, 0.0f, 0.100839078f, 0.0f, 0.0f, 9.99999975e-05f, 93.1731873f, 0.444594979f, 1, 15},
    {129.26506f, 0.0f, 0.100899115f, -1.99999999e-06f, -1.99999999e-06f, 0.000100009995f, 93.1731873f, 0.444594979f, 1, 16},
    {0.0f, 0.0f, 0.330000013f, 0.0f, 0.0f, 0.000100009995f, 0.0f, 0.0f, 0, 16},
    {0.0f, 0.0f, 0.330060035f, -2.00019986e-06f, -2.00019986e-06f, 0.000100019992f, 0.0f, 0.0f, 0, 17},
    {0.0f, 0.0f, 0.330120146f, -4.0005998e-06f, -4.0005998e-06f, 0.000100029989f, 0.0f, 0.0f, 0, 18},
};

static const KfRef kRefSeqB[] = {
    {10.0f, 0.0f, 4.0f, 0.0f, 0.0f, 0.25f, 0.0f, 0.0f, 0, 0},
    {10.1000004f, 0.0f, 4.00110102f, -0.00499999989f, -0.00499999989f, 0.250019997f, 0.0f, 0.0f, 0, 1},
    {10.2000008f, 0.0f, 4.00240183f, -0.0100004002f, -0.0100004002f, 0.250039995f, 0.0f, 0.0f, 0, 2},
    {10.3000011f, 0.0f, 4.00390244f, -0.0150012001f, -0.0150012001f, 0.250059992f, 0.0f, 0.0f, 0, 3},
    {36.702858f, -0.0989221185f, 0.444492579f, -0.00166535587f, -0.00166535587f, 0.250010014f, 29.6999989f, 4.50390244f, 1, 3},
    {36.6648369f, -0.0989221185f, 0.445659339f, -0.00666555576f, -0.00666555576f, 0.250030011f, 29.6999989f, 4.50390244f, 1, 4},
    {36.6268158f, -0.0989221185f, 0.447026104f, -0.0116661564f, -0.0116661564f, 0.250050008f, 29.6999989f, 4.50390244f, 1, 5},
    {104.775497f, -1.8774159f, 0.236015722f, -0.00615936378f, -0.00615936378f, 0.249906301f, 144.373184f, 0.947026134f, 1, 5},
    {104.775497f, 0.0f, 0.236015722f, 0.0f, 0.0f, 0.25f, 144.373184f, 0.947026134f, 1, 5},
    {95.9754944f, 0.0f, 0.246884719f, -0.0125000002f, -0.0125000002f, 0.250050008f, 144.373184f, 0.947026134f, 1, 6},
    {87.1754913f, 0.0f, 0.259003848f, -0.0250025019f, -0.0250025019f, 0.250100017f, 144.373184f, 0.947026134f, 1, 7},
    {118.50985f, -3.02480984f, 0.170620903f, -0.0164706036f, -0.0164706036f, 0.2492764f, 91.8245087f, 0.759003878f, 1, 7},
    {-90.0f, -3.02480984f, 4.0f, 0.0f, 0.0f, 0.2492764f, 0.0f, 0.0f, 0, 7},
    {-88.1395035f, -3.02480984f, 4.00144577f, -0.00498552807f, -0.00498552807f, 0.249296397f, 0.0f, 0.0f, 0, 8},
    {-86.279007f, -3.02480984f, 4.00309086f, -0.00997145567f, -0.00997145567f, 0.249316394f, 0.0f, 0.0f, 0, 9},
    {-84.4185104f, -3.02480984f, 4.00493526f, -0.0149577837f, -0.0149577837f, 0.249336392f, 0.0f, 0.0f, 0, 10},
    {-9.36955261f, -3.30510545f, 0.444505304f, -0.00166015525f, -0.00166015525f, 0.249286726f, 84.4185104f, 4.50493526f, 1, 10},
    {-9.36955261f, 0.0f, 0.444505304f, 0.0f, 0.0f, 0.25f, 84.4185104f, 4.50493526f, 1, 10},
    {-9.36355305f, 0.0f, 0.445605308f, -0.00499999989f, -0.00499999989f, 0.250019997f, 84.4185104f, 4.50493526f, 1, 11},
    {-9.35755348f, 0.0f, 0.446905315f, -0.0100004002f, -0.0100004002f, 0.250039995f, 84.4185104f, 4.50493526f, 1, 12},
};

// 脚本算子：0=Reset(heading) 1=ResetBias 2=Predict(rate, dt) 3=UpdateHeading(heading)
struct KfOp { int type; float a, b; };

// 按参考序列重放并逐点核对（含创新诊断与预测计数）
static void replay_and_check(const char *tag, const KfOp *ops, int n_ops,
                             const chassis_kf_params_t *params, const KfRef *ref) {
    chassis_kf_t kf;
    Chassis_KF_Init(&kf, params);
    for (int i = 0; i < n_ops; ++i) {
        switch (ops[i].type) {
            case 0: Chassis_KF_Reset(&kf, ops[i].a); break;
            case 1: Chassis_KF_ResetBias(&kf); break;
            case 2: Chassis_KF_Predict(&kf, ops[i].a, ops[i].b); break;
            case 3: CHECK(Chassis_KF_UpdateHeading(&kf, ops[i].a)); break;
            default: CHECK(0); break;
        }
        CHECK_REL(kf.x[0], ref[i].h, 1e-6);
        CHECK_REL(kf.x[1], ref[i].b, 1e-6);
        CHECK_REL(kf.P[0][0], ref[i].p00, 1e-6);
        CHECK_REL(kf.P[0][1], ref[i].p01, 1e-6);
        CHECK_REL(kf.P[1][0], ref[i].p10, 1e-6);
        CHECK_REL(kf.P[1][1], ref[i].p11, 1e-6);
        float nu = 0.0f, S = 0.0f;
        CHECK(Chassis_KF_LastInnovation(&kf, &nu, &S) == (ref[i].has_innov != 0));
        if (ref[i].has_innov) {
            CHECK_REL(nu, ref[i].nu, 1e-6);
            CHECK_REL(S, ref[i].S, 1e-6);
        }
        CHECK(kf.n_predict == ref[i].n_predict);
    }
    std::printf("  %s: %d 步 × 8 字段 + 诊断/计数与旧实现逐数值一致\n", tag, n_ops);
}

// ══ 1) 参考序列等价（hard acceptance）══════════════════════════════════════
static chassis_kf_params_t default_params(void) { return Chassis_KF_DefaultParams(); }

static chassis_kf_params_t custom_params(void) {
    chassis_kf_params_t p;
    std::memset(&p, 0, sizeof p);
    p.q_heading_deg2_per_s = 0.05f;
    p.q_scale = 0.01f;
    p.q_bias_dps2_per_s = 1e-3f;
    p.r_station_heading_deg2 = 0.5f;
    p.p0_heading_deg2 = 4.0f;
    p.p0_bias_dps2 = 0.25f;
    return p;
}

static void test_reference_sequences(void) {
    // SeqA：默认参数（Chassis_Config.h 的 KF_* 标定值）
    const KfOp a[] = {
        {0, -170.0f, 0},
        {2, -0.75f, 0.02f}, {2, -0.75f, 0.02f}, {2, -0.75f, 0.02f},
        {2, 12.3f, 0.02f}, {2, 12.3f, 0.02f},
        {3, 170.0f, 0},                      // 跨 ±180 的航向创新
        {2, 3.0f, 0.02f}, {2, 3.0f, 0.02f},
        {3, -179.5f, 0},
        {1, 0, 0},                           // ResetBias
        {2, -1.25f, 0.02f}, {2, -1.25f, 0.02f}, {2, -1.25f, 0.02f},
        {0, 179.9f, 0},                      // Reset 到接近 +180
        {2, -160.0f, 0.05f}, {2, -160.0f, 0.05f}, {2, -160.0f, 0.05f},  // 状态跨 ±180
        {3, 45.0f, 0},
        {2, 0.0f, 0.02f}, {2, 0.0f, 0.02f},
        {3, -170.0f, 0},
        {1, 0, 0},
        {2, 2.0f, 0.02f},
        {0, 0.0f, 0},
        {2, 0.0f, 0.02f}, {2, 0.0f, 0.02f},
    };
    const int n_a = (int)(sizeof(a) / sizeof(a[0]));
    CHECK(n_a == (int)(sizeof(kRefSeqA) / sizeof(kRefSeqA[0])));
    const chassis_kf_params_t pa = default_params();
    replay_and_check("SeqA/default", a, n_a, &pa, kRefSeqA);

    // SeqB：自定义参数（非零 P0、较大 q_scale/R，增益路径与默认参数不同）
    const KfOp b[] = {
        {0, 10.0f, 0},
        {2, 5.0f, 0.02f}, {2, 5.0f, 0.02f}, {2, 5.0f, 0.02f},
        {3, 40.0f, 0},
        {2, -2.0f, 0.02f}, {2, -2.0f, 0.02f},
        {3, -179.0f, 0},
        {1, 0, 0},
        {2, -176.0f, 0.05f}, {2, -176.0f, 0.05f},
        {3, 179.0f, 0},
        {0, -90.0f, 0},
        {2, 90.0f, 0.02f}, {2, 90.0f, 0.02f}, {2, 90.0f, 0.02f},
        {3, 0.0f, 0},
        {1, 0, 0},
        {2, 0.3f, 0.02f}, {2, 0.3f, 0.02f},
    };
    const int n_b = (int)(sizeof(b) / sizeof(b[0]));
    CHECK(n_b == (int)(sizeof(kRefSeqB) / sizeof(kRefSeqB[0])));
    const chassis_kf_params_t pb = custom_params();
    replay_and_check("SeqB/custom", b, n_b, &pb, kRefSeqB);
}

// ══ 2) 预测解析对照（Q 手算 + F 的 −dt 项 + P 对称化）════════════════════════
static void test_predict_analytic(void) {
    chassis_kf_params_t p;
    std::memset(&p, 0, sizeof p);
    p.p0_heading_deg2 = 100.0f;
    p.p0_bias_dps2 = 1.0f;
    chassis_kf_t kf;
    Chassis_KF_Init(&kf, &p);
    Chassis_KF_Predict(&kf, 0.0f, 0.1f);          // dh = 0
    CHECK_NEAR(kf.x[0], 0.0, 1e-6);
    CHECK_NEAR(kf.x[1], 0.0, 1e-6);
    CHECK(kf.n_predict == 1);
    CHECK_NEAR(kf.P[0][0], 100.01, 1e-4);         // Q=0：P00 = P0 + dt²·Pbb = 100 + 0.01
    CHECK_NEAR(kf.P[0][1], -0.1, 1e-6);           // ∂θ/∂bias = −dt ⇒ P_θb = −dt·P_bb
    CHECK_NEAR(kf.P[1][0], -0.1, 1e-6);
    CHECK_NEAR(kf.P[1][1], 1.0, 1e-6);

    // Q 手算：q_scale=0.01、rate=5dps、dt=0.1 ⇒ Δh=0.5°；P0=[4,1]
    // P00⁻ = P00 + dt²·P11 + q_head·dt + (Δh·q_scale)²
    chassis_kf_params_t q;
    std::memset(&q, 0, sizeof q);
    q.q_heading_deg2_per_s = 0.01f;
    q.q_scale = 0.01f;
    q.q_bias_dps2_per_s = 1e-4f;
    q.p0_heading_deg2 = 4.0f;
    q.p0_bias_dps2 = 1.0f;
    chassis_kf_t k2;
    Chassis_KF_Init(&k2, &q);
    Chassis_KF_Predict(&k2, 5.0f, 0.1f);          // dh = 0.5°
    const double f12 = 0.1 * 1.0;                 // dt·P_bb
    const double p00_expect = 4.0 + f12 * f12 * 1.0 + 0.01 * 0.1 + (0.5 * 0.01) * (0.5 * 0.01);
    CHECK_NEAR(k2.P[0][0], p00_expect, 1e-6);
    CHECK_NEAR(k2.P[1][1], 1.0 + 1e-4 * 0.1, 1e-7);
    CHECK_NEAR(k2.x[0], 0.5, 1e-6);               // (rate − bias)·dt
}

// ══ 3) ±180 wrap（状态/Reset/创新/NEES 残差）═════════════════════════════════
static void test_wrap180(void) {
    chassis_kf_params_t z;
    std::memset(&z, 0, sizeof z);
    chassis_kf_t kf;
    Chassis_KF_Init(&kf, &z);

    Chassis_KF_Reset(&kf, 270.0f);                // 归一到 -90
    CHECK_NEAR(kf.x[0], -90.0, 1e-6);
    Chassis_KF_Reset(&kf, -540.0f);               // -540 → 180
    CHECK_NEAR(kf.x[0], 180.0, 1e-6);
    Chassis_KF_Reset(&kf, 179.0f);
    Chassis_KF_Predict(&kf, 60.0f, 0.1f);         // 179 + 6 = 185 → -175
    CHECK_NEAR(kf.x[0], -175.0, 1e-5);

    // 预测继续跨回：-175 + (−60·0.1) = -181 → 179
    Chassis_KF_Predict(&kf, -60.0f, 0.1f);
    CHECK_NEAR(kf.x[0], 179.0, 1e-4);

    // 创新 ν wrap：估计 -170、观测 170 ⇒ ν = wrap(340) = -20
    chassis_kf_params_t p;
    std::memset(&p, 0, sizeof p);
    p.r_station_heading_deg2 = 0.25f;
    p.p0_heading_deg2 = 4.0f;
    Chassis_KF_Init(&kf, &p);
    Chassis_KF_Reset(&kf, -170.0f);
    CHECK(Chassis_KF_UpdateHeading(&kf, 170.0f));
    float nu = 0.0f, S = 0.0f;
    CHECK(Chassis_KF_LastInnovation(&kf, &nu, &S));
    CHECK_NEAR(nu, -20.0, 1e-4);

    // NEES 残差同样 wrap：估计 -179、真值 179 ⇒ e = wrap(358) = -2
    Chassis_KF_Init(&kf, &p);
    Chassis_KF_Reset(&kf, -179.0f);
    CHECK_NEAR(Chassis_KF_NEES_Heading(&kf, 179.0f), (2.0 * 2.0) / 4.0, 1e-4);
}

// ══ 4) 航向量测更新：ν/S 诊断 + Joseph 后验手算 + 退化拒绝 ═══════════════════
static void test_update_heading(void) {
    chassis_kf_params_t p;
    std::memset(&p, 0, sizeof p);
    p.r_station_heading_deg2 = 0.25f;
    p.p0_heading_deg2 = 4.0f;
    p.p0_bias_dps2 = 1.0f;
    chassis_kf_t kf;
    Chassis_KF_Init(&kf, &p);
    Chassis_KF_Reset(&kf, 30.0f);
    CHECK(!kf.innovation_valid);
    CHECK(!Chassis_KF_LastInnovation(&kf, nullptr, nullptr));

    // 观测 40°：ν=10、S=P_θθ+R=4.25、K_θ=P_θθ/S、K_b=P_bθ/S=0（对角先验）
    CHECK(Chassis_KF_UpdateHeading(&kf, 40.0f));
    const double k_hand = 4.0 / 4.25;
    CHECK_NEAR(kf.x[0], 30.0 + k_hand * 10.0, 1e-4);
    CHECK_NEAR(kf.x[1], 0.0, 1e-9);               // 无交叉协方差 ⇒ 零偏不被这次量测推动
    float nu = -1.0f, S = -1.0f;
    CHECK(Chassis_KF_LastInnovation(&kf, &nu, &S));
    CHECK_NEAR(nu, 10.0, 1e-5);
    CHECK_NEAR(S, 4.25, 1e-5);
    // Joseph 手算：P⁺_θθ = (1−K)²·P⁻_θθ + K²·R；P⁺_θb = 0（先验对角）
    CHECK_NEAR(kf.P[0][0], (1.0 - k_hand) * (1.0 - k_hand) * 4.0 + k_hand * k_hand * 0.25, 1e-6);
    CHECK_NEAR(kf.P[0][1], 0.0, 1e-9);
    CHECK_NEAR(kf.P[1][0], 0.0, 1e-9);
    CHECK_NEAR(kf.P[1][1], 1.0, 1e-6);            // 只观测航向 ⇒ 零偏边缘方差不变

    // S 数值退化（P=0 且 R=0）：返回 false、状态/协方差不变、诊断作废
    chassis_kf_params_t z;
    std::memset(&z, 0, sizeof z);
    chassis_kf_t kz;
    Chassis_KF_Init(&kz, &z);
    kz.x[0] = 7.0f;
    kz.x[1] = 0.5f;
    const chassis_kf_t kz_before = kz;
    CHECK(!Chassis_KF_UpdateHeading(&kz, 3.0f));
    CHECK(std::memcmp(&kz_before.x, &kz.x, sizeof kz.x) == 0);
    CHECK(std::memcmp(&kz_before.P, &kz.P, sizeof kz.P) == 0);
    CHECK(!kz.innovation_valid);
    CHECK(!Chassis_KF_LastInnovation(&kz, &nu, &S));
    CHECK(std::isnan(Chassis_KF_NEES_Heading(&kz, 1.0f)));
}

// ══ 5) bias 可观测性：有航向量测收敛 / 无航向量测不可观测 ════════════════════
static void test_bias_observability(void) {
    chassis_kf_params_t p;
    std::memset(&p, 0, sizeof p);
    p.r_station_heading_deg2 = 0.25f;
    p.p0_heading_deg2 = 1.0f;
    p.p0_bias_dps2 = 1.0f;
    const float b_true = 2.0f;
    const float dt = 0.1f;

    // 有航向量测：每 10 拍一次绝对航向量测
    chassis_kf_t kf;
    Chassis_KF_Init(&kf, &p);
    float h_true = 0.0f;
    for (int cyc = 0; cyc < 80; ++cyc) {
        for (int k = 0; k < 10; ++k) {
            Chassis_KF_Predict(&kf, 0.0f, dt);    // rate_meas=0
            h_true += (0.0f - b_true) * dt;       // 真航向按 −bias 漂
        }
        CHECK(Chassis_KF_UpdateHeading(&kf, h_true));
    }
    CHECK_NEAR(kf.x[1], b_true, 0.05);            // bias 估计收敛到 2dps±0.05
    CHECK_NEAR(kf.x[0], h_true, 0.3);

    // 无航向量测：bias 不可观测，估计保持 0，航向估计持续漂开
    chassis_kf_t k2;
    Chassis_KF_Init(&k2, &p);
    float h2_true = 0.0f;
    for (int cyc = 0; cyc < 80; ++cyc) {
        for (int k = 0; k < 10; ++k) {
            Chassis_KF_Predict(&k2, 0.0f, dt);
            h2_true += (0.0f - b_true) * dt;
        }
    }
    CHECK_NEAR(k2.x[1], 0.0, 1e-9);               // 不可观测：bias 不动
    CHECK(std::fabs(k2.x[0] - h2_true) > 50.0f);  // 航向估计与真值越漂越远
}

// ══ 6) 协方差健康：对称正定、预测 trace 增、更新 trace 减 ═══════════════════
// 测试侧独立实现的 2×2 Cholesky（不复用被测代码）：只判 SPD。
static bool chol2_spd(const float P[2][2]) {
    const double d0 = (double)P[0][0];
    if (!(d0 > 0.0) || !std::isfinite(d0)) return false;
    const double l00 = std::sqrt(d0);
    const double l10 = (double)P[1][0] / l00;
    const double d1 = (double)P[1][1] - l10 * l10;
    return (d1 > 0.0) && std::isfinite(d1);
}

static double max_sym_err2(const float P[2][2]) {
    return std::fabs((double)P[0][1] - (double)P[1][0]);
}

static void test_covariance_health(void) {
    const chassis_kf_params_t p = Chassis_KF_DefaultParams();   // 标定占位值，只做数值健康检查
    chassis_kf_t kf;
    Chassis_KF_Init(&kf, &p);
    bool all_spd = true, predict_grows = true, update_shrinks = true;
    for (int i = 0; i < 200; ++i) {
        const float t_before = kf.P[0][0] + kf.P[1][1];
        Chassis_KF_Predict(&kf, 1.5f, 0.02f);
        if (!(kf.P[0][0] + kf.P[1][1] > t_before)) predict_grows = false;
        if ((i + 1) % 10 == 0) {
            const float t_upd = kf.P[0][0] + kf.P[1][1];
            CHECK(Chassis_KF_UpdateHeading(&kf, kf.x[0] + 0.3f));
            if (!(kf.P[0][0] + kf.P[1][1] < t_upd)) update_shrinks = false;
        }
        if (max_sym_err2(kf.P) > 1e-6 || !chol2_spd(kf.P)) all_spd = false;
    }
    CHECK(all_spd);
    CHECK(predict_grows);
    CHECK(update_shrinks);
    std::printf("  cov: trace=%.6f sym_err=%.2e SPD=%d\n",
                (double)(kf.P[0][0] + kf.P[1][1]), max_sym_err2(kf.P), (int)all_spd);
}

// ══ 7) NEES_Heading Monte-Carlo 一致性（无偏模型 ⇒ mean(NEES)≈1，χ²(1)）══════
static void test_nees_monte_carlo(void) {
    chassis_kf_params_t p;
    std::memset(&p, 0, sizeof p);
    p.q_heading_deg2_per_s = 0.01f;
    p.q_scale = 0.0f;                       // 标度误差单独占 Q 项，MC 先关掉以便真值可精确构造
    p.q_bias_dps2_per_s = 1e-4f;
    p.r_station_heading_deg2 = 0.25f;
    p.p0_heading_deg2 = 1.0f;
    p.p0_bias_dps2 = 0.01f;
    const float dt = 0.02f, rate = 1.0f;
    // 每个 run 只取**末拍** NEES 作为独立样本（run 内各拍强相关，直接混在一起会把样本数算虚、
    // 标准误低估）：M=N_RUN 独立样本，χ²(1) 的 sd=√2 ⇒ 样本均值的标准误 √(2/M)。
    const int N_RUN = 2000, T = 25;
    std::mt19937 rng(20261027u);
    std::normal_distribution<double> nd(0.0, 1.0);
    double sum_nees = 0.0;
    int n_valid = 0;
    for (int run = 0; run < N_RUN; ++run) {
        chassis_kf_t kf;
        Chassis_KF_Init(&kf, &p);
        double h = std::sqrt((double)p.p0_heading_deg2) * nd(rng);
        double b = std::sqrt((double)p.p0_bias_dps2) * nd(rng);
        const double q_h_step = (double)p.q_heading_deg2_per_s * dt;
        const double q_b_step = (double)p.q_bias_dps2_per_s * dt;
        for (int k = 0; k < T; ++k) {
            h += (rate - b) * dt + std::sqrt(q_h_step) * nd(rng);
            b += std::sqrt(q_b_step) * nd(rng);
            Chassis_KF_Predict(&kf, rate, dt);
        }
        const float nees = Chassis_KF_NEES_Heading(&kf, (float)h);
        if (std::isfinite(nees)) { sum_nees += nees; ++n_valid; }
    }
    CHECK(n_valid == N_RUN);
    const double mean = (n_valid > 0) ? sum_nees / n_valid : -1.0;
    std::printf("  NEES_Heading: mean=%.3f over M=%d runs（χ²(1) mean=1，sd(mean)=%.3f）\n",
                mean, n_valid, std::sqrt(2.0 / N_RUN));
    CHECK(mean > 0.85 && mean < 1.15);
}

// ══ 8) 生命周期/参数/无全局状态 + 结构形状 ═══════════════════════════════════
static void test_lifecycle_and_shape(void) {
    static_assert(CHASSIS_KF_N == 2, "KF 状态只剩 [heading_deg, gyro_bias_dps]");
    static_assert(sizeof(chassis_kf_params_t) == 6 * sizeof(float),
                  "params 只剩 6 项 heading 相关参数");
    CHECK(sizeof(chassis_kf_params_t) == 6 * sizeof(float));

    chassis_kf_params_t p;
    std::memset(&p, 0, sizeof p);
    p.q_heading_deg2_per_s = 0.003f;
    p.q_scale = 0.0007f;
    p.q_bias_dps2_per_s = 5e-7f;
    p.r_station_heading_deg2 = 0.29f;
    p.p0_heading_deg2 = 0.33f;
    p.p0_bias_dps2 = 1e-4f;

    chassis_kf_t a, b;
    Chassis_KF_Init(&a, &p);
    Chassis_KF_Init(&b, &p);
    CHECK(a.n_predict == 0);
    CHECK_NEAR(a.x[0], 0.0, 0.0);
    CHECK_NEAR(a.x[1], 0.0, 0.0);
    CHECK_NEAR(a.P[0][0], p.p0_heading_deg2, 0.0);
    CHECK_NEAR(a.P[1][1], p.p0_bias_dps2, 0.0);

    // 默认参数 = Chassis_Config.h 的 6 个航向相关宏（唯一参数源）
    const chassis_kf_params_t d = Chassis_KF_DefaultParams();
    CHECK_NEAR(d.q_heading_deg2_per_s, KF_Q_HEADING_DEG2_PER_S, 1e-9);
    CHECK_NEAR(d.q_scale, KF_Q_SCALE, 1e-9);
    CHECK_NEAR(d.q_bias_dps2_per_s, KF_Q_BIAS_DPS2_PER_S, 1e-12);
    CHECK_NEAR(d.r_station_heading_deg2, KF_R_STATION_HEAD_DEG2, 1e-9);
    CHECK_NEAR(d.p0_heading_deg2, KF_P0_HEADING_DEG2, 1e-9);
    CHECK_NEAR(d.p0_bias_dps2, KF_P0_BIAS_DPS2, 1e-9);

    // Reset：航向置值（wrap）+ P_θθ 回 P0；零偏状态与 P_bb 保留；n_predict 保留
    a.x[1] = 0.4f;
    a.P[1][1] = 2.5e-3f;
    a.n_predict = 7;
    Chassis_KF_Reset(&a, 270.0f);
    CHECK_NEAR(a.x[0], -90.0, 1e-6);
    CHECK_NEAR(a.x[1], 0.4, 1e-6);
    CHECK_NEAR(a.P[0][0], p.p0_heading_deg2, 1e-9);
    CHECK_NEAR(a.P[1][1], 2.5e-3f, 1e-12);
    CHECK_NEAR(a.P[0][1], 0.0, 0.0);
    CHECK_NEAR(a.P[1][0], 0.0, 0.0);
    CHECK(a.n_predict == 7);
    CHECK(!a.innovation_valid);

    // 预测 dt<=0：不推进、不计数
    a.x[0] = 3.0f;
    Chassis_KF_Predict(&a, 10.0f, 0.0f);
    Chassis_KF_Predict(&a, 10.0f, -1.0f);
    CHECK_NEAR(a.x[0], 3.0f, 1e-9);
    CHECK(a.n_predict == 7);

    // 两实例互不影响（无全局状态）
    const chassis_kf_t b_snapshot = b;
    Chassis_KF_Predict(&a, 10.0f, 0.02f);
    CHECK(std::memcmp(&b, &b_snapshot, sizeof b) == 0);

    // SetParams 只改参数、不动状态/协方差
    chassis_kf_t c = a;
    chassis_kf_params_t p2 = p;
    p2.q_heading_deg2_per_s = 1e-3f;
    Chassis_KF_SetParams(&c, &p2);
    CHECK(std::memcmp(&c.x, &a.x, sizeof a.x) == 0);
    CHECK(std::memcmp(&c.P, &a.P, sizeof a.P) == 0);
    CHECK_NEAR(c.params.q_heading_deg2_per_s, 1e-3f, 1e-12);

    // ResetBias：零偏残差归零 + P 零偏行列回 P0、交叉项清零；航向不动
    chassis_kf_t k;
    Chassis_KF_Init(&k, &p);
    k.x[1] = 0.5989f;
    k.P[1][1] = 5.8e-4f;
    k.P[0][1] = k.P[1][0] = -0.38f;
    const float h_before = k.x[0], p00_before = k.P[0][0];
    Chassis_KF_ResetBias(&k);
    CHECK_NEAR(k.x[1], 0.0, 1e-12);
    CHECK_NEAR(k.P[1][1], p.p0_bias_dps2, 1e-12);
    CHECK_NEAR(k.P[0][1], 0.0, 1e-12);
    CHECK_NEAR(k.P[1][0], 0.0, 1e-12);
    CHECK_NEAR(k.x[0], h_before, 1e-12);
    CHECK_NEAR(k.P[0][0], p00_before, 1e-12);

    // NULL 参数/NULL 指针契约（防御性早退，不崩）
    Chassis_KF_Init(nullptr, &p);
    Chassis_KF_Reset(nullptr, 0.0f);
    Chassis_KF_ResetBias(nullptr);
    Chassis_KF_SetParams(nullptr, &p);
    Chassis_KF_Predict(nullptr, 0.0f, 0.1f);
    CHECK(!Chassis_KF_UpdateHeading(nullptr, 0.0f));
    CHECK(!Chassis_KF_LastInnovation(nullptr, nullptr, nullptr));
    CHECK(std::isnan(Chassis_KF_NEES_Heading(nullptr, 0.0f)));

    // params=NULL 的 Init = 全零参数（纯数学测试用）
    chassis_kf_t kz;
    Chassis_KF_Init(&kz, nullptr);
    CHECK_NEAR(kz.params.q_heading_deg2_per_s, 0.0, 0.0);
    CHECK_NEAR(kz.params.p0_heading_deg2, 0.0, 0.0);
    CHECK_NEAR(kz.P[0][0], 0.0, 0.0);
    CHECK_NEAR(kz.P[1][1], 0.0, 0.0);
}

int main(void) {
    std::printf("== test_kf（仅航向 KF：状态 [heading_deg, gyro_bias_dps]）==\n");
    test_reference_sequences();
    test_predict_analytic();
    test_wrap180();
    test_update_heading();
    test_bias_observability();
    test_covariance_health();
    test_nees_monte_carlo();
    test_lifecycle_and_shape();
    if (g_fail == 0) { std::printf("PASS test_kf\n"); return 0; }
    std::printf("FAIL test_kf: %d assertion(s)\n", g_fail);
    return 1;
}

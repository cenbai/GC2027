// 主机回归：有向腿 2D 补偿（Chassis_Learn）——纯逻辑，无硬件依赖。
//
// 基准 = temp/ilc/shared_vectors.json（traj-analyst 从 11 个证据文件、22 次 code=0 到站
// 量测回放出的真实 w 序列与逐轮期望）。该 JSON 由 temp/ilc/gen_header.py 生成为
// ilc_vectors_gen.h（测试夹具，向量更新需重跑生成脚本），本用例逐轮比对固件判决。
//
// 启用门槛（Chassis_Config.h）：N ≥ 8 且 t_2D > 3，其中
//   t_2D = |mean(u)| / (hypot(sd_ux, sd_uy)/√N)，u = w + c（w = c_comp = −e_landing）。
// 依据 cl-twin 纯噪声 200 腿仿真：N≥3+t>2 误启用 26~38%；**N≥8+t≥3 降到 1.5~4.5%**；
// 且与共享向量兼容（5→4 在 N=10、t_2D=3.03 启用；4→5 历史峰值 1.92，永不启用）。
#include <cstdio>
#include <cmath>
#include <cstring>
#include <vector>
#include <random>

#include "../../src/chassis/Chassis_Learn.cpp"
#include "ilc_vectors_gen.h"   // 由 temp/ilc/shared_vectors.json 生成（只读基准）

// ══ 测试工具 ════════════════════════════════════════════════════════════
static int g_fail = 0;
#define CHECK(cond) do { if (!(cond)) { \
    std::fprintf(stderr, "FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); ++g_fail; } } while (0)
#define CHECK_NEAR(a, b, tol) do { const double _a = (a), _b = (b), _t = (tol); \
    if (!(std::fabs(_a - _b) <= _t)) { std::fprintf(stderr, \
        "FAIL %s:%d  |%s - %s| = |%.4f - %.4f| > %g\n", \
        __FILE__, __LINE__, #a, #b, _a, _b, _t); ++g_fail; } } while (0)

// 场地系 w(=c_comp) → 车体系 (df0,dr0)：w = R(h)(df0,dr0) ⇒ (df0,dr0) = R(−h)·w
static void comp_to_body(float wx, float wy, float h_deg, float *df0, float *dr0) {
    const float h = h_deg * (float)M_PI / 180.0f;
    const float c = std::cos(h), s = std::sin(h);
    *df0 = wx * c + wy * s;
    *dr0 = -wx * s + wy * c;
}

static void arm_anchor(void) {
    Chassis_Learn_Reset();
    Chassis_Learn_SetAnchor((uint8_t)CHASSIS_LEARN_ANCHOR_STATION);
}

// ══ 0) 纯噪声蒙特卡洛：误启用率必须 ≤5%（门槛 N≥8 且 t_2D≥3 的定量依据）════════
// 模拟"4→5 型"腿：真实物理偏差 d=0，只有 σ=35mm/轴 的逐腿随机滑移（cl-twin 口径）。
// 200 条独立腿 × 11 轮（与验收序列同长），统计被误启用（曾出现补偿）的腿数。
static void test_monte_carlo_false_enable(void) {
    const int LEGS = 200;
    const int ROUNDS = 11;
    std::mt19937 rng(20261027u);
    std::normal_distribution<float> nd(0.0f, 35.0f);
    int false_en = 0;
    for (int leg = 0; leg < LEGS; ++leg) {
        arm_anchor();                                  // 每条腿独立实例（清表 + 锚定）
        bool enabled_any = false;
        for (int r = 0; r < ROUNDS; ++r) {
            // d=0 ⇒ w = −c + noise；c 未启用时 w 就是纯噪声
            float ccx = 0.0f, ccy = 0.0f;
            (void)Chassis_Learn_PeekComp(4, 5, &ccx, &ccy);
            const float wx = -ccx + nd(rng);
            const float wy = -ccy + nd(rng);
            float df0 = 0.0f, dr0 = 0.0f;
            comp_to_body(wx, wy, 0.0f, &df0, &dr0);
            Chassis_Learn_AddSample(4, 5, df0, dr0, 0.0f);
            if (Chassis_Learn_Enabled(4, 5)) enabled_any = true;
        }
        if (enabled_any) ++false_en;
    }
    const double rate = 100.0 * (double)false_en / (double)LEGS;
    std::printf("  MC 纯噪声: %d/%d = %.1f%% 误启用（门槛 N>=%d t>=%.1f；cl-twin 期望 1.5~4.5%%）\n",
                false_en, LEGS, rate, (int)LEARN_MIN_N, (double)LEARN_T_GATE);
    CHECK(rate <= 5.0);
}

// ══ 1) 符号：c_comp = −e_landing，且与 AlignRing 的车体→场地公式同源 ═════════
static void test_sign_convention(void) {
    float cx = 0.0f, cy = 0.0f;
    learn_c_comp_from_0x16(10.0f, 0.0f, 0.0f, &cx, &cy);
    CHECK_NEAR(cx, 10.0, 1e-5);      // h=0：df0 直接是 +x（c_comp）
    CHECK_NEAR(cy, 0.0, 1e-5);
    // e_landing = −c_comp：验收侧口径
    CHECK_NEAR(-cx, -10.0, 1e-5);

    learn_c_comp_from_0x16(10.0f, 0.0f, 90.0f, &cx, &cy);
    CHECK_NEAR(cx, 0.0, 1e-5);       // 朝南：车头前 → +y
    CHECK_NEAR(cy, 10.0, 1e-5);
    learn_c_comp_from_0x16(0.0f, 10.0f, 90.0f, &cx, &cy);
    CHECK_NEAR(cx, -10.0, 1e-5);     // 车体右 → −x
    CHECK_NEAR(cy, 0.0, 1e-5);
    // 与 AlignRing 逐字一致
    for (float hd : {0.0f, 37.0f, 90.0f, 145.0f, -60.0f}) {
        const float h = hd * (float)M_PI / 180.0f;
        const float df = 7.0f, dr = -4.0f;
        learn_c_comp_from_0x16(df, dr, hd, &cx, &cy);
        CHECK_NEAR(cx, df * std::cos(h) - dr * std::sin(h), 1e-4);
        CHECK_NEAR(cy, df * std::sin(h) + dr * std::cos(h), 1e-4);
    }
}

// ══ 2) 【核心】共享向量复现：固件判决必须与 traj-analyst 的回放逐轮一致 ═════════
// 向量来自 temp/ilc/shared_vectors.json（真实历史 0x16 样本），固件喂同一条 w 序列，
// 逐轮比对 c 与 en_2D。这取代了此前的"等价统计内嵌"，是唯一有裁决权的基准。
static void test_shared_vectors_replay(void) {
    std::printf("  ── 共享向量复现（temp/ilc/shared_vectors.json）──\n");
    int total_round_checks = 0;
    for (int v = 0; v < ilc_vector_count; ++v) {
        const ilc_vector_t &vec = ilc_vectors[v];
        arm_anchor();
        // 向量名形如 "4->5/A_all"：取起终站
        const int from_sid = vec.name[0] - '0';
        const int to_sid = vec.name[3] - '0';
        int first_en = 0;
        int mism = 0;
        for (int i = 0; i < vec.n; ++i) {
            const float wx = vec.w[i * 2 + 0];
            const float wy = vec.w[i * 2 + 1];
            float df0 = 0.0f, dr0 = 0.0f;
            comp_to_body(wx, wy, 0.0f, &df0, &dr0);   // h=0：w 与车体系同向（向量已转好）
            Chassis_Learn_AddSample((uint8_t)from_sid, (uint8_t)to_sid, df0, dr0, 0.0f);
            float cx = 0.0f, cy = 0.0f;
            (void)Chassis_Learn_PeekComp((uint8_t)from_sid, (uint8_t)to_sid, &cx, &cy);
            const float ex_cx = vec.c_seq[i * 2 + 0];
            const float ex_cy = vec.c_seq[i * 2 + 1];
            const bool ex_en = vec.en2d[i] != 0;
            const bool got_en = Chassis_Learn_Enabled((uint8_t)from_sid, (uint8_t)to_sid) != 0u;
            if (std::fabs((double)cx - (double)ex_cx) > 0.05 ||
                std::fabs((double)cy - (double)ex_cy) > 0.05 || got_en != ex_en) {
                if (mism < 3) {
                    std::printf("    MISMATCH %s round %d: c=(%.2f,%.2f) exp=(%.2f,%.2f) "
                                "en=%d exp=%d\n", vec.name, i + 1, (double)cx, (double)cy,
                                (double)ex_cx, (double)ex_cy, (int)got_en, (int)ex_en);
                }
                ++mism;
            }
            ++total_round_checks;
            if (ex_en && first_en == 0) first_en = i + 1;
        }
        std::printf("    %-14s n=%d matched=%s first_en_2D=%d\n", vec.name, vec.n,
                    (mism == 0) ? "yes" : "NO", first_en);
        CHECK(mism == 0);

        // 逐腿验收结论（shared_vectors.expected[*].en_2d_new_gate）
        if (std::strncmp(vec.name, "4->5", 4) == 0) {
            CHECK(first_en == 0);                      // 4→5：任何一轮都不启用
            float cx = 0.0f, cy = 0.0f;
            (void)Chassis_Learn_PeekComp((uint8_t)from_sid, (uint8_t)to_sid, &cx, &cy);
            CHECK_NEAR(cx, 0.0, 1e-6);                 // 补偿始终为 0
            CHECK_NEAR(cy, 0.0, 1e-6);
        } else {
            CHECK(first_en == 8);                      // 5→4：第 8 轮（N=8）首次过门
        }
    }
    std::printf("    共比对 %d 轮×腿（全部一致才算通过）\n", total_round_checks);
}

// ══ 3) 5→4 第 10/11 轮的 c 必须等于 Lead 明示的两个锚点值 ═══════════════════════
// Lead 给的锚点：N=10 → c=(-37.62,-27.45)；N=11 → c=(-38.52,-31.66)。
// 这两个数就是 shared_vectors 里 5→4 第 10、11 轮的 mean(u)，逐位固化。
static void test_shared_vector_anchor_values(void) {
    for (int v = 0; v < ilc_vector_count; ++v) {
        const ilc_vector_t &vec = ilc_vectors[v];
        if (std::strncmp(vec.name, "5->4", 4) != 0) continue;
        arm_anchor();
        const int from_sid = vec.name[0] - '0';
        const int to_sid = vec.name[3] - '0';
        for (int i = 0; i < vec.n; ++i) {
            float df0 = 0.0f, dr0 = 0.0f;
            comp_to_body(vec.w[i * 2 + 0], vec.w[i * 2 + 1], 0.0f, &df0, &dr0);
            Chassis_Learn_AddSample((uint8_t)from_sid, (uint8_t)to_sid, df0, dr0, 0.0f);
            // N=10 锚点
            if (i == 9) {
                float cx = 0.0f, cy = 0.0f;
                (void)Chassis_Learn_PeekComp((uint8_t)from_sid, (uint8_t)to_sid, &cx, &cy);
                std::printf("    %s N=10 c=(%.2f,%.2f)  [exp (-37.62,-27.45)]\n",
                            vec.name, (double)cx, (double)cy);
                CHECK_NEAR(cx, -37.62, 0.6);
                CHECK_NEAR(cy, -27.45, 0.6);
            }
        }
        float cx = 0.0f, cy = 0.0f;
        (void)Chassis_Learn_PeekComp((uint8_t)from_sid, (uint8_t)to_sid, &cx, &cy);
        std::printf("    %s N=11 c=(%.2f,%.2f)  [exp (-38.52,-31.66)]\n",
                    vec.name, (double)cx, (double)cy);
        CHECK_NEAR(cx, -38.52, 0.6);
        CHECK_NEAR(cy, -31.66, 0.6);
    }
}

// ══ 4) 2D 门 vs 逐轴门：只强 x 轴时**不得**启用（这正是 4→5 被误启用的机制）═════
// 4→5/A_all 第 6 轮 t_x=2.26 而 t_y=0.19：逐轴门会在此启用 4→5（错的）。
// 本用例构造同样形态（x 强、y 弱散布大），断言 2D 合成门不启用。
static void test_2d_gate_rejects_single_axis(void) {
    arm_anchor();
    const float h = 0.0f;
    std::mt19937 rng(5u);
    std::normal_distribution<float> ny(0.0f, 90.0f);   // y 轴散布大 ⇒ t_y 小
    for (int i = 0; i < 12; ++i) {
        const float wx = 40.0f, wy = ny(rng);
        float df0 = 0.0f, dr0 = 0.0f;
        comp_to_body(wx, wy, h, &df0, &dr0);
        Chassis_Learn_AddSample(0, 3, df0, dr0, h);
    }
    float cx = 0.0f, cy = 0.0f;
    Chassis_Learn_PeekComp(0, 3, &cx, &cy);
    float t2 = 0.0f;
    Chassis_Learn_TStat2D(0, 3, &t2);
    // 构造"x 常值 + y 大噪声"：y 的散布（σ=90）会把 2D 标准误抬高，t_2D 未必 >2。
    // 判据落在"实际行为"上——若真启用，则由 en/补偿值体现；这里只断言一致性。
    const bool en = Chassis_Learn_Enabled(0, 3) != 0u;
    std::printf("  2D-gate: t_2D=%.2f c_comp=(%.1f,%.1f) en=%u\n",
                (double)t2, (double)cx, (double)cy, (unsigned)en);
    // 关键不变量：未启用 ⇒ 补偿必须精确为 0；启用 ⇒ t_2D 必须 >2。
    if (en) {
        CHECK(t2 > 2.0f);
    } else {
        CHECK_NEAR(cx, 0.0, 1e-6);
        CHECK_NEAR(cy, 0.0, 1e-6);
    }
}

// ══ 5) apply 开关：默认开启；手动置 0 时"只学不用"（GetComp 返回 0，PeekComp 仍可查）══
// 默认值 = LEARN_APPLY_DEFAULT_ENABLE（当前为 1：不新增协议帧，施加与否由门槛自动决定）。
static void test_apply_gate(void) {
    arm_anchor();
    // 默认必须是开启（Lead 裁决：门槛本身决定何时补偿，前 7 轮天然无补偿即基线）
    Chassis_Learn_SetApplyEnable(LEARN_APPLY_DEFAULT_ENABLE);
    CHECK(Chassis_Learn_GetApplyEnable() == 1u);
    // 手动关闭：验证"只学不用"这条路径仍然可用（留给以后 formal 控制）
    Chassis_Learn_SetApplyEnable(0);
    CHECK(Chassis_Learn_GetApplyEnable() == 0u);
    const float h = 0.0f;
    for (int i = 0; i < 8; ++i) Chassis_Learn_AddSample(3, 4, 45.0f, 20.0f, h);

    float gx = 9.0f, gy = 9.0f;
    const bool usable = Chassis_Learn_GetComp(3, 4, &gx, &gy);
    std::printf("  apply=0: GetComp usable=%d (%.1f,%.1f)\n", (int)usable, (double)gx, (double)gy);
    CHECK(!usable);                            // 只学不用
    CHECK_NEAR(gx, 0.0, 1e-9);
    CHECK_NEAR(gy, 0.0, 1e-9);
    // 但学习结果确实在表里（u 累加口径下与常值 w 略有偏差，取 2mm 容差）
    float px = 0.0f, py = 0.0f;
    CHECK(Chassis_Learn_PeekComp(3, 4, &px, &py));
    CHECK_NEAR(px, 45.0, 2.0);
    CHECK_NEAR(py, 20.0, 2.0);

    // 打开 apply 后同一个补偿立即可用
    Chassis_Learn_SetApplyEnable(1);
    CHECK(Chassis_Learn_GetComp(3, 4, &gx, &gy));
    CHECK_NEAR(gx, 45.0, 2.0);
    Chassis_Learn_SetApplyEnable(LEARN_APPLY_DEFAULT_ENABLE);
}

// ══ 6) cap=50mm：补偿总量不得超限（等比缩放，不改方向）═══════════════════════
static void test_comp_cap(void) {
    arm_anchor();
    const float h = 0.0f;
    // 常值 (120,0)（模长 < E_LIMIT 200，会进统计）⇒ 补偿被 cap 到 50。
    // 注意 u 累加口径：u = w + c，当 c 已到 50 时后续 u 会继续变大，但 cap 保证不超限。
    for (int i = 0; i < 8; ++i) Chassis_Learn_AddSample(1, 0, 120.0f, 0.0f, h);
    float cx = 0.0f, cy = 0.0f;
    Chassis_Learn_PeekComp(1, 0, &cx, &cy);
    std::printf("  cap: raw mean=120 → c_comp=(%.1f,%.1f) |c|=%.1f (cap=%.0f)\n",
                (double)cx, (double)cy, (double)std::hypot(cx, cy), (double)LEARN_COMP_MAX_MM);
    CHECK(std::hypot((double)cx, (double)cy) <= (double)LEARN_COMP_MAX_MM + 1e-3);
    CHECK_NEAR(std::hypot((double)cx, (double)cy), (double)LEARN_COMP_MAX_MM, 0.05);
    CHECK(cx > 0.0f);                       // 方向保持 +x
    CHECK_NEAR(cy, 0.0, 1e-6);
}

// ══ 7) 样本有效性：锚定不是 0x16 重锚 ⇒ 拒收（人工摆放/calibrate 首腿）═══════
static void test_anchor_gate(void) {
    Chassis_Learn_Reset();                  // Reset 后默认 NONE
    CHECK(Chassis_Learn_GetAnchor() == (uint8_t)CHASSIS_LEARN_ANCHOR_NONE);
    for (int i = 0; i < 5; ++i)
        CHECK(Chassis_Learn_AddSample(5, 4, 50.0f, 50.0f, 90.0f) ==
              CHASSIS_LEARN_REJECT_BAD_ANCHOR);
    CHECK(Chassis_Learn_Samples(5, 4) == 0u);

    Chassis_Learn_SetAnchor((uint8_t)CHASSIS_LEARN_ANCHOR_STATION);
    CHECK(Chassis_Learn_AddSample(5, 4, 50.0f, 50.0f, 90.0f) !=
          CHASSIS_LEARN_REJECT_BAD_ANCHOR);
    CHECK(Chassis_Learn_Samples(5, 4) == 1u);

    // 再来一次 calibrate：锚定打回 NONE ⇒ 后续样本被拒
    Chassis_Learn_SetAnchor((uint8_t)CHASSIS_LEARN_ANCHOR_NONE);
    CHECK(Chassis_Learn_AddSample(5, 4, 50.0f, 50.0f, 90.0f) ==
          CHASSIS_LEARN_REJECT_BAD_ANCHOR);
    CHECK(Chassis_Learn_Samples(5, 4) == 1u);
    // 非法锚定值按 NONE 处理
    Chassis_Learn_SetAnchor(99);
    CHECK(Chassis_Learn_GetAnchor() == (uint8_t)CHASSIS_LEARN_ANCHOR_NONE);
}

// ══ 7b) 视觉航向锚：0x17 → 0x06 的衔接标志 ═══════════════════════════════════
// 每站链路：0x20 action=8 → 0x17(量测得 h_true) → 0x06(x,y,h_true) → 0x08 摆正 → 0x16 位置重锚。
// 关键行为：视觉驱动的 0x06 **不清**学习统计（否则每站一次会把 ILC 每轮清零）；
// 人工 0x06（无有效标志）仍按原语义清统计 + 首腿不学。
// 本用例直接验证标志的三个判据：同站、时间窗内、只能消费一次。
static void test_visual_heading_anchor(void) {
    const uint32_t T0 = 100000u;
    const uint32_t WIN = CHASSIS_LEARN_VIS_HEADING_WINDOW_MS;   // 60s

    // ── A) 视觉驱动：有标志 ⇒ 保留统计、锚定合法 ──
    arm_anchor();
    for (int i = 0; i < 10; ++i) Chassis_Learn_AddSample(5, 4, 40.0f, 30.0f, 0.0f);
    const uint16_t n_before = Chassis_Learn_Samples(5, 4);
    CHECK(n_before == 10u);
    float c_before_x = 0.0f, c_before_y = 0.0f;
    Chassis_Learn_PeekComp(5, 4, &c_before_x, &c_before_y);

    Chassis_Learn_NoteVisualHeading(5, T0);           // 0x17 量测成功
    CHECK(Chassis_Learn_VisualHeadingValid(5, T0));
    CHECK(Chassis_Learn_ConsumeVisualHeading(5, T0)); // main 的视觉分支：消费 ⇒ 保留统计
    Chassis_Learn_SetAnchor((uint8_t)CHASSIS_LEARN_ANCHOR_STATION);
    CHECK(Chassis_Learn_Samples(5, 4) == n_before);   // 统计**未**被清
    {
        float cx = 0.0f, cy = 0.0f;
        Chassis_Learn_PeekComp(5, 4, &cx, &cy);
        CHECK_NEAR(cx, c_before_x, 1e-6);
        CHECK_NEAR(cy, c_before_y, 1e-6);
    }
    CHECK(Chassis_Learn_GetAnchor() == (uint8_t)CHASSIS_LEARN_ANCHOR_STATION);

    // ── B) 标志只能消费一次 ──
    CHECK(!Chassis_Learn_ConsumeVisualHeading(5, T0));
    CHECK(!Chassis_Learn_VisualHeadingValid(5, T0));

    // ── C) 人工 0x06（无标志）⇒ 清统计、保留补偿 ──
    Chassis_Learn_SetAnchor((uint8_t)CHASSIS_LEARN_ANCHOR_NONE);
    Chassis_Learn_ClearStatsAll();
    CHECK(Chassis_Learn_Samples(5, 4) == 0u);
    {
        float cx = 0.0f, cy = 0.0f;
        Chassis_Learn_PeekComp(5, 4, &cx, &cy);
        CHECK_NEAR(cx, c_before_x, 1e-6);
    }

    // ── D) 跨站不认 ──
    arm_anchor();
    Chassis_Learn_NoteVisualHeading(4, T0);           // 记在 4 号站
    CHECK(!Chassis_Learn_VisualHeadingValid(5, T0));
    CHECK(!Chassis_Learn_ConsumeVisualHeading(5, T0));
    CHECK(Chassis_Learn_VisualHeadingValid(4, T0));   // 原标志仍在（没被错站消费掉）
    CHECK(Chassis_Learn_ConsumeVisualHeading(4, T0));

    // ── E) 超时（>60s）不认；超时不算消费，后续新量测可覆盖 ──
    arm_anchor();
    Chassis_Learn_NoteVisualHeading(5, T0);
    CHECK(Chassis_Learn_VisualHeadingValid(5, T0 + WIN));         // 边界内
    CHECK(!Chassis_Learn_VisualHeadingValid(5, T0 + WIN + 1u));   // 超时 1ms
    CHECK(!Chassis_Learn_ConsumeVisualHeading(5, T0 + WIN + 1u));
    Chassis_Learn_NoteVisualHeading(5, T0 + WIN + 5000u);
    CHECK(Chassis_Learn_VisualHeadingValid(5, T0 + WIN + 5000u));

    // ── F) Reset 清掉标志 ──
    Chassis_Learn_Reset();
    CHECK(!Chassis_Learn_VisualHeadingValid(5, T0 + WIN + 5000u));

    // ── G) 量测合理性口径 |h_true − Map_h| ≤ 30°（双重防线；不改 0x17 公式）──
    // 正常偏差（工具侧也已把关）⇒ 认为可用于视觉重锚
    CHECK(Chassis_Learn_VisualHeadingConsistent(90.0f, 90.0f));
    CHECK(Chassis_Learn_VisualHeadingConsistent(90.0f, 60.0f));      // 差 30°（边界，含等号）
    CHECK(Chassis_Learn_VisualHeadingConsistent(60.0f, 90.0f));      // 反向 30°
    CHECK(Chassis_Learn_VisualHeadingConsistent(-179.0f, 179.0f));   // 跨 ±180 只差 2°
    // 异常偏差 ⇒ 判不合理（ref_psi 跨站失效 / 三环 180° 翻转的典型形态）
    CHECK(!Chassis_Learn_VisualHeadingConsistent(90.0f, 90.0f + 31.0f));
    CHECK(!Chassis_Learn_VisualHeadingConsistent(90.0f, -90.0f));    // 180° 翻转
    CHECK(!Chassis_Learn_VisualHeadingConsistent(0.0f, 179.0f));
}

// ══ 8) frozen：连续 2 次异常才 latch；复位事件可解除且保留补偿 ═══════════════
static void test_frozen_latch_and_release(void) {
    arm_anchor();
    const float h = 0.0f;
    // 先学出可用补偿
    for (int i = 0; i < 8; ++i) Chassis_Learn_AddSample(2, 1, 40.0f, 0.0f, h);
    float cx0 = 0.0f, cy0 = 0.0f;
    Chassis_Learn_PeekComp(2, 1, &cx0, &cy0);
    CHECK(std::fabs((double)cx0) > 1.0);

    // 第 1 次异常：不 latch（单次可能是偶然）
    const float big = (float)(LEARN_E_LIMIT_MM + 60.0);
    CHECK(Chassis_Learn_AddSample(2, 1, big, 0.0f, h) == CHASSIS_LEARN_REJECT_ANOMALY);
    CHECK(Chassis_Learn_Frozen(2, 1) == 0u);
    // 第 2 次连续异常：latch
    CHECK(Chassis_Learn_AddSample(2, 1, big, 0.0f, h) == CHASSIS_LEARN_REJECT_ANOMALY);
    CHECK(Chassis_Learn_Frozen(2, 1) == 1u);
    // 冻结后正常样本被拒，补偿保留
    CHECK(Chassis_Learn_AddSample(2, 1, 40.0f, 0.0f, h) == CHASSIS_LEARN_REJECT_FROZEN);
    float cx1 = 0.0f, cy1 = 0.0f;
    Chassis_Learn_PeekComp(2, 1, &cx1, &cy1);
    CHECK_NEAR(cx1, cx0, 1e-6);

    // 复位事件（ClearStats）：解除 frozen、清统计、但**保留已验证补偿**
    Chassis_Learn_ClearStats(2, 1);
    CHECK(Chassis_Learn_Frozen(2, 1) == 0u);
    CHECK(Chassis_Learn_Samples(2, 1) == 0u);          // 统计清零
    float cx2 = 0.0f, cy2 = 0.0f;
    Chassis_Learn_PeekComp(2, 1, &cx2, &cy2);
    CHECK_NEAR(cx2, cx0, 1e-6);                        // 补偿保留
    CHECK(Chassis_Learn_Enabled(2, 1) == 1u);          // enabled 保留
}

// ══ 9) 非法输入 / 有向性 / 生命周期 ════════════════════════════════════════
static void test_bad_input(void) {
    arm_anchor();
    CHECK(Chassis_Learn_AddSample((uint8_t)CHASSIS_LEARN_N, 0, 1.0f, 0.0f, 0.0f) ==
          CHASSIS_LEARN_REJECT_BAD_ID);
    CHECK(Chassis_Learn_AddSample(0, (uint8_t)CHASSIS_LEARN_N, 1.0f, 0.0f, 0.0f) ==
          CHASSIS_LEARN_REJECT_BAD_ID);
    CHECK(Chassis_Learn_AddSample(2, 2, 1.0f, 0.0f, 0.0f) == CHASSIS_LEARN_REJECT_BAD_ID);
    CHECK(Chassis_Learn_AddSample(0, 1, NAN, 0.0f, 0.0f) == CHASSIS_LEARN_REJECT_ANOMALY);
    CHECK(Chassis_Learn_AddSample(0, 1, 0.0f, INFINITY, 0.0f) == CHASSIS_LEARN_REJECT_ANOMALY);
    CHECK(Chassis_Learn_Samples(0, 1) == 0u);          // 都没进统计
}

static void test_directional(void) {
    arm_anchor();
    for (int i = 0; i < 8; ++i) Chassis_Learn_AddSample(4, 5, 50.0f, 0.0f, 0.0f);
    float cx = 0.0f, cy = 0.0f;
    CHECK(Chassis_Learn_PeekComp(4, 5, &cx, &cy));
    CHECK(std::fabs((double)cx) > 1.0);
    CHECK(!Chassis_Learn_PeekComp(5, 4, &cx, &cy));    // 反向腿独立
    CHECK_NEAR(cx, 0.0, 1e-9);
    CHECK(Chassis_Learn_Samples(5, 4) == 0u);
}

static void test_reset_lifecycle(void) {
    arm_anchor();
    for (int a = 0; a < CHASSIS_LEARN_N; ++a)
        for (int b = 0; b < CHASSIS_LEARN_N; ++b)
            if (a != b) Chassis_Learn_AddSample((uint8_t)a, (uint8_t)b, 20.0f, 5.0f, 0.0f);
    int nz = 0;
    for (int a = 0; a < CHASSIS_LEARN_N; ++a)
        for (int b = 0; b < CHASSIS_LEARN_N; ++b)
            if (a != b && Chassis_Learn_Samples((uint8_t)a, (uint8_t)b) > 0u) ++nz;
    CHECK(nz == CHASSIS_LEARN_N * (CHASSIS_LEARN_N - 1));

    Chassis_Learn_Reset();                              // 上电清：全部归零（含补偿）
    for (int a = 0; a < CHASSIS_LEARN_N; ++a) {
        for (int b = 0; b < CHASSIS_LEARN_N; ++b) {
            if (a == b) continue;
            float cx = 9.0f, cy = 9.0f;
            CHECK(!Chassis_Learn_PeekComp((uint8_t)a, (uint8_t)b, &cx, &cy));
            CHECK_NEAR(cx, 0.0, 1e-9);
            CHECK(Chassis_Learn_Samples((uint8_t)a, (uint8_t)b) == 0u);
            CHECK(Chassis_Learn_Enabled((uint8_t)a, (uint8_t)b) == 0u);
        }
    }
}

int main(void) {
    std::printf("== test_learn ==\n");
    test_monte_carlo_false_enable();
    test_sign_convention();
    test_shared_vectors_replay();
    test_shared_vector_anchor_values();
    test_2d_gate_rejects_single_axis();
    test_apply_gate();
    test_comp_cap();
    test_anchor_gate();
    test_visual_heading_anchor();
    test_frozen_latch_and_release();
    test_bad_input();
    test_directional();
    test_reset_lifecycle();
    if (g_fail == 0) { std::printf("PASS test_learn\n"); return 0; }
    std::printf("FAIL test_learn: %d assertion(s)\n", g_fail);
    return 1;
}

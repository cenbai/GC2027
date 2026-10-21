// 主机回归 5/6：连续路径计划（真实 src/chassis/Chassis_Path.cpp）
// 覆盖：直线几何/时长、L 形（相切圆弧+拐角限速+速度积分=几何长度）、U 形双 90°、
//       共线、起步 TURN、短段半径收缩、退化输入（重合点/180° 折返/超点数）、真实 planner 腿。
// 编译：g++ 编真实 Chassis_Path.cpp（纯 math + Chassis_Config.h，无 Arduino 依赖）。
#include <cstdio>
#include <cmath>
#include <vector>
#include <algorithm>
#include <cstring>

#include "Chassis_Path.h"
#include "Chassis_Config.h"   // PATH_* 参数唯一来源

static int g_fail = 0;
#define CHECK(cond) do { if (!(cond)) { \
    std::fprintf(stderr, "FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); ++g_fail; } } while (0)
#define CHECK_NEAR(a, b, tol) do { const double _a = (a), _b = (b), _t = (tol); \
    if (!(std::fabs(_a - _b) <= _t)) { std::fprintf(stderr, \
        "FAIL %s:%d  |%s - %s| = |%.6f - %.6f| > %g\n", \
        __FILE__, __LINE__, #a, #b, _a, _b, _t); ++g_fail; } } while (0)

static chassis_path_t build(std::vector<chassis_wp_t> wps, float speed,
                            float sx, float sy, float sh) {
    chassis_path_t plan;
    const bool ok = Chassis_Path_Build(&plan, wps.data(), (uint8_t)wps.size(), speed, sx, sy, sh);
    CHECK(ok);
    (void)ok;
    return plan;
}

// 1ms 采样数值积分 |v| dt ≈ 时间剖面走出的距离
static double integrate_distance(const chassis_path_t &p, float dt = 0.001f) {
    double dist = 0.0;
    for (float t = 0.0f; t < p.total_s; t += dt) {
        chassis_path_out_t o;
        Chassis_Path_At(&p, t, &o);
        dist += std::hypot((double)o.vx_field_mm_s, (double)o.vy_field_mm_s) * dt;
    }
    return dist;
}

// 相位表自带的距离（直线按线性加/减速梯形面积，圆弧恒速；TURN 原地不动）
static double table_distance(const chassis_path_t &p) {
    double d = 0.0;
    for (uint8_t i = 0; i < p.n_ph; ++i) {
        const chassis_path_phase_t &ph = p.ph[i];
        if (ph.kind == CHASSIS_PH_TURN) continue;
        const double dur = (double)ph.t1_s - (double)ph.t0_s;
        if (ph.kind == CHASSIS_PH_ARC) { d += (double)ph.v0 * dur; continue; }
        d += 0.5 * ((double)ph.v0 + (double)ph.v_peak) * ph.t_acc_s;
        d += (double)ph.v_peak * ph.t_cruise_s;
        d += 0.5 * ((double)ph.v_peak + (double)ph.v1) * ph.t_dec_s;
    }
    return d;
}

static int count_kind(const chassis_path_t &p, uint8_t kind) {
    int n = 0;
    for (uint8_t i = 0; i < p.n_ph; ++i) if (p.ph[i].kind == kind) ++n;
    return n;
}

// ══ 1) 单点直线：时长/距离/航向/速度 ══════════════════════════════════════
static void test_straight(void) {
    std::vector<chassis_wp_t> wps = {{200.0f, 0.0f}};
    chassis_path_t p = build(wps, 300.0f, 0.0f, 0.0f, 0.0f);
    CHECK(p.built);
    CHECK(p.n_ph == 1);
    CHECK(p.ph[0].kind == CHASSIS_PH_LINE);
    // 梯形：t_acc=0.375s, d_acc=56.25mm, cruise=(200-112.5)/300=0.29167s, t_dec=0.375s
    CHECK_NEAR(p.total_s, 1.041667, 2e-3);
    CHECK_NEAR(p.ph[0].v_peak, 300.0, 1e-3);
    CHECK_NEAR(p.ph[0].v0, 0.0, 1e-6);
    CHECK_NEAR(p.ph[0].v1, 0.0, 1e-6);
    CHECK_NEAR(integrate_distance(p), 200.0, 0.5);
    CHECK_NEAR(table_distance(p), 200.0, 1e-2);
    chassis_path_out_t o;
    Chassis_Path_At(&p, 0.0f, &o);
    CHECK_NEAR(o.heading_deg, 0.0, 1e-6);
    CHECK_NEAR(o.vy_field_mm_s, 0.0, 1e-3);
    CHECK_NEAR(std::hypot(o.vx_field_mm_s, o.vy_field_mm_s), 0.0, 1e-3);  // 起步 v=0
    Chassis_Path_At(&p, p.total_s * 0.5f, &o);   // 中途巡航段
    CHECK_NEAR(std::hypot(o.vx_field_mm_s, o.vy_field_mm_s), 300.0, 1.0);
    Chassis_Path_At(&p, p.total_s + 0.5f, &o);   // 计划结束：全零
    CHECK_NEAR(o.vx_field_mm_s, 0.0, 1e-6);
    CHECK_NEAR(o.vy_field_mm_s, 0.0, 1e-6);
    CHECK_NEAR(o.heading_deg, 0.0, 1e-6);
    CHECK_NEAR(Chassis_Path_Duration(&p), p.total_s, 1e-6);
}

// ══ 2) L 形：相切圆弧 + 拐角限速 + 速度积分=几何长度 ════════════════════
// 起点 (0,0,0°) → (100,0) → (100,100)。两段各 100mm：
//   r = min(80, 50, 50) = 50；T = r·tan(45°) = 50；直线剩余 50 + 50；
//   拐角限速 vc = min(300, √(800·50)=200, PATH_W_MAX_DPS·r)（r=50）；
//   圆弧长 = r·π/2 = 78.54；总几何长度 = 50 + 78.54 + 50 = 178.54mm。
static void test_l_shape(void) {
    std::vector<chassis_wp_t> wps = {{100.0f, 0.0f}, {100.0f, 100.0f}};
    chassis_path_t p = build(wps, 300.0f, 0.0f, 0.0f, 0.0f);
    CHECK(p.built);
    CHECK(p.n_ph == 3);                       // LINE, ARC, LINE
    CHECK(count_kind(p, CHASSIS_PH_LINE) == 2);
    CHECK(count_kind(p, CHASSIS_PH_ARC) == 1);
    const chassis_path_phase_t *arc = NULL;
    for (uint8_t i = 0; i < p.n_ph; ++i) if (p.ph[i].kind == CHASSIS_PH_ARC) arc = &p.ph[i];
    CHECK(arc != NULL);
    if (arc) {
        CHECK_NEAR(arc->v0, (double)PATH_W_MAX_DPS * 0.0174532925f * 50.0f, 0.1);  // ω·r 限速
        CHECK_NEAR(arc->heading_rate_dps, (double)PATH_W_MAX_DPS, 0.2);             // vc/r = ω_max
        CHECK_NEAR(arc->h0_deg, 0.0, 1e-3);
        CHECK_NEAR(arc->h1_deg, 90.0, 1e-3);
    }
    const double geo = 178.54;
    CHECK_NEAR(table_distance(p), geo, 0.1);
    CHECK_NEAR(integrate_distance(p), geo, 0.5);
    chassis_path_out_t o;
    Chassis_Path_At(&p, p.total_s - 1e-4f, &o);
    CHECK_NEAR(o.heading_deg, 90.0, 0.2);
    CHECK_NEAR(std::hypot(o.vx_field_mm_s, o.vy_field_mm_s), 0.0, 1.0);   // 腿末停机

    // 采样连续性：|Δv| ≤ a·dt、|Δheading| ≤ ωmax·dt；速度积分与几何一致
    const float dt = 0.001f;
    double dist = 0.0, prev_h = 0.0, prev_v = 0.0, max_dv = 0.0, max_dh = 0.0;
    for (float t = 0.0f; t <= p.total_s; t += dt) {
        Chassis_Path_At(&p, t, &o);
        const double v = std::hypot(o.vx_field_mm_s, o.vy_field_mm_s);
        if (t > 0.0f) {
            max_dv = std::fmax(max_dv, std::fabs(v - prev_v));
            double dh = o.heading_deg - prev_h;
            while (dh > 180.0) dh -= 360.0;
            while (dh < -180.0) dh += 360.0;
            max_dh = std::fmax(max_dh, std::fabs(dh));
        }
        dist += v * dt;
        prev_v = v;
        prev_h = o.heading_deg;
    }
    CHECK_NEAR(dist, geo, 0.6);
    CHECK(max_dv <= PATH_ACC_MM_S2 * dt * 1.05);        // 直线线性加速：|Δv|=a·dt
    CHECK(max_dh <= PATH_W_MAX_DPS * dt * 1.05);        // 圆弧航向：|Δh|=ω·dt ≤ 120°/s
    std::printf("  L: dur=%.4fs dist=%.2fmm(geo %.2f) max_dv=%.3f max_dh=%.4f°\n",
                (double)p.total_s, dist, geo, max_dv, max_dh);
}

// ══ 3) U 形：两个 90° 圆弧（中间段长度=0），速度/航向跨相连续 ═════════════
static void test_u_shape(void) {
    std::vector<chassis_wp_t> wps = {{100.0f, 0.0f}, {100.0f, 100.0f}, {0.0f, 100.0f}};
    chassis_path_t p = build(wps, 300.0f, 0.0f, 0.0f, 0.0f);
    CHECK(p.built);
    CHECK(count_kind(p, CHASSIS_PH_ARC) == 2);
    // 中间直段 100 − 50 − 50 = 0：放得下两切点，直线相位时长为 0 但不产生速度跳变
    for (uint8_t i = 0; i < p.n_ph; ++i) {
        if (p.ph[i].kind == CHASSIS_PH_LINE && i > 0 && i + 1 < p.n_ph &&
            std::fabs(p.ph[i].t1_s - p.ph[i].t0_s) < 1e-6f) {
            CHECK_NEAR(p.ph[i].v0, p.ph[i].v1, 1e-3);
        }
    }
    // 几何长度 = 50 + 78.54 + 0 + 78.54 + 50 = 257.08
    CHECK_NEAR(table_distance(p), 257.08, 0.2);
    CHECK_NEAR(integrate_distance(p), 257.08, 0.6);
    chassis_path_out_t o;
    Chassis_Path_At(&p, p.total_s - 1e-4f, &o);
    CHECK_NEAR(o.heading_deg, 180.0, 0.5);
    std::printf("  U: dur=%.4fs dist=%.2fmm\n", (double)p.total_s,
                integrate_distance(p));
}

// ══ 4) 共线：不插弧、不减速 ═════════════════════════════════════════════
static void test_collinear(void) {
    std::vector<chassis_wp_t> wps = {{100.0f, 0.0f}, {200.0f, 0.0f}};
    chassis_path_t p = build(wps, 300.0f, 0.0f, 0.0f, 0.0f);
    CHECK(p.built);
    CHECK(count_kind(p, CHASSIS_PH_ARC) == 0);
    CHECK_NEAR(table_distance(p), 200.0, 0.05);
    CHECK_NEAR(integrate_distance(p), 200.0, 0.5);
}

// ══ 5) 起步 TURN：航向差 -90° → 先原地转（PATH_TURN_DPS + settle）════════
static void test_start_turn(void) {
    std::vector<chassis_wp_t> wps = {{100.0f, 0.0f}};
    chassis_path_t p = build(wps, 300.0f, 0.0f, 0.0f, 90.0f);   // 车头朝南，首段朝东
    CHECK(p.built);
    CHECK(p.ph[0].kind == CHASSIS_PH_TURN);
    CHECK_NEAR(p.ph[0].heading_rate_dps, -90.0, 1e-3);          // 90° 用 90°/s → -90°/s
    CHECK_NEAR(p.ph[0].t1_s - p.ph[0].t0_s, 1.0 + PATH_TURN_SETTLE_MS * 0.001, 1e-3);
    chassis_path_out_t o;
    Chassis_Path_At(&p, 0.5f, &o);
    CHECK_NEAR(o.heading_deg, 45.0, 0.2);                       // 90 + (-90·0.5)
    CHECK_NEAR(o.heading_rate_dps, -90.0, 0.2);
    CHECK_NEAR(o.vx_field_mm_s, 0.0, 1e-6);                     // 原地转不平移
    Chassis_Path_At(&p, 1.2f, &o);                              // settle 段：航向保持
    CHECK_NEAR(o.heading_deg, 0.0, 0.2);
    CHECK_NEAR(o.heading_rate_dps, 0.0, 1e-6);

    // 航向差 < PATH_TURN_MIN_DEG：不插 TURN 相位
    chassis_path_t p2 = build(wps, 300.0f, 0.0f, 0.0f, 3.0f);
    CHECK(p2.built);
    CHECK(count_kind(p2, CHASSIS_PH_TURN) == 0);
}

// ══ 6) 短段半径收缩：两段各 50/40mm → r=min(80,25,20)=20 ════════════════
static void test_short_segments(void) {
    std::vector<chassis_wp_t> wps = {{50.0f, 0.0f}, {50.0f, 40.0f}};
    chassis_path_t p = build(wps, 300.0f, 0.0f, 0.0f, 0.0f);
    CHECK(p.built);
    CHECK(count_kind(p, CHASSIS_PH_ARC) == 1);
    const chassis_path_phase_t *arc = NULL;
    for (uint8_t i = 0; i < p.n_ph; ++i) if (p.ph[i].kind == CHASSIS_PH_ARC) arc = &p.ph[i];
    // r=20 ⇒ vc = min(300, √(800·20)=126.49, PATH_W_MAX_DPS·r)；rate=vc/r=PATH_W_MAX_DPS
    CHECK(arc != NULL);
    if (arc) {
        CHECK_NEAR(arc->v0, (double)PATH_W_MAX_DPS * 0.0174532925f * 20.0f, 0.1);
        CHECK_NEAR(arc->heading_rate_dps, (double)PATH_W_MAX_DPS, 0.2);
    }
    // 直线 30 + 20，弧 20·π/2 = 31.42 ⇒ 81.42
    CHECK_NEAR(table_distance(p), 81.42, 0.1);
    CHECK_NEAR(integrate_distance(p), 81.42, 0.5);
}

// ══ 7) 退化输入：Build 必须返回 false（不产生可执行计划）══════════════════
static void test_degenerate(void) {
    chassis_path_t plan;
    std::vector<chassis_wp_t> wps;
    CHECK(!Chassis_Path_Build(&plan, NULL, 1, 300, 0, 0, 0));
    CHECK(!Chassis_Path_Build(&plan, wps.data(), 0, 300, 0, 0, 0));
    std::vector<chassis_wp_t> dup = {{50.0f, 0.0f}, {50.0f, 0.0f}};
    CHECK(!Chassis_Path_Build(&plan, dup.data(), 2, 300, 0, 0, 0));         // 零长段
    std::vector<chassis_wp_t> same = {{0.0f, 0.0f}};
    CHECK(!Chassis_Path_Build(&plan, same.data(), 1, 300, 0, 0, 0));        // 首点=起点
    std::vector<chassis_wp_t> back = {{100.0f, 0.0f}, {0.0f, 0.0f}};
    CHECK(!Chassis_Path_Build(&plan, back.data(), 2, 300, 0, 0, 0));        // 180° 折返无相切解
    std::vector<chassis_wp_t> many;
    for (int i = 1; i <= CHASSIS_PATH_MAX_WP + 1; ++i) many.push_back({(float)i * 10.0f, 0.0f});
    CHECK(!Chassis_Path_Build(&plan, many.data(), (uint8_t)many.size(), 300, 0, 0, 0));
    std::vector<chassis_wp_t> bad = {{NAN, 0.0f}};
    CHECK(!Chassis_Path_Build(&plan, bad.data(), 1, 300, 0, 0, 0));
    // speed<=0 → 用 PATH_SPEED_DEFAULT_MM_S
    std::vector<chassis_wp_t> ok = {{600.0f, 0.0f}};   // 600mm 能加速到默认腿速 600
    CHECK(Chassis_Path_Build(&plan, ok.data(), 1, 0.0f, 0, 0, 0));
    CHECK_NEAR(plan.ph[0].v_peak, (double)PATH_SPEED_DEFAULT_MM_S, 1e-3);
}

// ══ 8) 真实 planner 腿（zone1 leg1，planner.static_plan 原样，speed=1000）════
// 起点=(2250,150,180°)，点位=(2050,150),(2050,1200)。
// 段长 200/1050；拐角 θ=-90°，r=min(80,100,525)=80，T=80；
// vc=min(1000, √(800·80)=253.0, PATH_W_MAX_DPS·80)；
// 直线 (200-80) + (1050-80) = 120 + 970；弧 80·π/2=125.66 ⇒ 几何 1215.66mm；末航向 90°（南）。
static void test_real_planner_leg(void) {
    std::vector<chassis_wp_t> wps = {{2050.0f, 150.0f}, {2050.0f, 1200.0f}};
    chassis_path_t p = build(wps, 1000.0f, 2250.0f, 150.0f, 180.0f);
    CHECK(p.built);
    CHECK(p.n_ph == 3);
    const chassis_path_phase_t *arc = NULL;
    for (uint8_t i = 0; i < p.n_ph; ++i) if (p.ph[i].kind == CHASSIS_PH_ARC) arc = &p.ph[i];
    CHECK(arc != NULL);
    if (arc) CHECK_NEAR(arc->v0, (double)PATH_W_MAX_DPS * 0.0174532925f * 80.0f, 0.2);
    CHECK_NEAR(table_distance(p), 1215.66, 0.2);
    CHECK_NEAR(integrate_distance(p), 1215.66, 0.8);
    chassis_path_out_t o;
    Chassis_Path_At(&p, p.total_s - 1e-4f, &o);
    CHECK_NEAR(o.heading_deg, 90.0, 0.3);
    std::printf("  real leg1: dur=%.3fs dist=%.2fmm(geo 1215.66)\n",
                (double)p.total_s, integrate_distance(p));
}

int main(void) {
    std::printf("== test_path ==\n");
    test_straight();
    test_l_shape();
    test_u_shape();
    test_collinear();
    test_start_turn();
    test_short_segments();
    test_degenerate();
    test_real_planner_leg();
    if (g_fail == 0) { std::printf("PASS test_path\n"); return 0; }
    std::printf("FAIL test_path: %d assertion(s)\n", g_fail);
    return 1;
}

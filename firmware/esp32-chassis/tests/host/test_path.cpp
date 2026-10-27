// 主机回归：连续路径计划（真实 src/chassis/Chassis_Path.cpp）
//
// 覆盖（LANDING_CONTRACT.md §4 G1/G2/G3 的可复现数字 + 本模块契约）：
//   · 几何：单拐直角 / 连续多拐 / 真实 route 腿 / 共线点 / 2 点腿 / 末段直线 tail；
//   · 航向：宽区窗口 90°/180°、窄区窗口（时长不够 ⇒ 整腿限速二分）、窗口外 ω=0、
//           tail 段内航向恒为到站航向、h_end=NAN ⇒ 末段方向；
//   · 退化输入：0 点 / NULL / 重合点 / 超点数 / NaN / 折返尖点；
//   · 确定性：两次编译逐字节一致；
//   · 数值断言（合同 §4）：
//       G1 相邻 5mm 弧长采样 max|Δκ| ≤ 5e-4 1/mm；
//       G2 |ω| ≤ 180°/s、|ω̇| ≤ 496°/s²、2ms 采样 max|Δω| ≤ 1.0°/s；
//       G3 末点位置误差 ≤ 0.5mm、末航向误差 ≤ 0.5°、∫ω dt 与 Δψ 误差 ≤ 0.05°；
//       速度约束 v ≤ 限速、|a| ≤ PATH_ACC/DEC、横向 |v²κ| ≤ PATH_LAT_ACC；
//       起点/末点精确、∫v dt = 整腿弧长、共线/2 点腿为精确直线；
//       chassis_path_t ≤ 1536B（合同 §3.1 上限 2KB，工程预算按 1.5KB 守）。
// 编译：g++ 编真实 Chassis_Path.cpp（纯 math/string + Chassis_Config.h，无 Arduino 依赖）。
#include <cstdio>
#include <cmath>
#include <cstring>
#include <vector>
#include <algorithm>

#include "Chassis_Path.h"
#include "Chassis_Config.h"   // PATH_* 参数唯一来源

static int g_fail = 0;
#define CHECK(cond) do { if (!(cond)) { \
    std::fprintf(stderr, "FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); ++g_fail; } } while (0)
#define CHECK_NEAR(a, b, tol) do { const double _a = (a), _b = (b), _t = (tol); \
    if (!(std::fabs(_a - _b) <= _t)) { std::fprintf(stderr, \
        "FAIL %s:%d  |%s - %s| = |%.9f - %.9f| > %g\n", \
        __FILE__, __LINE__, #a, #b, _a, _b, _t); ++g_fail; } } while (0)
#define CHECK_LE(a, b) do { const double _a = (a), _b = (b); \
    if (!(_a <= _b)) { std::fprintf(stderr, "FAIL %s:%d  %s = %.9f > %s = %.9f\n", \
        __FILE__, __LINE__, #a, _a, #b, _b); ++g_fail; } } while (0)

static const double D2R = 0.017453292519943295;
static const double R2D = 57.29577951308232;

static double wrap180d(double d) {
    while (d > 180.0) d -= 360.0;
    while (d <= -180.0) d += 360.0;
    return d;
}

// 轮速加速度/转向半径口径的航向角加速率上界（独立于实现再算一遍）：
// PATH_WHEEL_ACC_MM_S2 / TURN_RADIUS_MM = rad/s²，×180/π = °/s²
static const double W_DOT_LIMIT = (double)PATH_WHEEL_ACC_MM_S2 / (double)TURN_RADIUS_MM * R2D;

// ── 采样/不变量扫描 ───────────────────────────────────────────────────────
struct Scan {
    double end_x = 0, end_y = 0;        // 2ms 中点积分得到的末点
    double end_tan_deg = 0;             // 末点路径切向
    double end_heading = 0;
    double s_total = 0;                 // ∫v dt（应 = 整腿弧长）
    double dh_int = 0;                  // ∫ω dt
    double max_v = 0, max_a = 0, max_lat = 0;
    double max_w = 0, max_wdot = 0, max_dom_2ms = 0;
    double rot_s0 = -1, rot_s1 = -1;    // |ω|>0.01 的弧长范围
    double kappa_max = 0;
    double t_rot0 = -1, t_rot1 = -1;
};

// dt 采样（默认 2ms，与执行端控制拍一致）：位置用中点积分，速度/加速度/横向加速度/ω 取拍值。
static void scan_path(const chassis_path_t &p, double sx, double sy, Scan *out,
                      double dt = 0.002) {
    Scan r;
    chassis_path_out_t o;
    double x = sx, y = sy, s = 0.0, dh = 0.0;
    double vp = 0.0, wp = 0.0;
    const int n = (int)(p.total_s / dt) + 2;
    bool have = false;
    for (int i = 0; i <= n; ++i) {
        double t = (double)i * dt;
        if (t > (double)p.total_s) t = (double)p.total_s;
        Chassis_Path_At(&p, (float)t, &o);
        const double v = std::hypot((double)o.vx_field_mm_s, (double)o.vy_field_mm_s);
        const double tan = std::atan2((double)o.vy_field_mm_s, (double)o.vx_field_mm_s);
        const double wk = (double)o.heading_rate_dps;
        if (v > r.max_v) r.max_v = v;
        if (std::fabs(wk) > r.max_w) r.max_w = std::fabs(wk);
        const double ak = std::fabs((double)o.kappa_1_mm);
        if (ak > r.kappa_max) r.kappa_max = ak;
        if (v * v * ak > r.max_lat) r.max_lat = v * v * ak;
        if (have) {
            r.max_a = std::max(r.max_a, std::fabs(v - vp) / dt);
            r.max_wdot = std::max(r.max_wdot, std::fabs(wk - wp) / dt);
            r.max_dom_2ms = std::max(r.max_dom_2ms, std::fabs(wk - wp));
        }
        if (std::fabs(wk) > 0.01) {
            if (r.rot_s0 < 0) { r.rot_s0 = s; r.t_rot0 = t; }
            r.rot_s1 = s;
            r.t_rot1 = t;
        }
        dh += wk * dt;
        // 中点积分位置与弧长（v 段内线性 ⇒ 梯形/中点都精确）
        const double tm = t + 0.5 * dt;
        chassis_path_out_t om;
        Chassis_Path_At(&p, (float)((tm > (double)p.total_s) ? (double)p.total_s : tm), &om);
        const double vm = std::hypot((double)om.vx_field_mm_s, (double)om.vy_field_mm_s);
        x += (double)om.vx_field_mm_s * dt;
        y += (double)om.vy_field_mm_s * dt;
        s += vm * dt;
        vp = v; wp = wk; have = true;
        if (t >= (double)p.total_s) break;
    }
    r.end_x = x; r.end_y = y;
    r.end_heading = (double)o.heading_deg;
    r.end_tan_deg = (double)o.heading_deg;
    r.s_total = s;
    r.dh_int = dh;
    *out = r;
}

// G1：按弧长 5mm 重采样 max|Δκ|（只用公开 API：细步长积分 s(t) + 线性插值定位 5mm 刻线）
static double measure_g1(const chassis_path_t &p) {
    const double dt = 2.0e-4;
    chassis_path_out_t o;
    Chassis_Path_At(&p, 0.0f, &o);
    double t = 0.0, s = 0.0;
    double vprev = std::hypot((double)o.vx_field_mm_s, (double)o.vy_field_mm_s);
    double next = 5.0, kprev_mark = 0.0, maxdk = 0.0;
    bool have = false;
    int guard = 0;
    while (t < (double)p.total_s && guard++ < 4000000) {
        const double t2 = std::min(t + dt, (double)p.total_s);
        Chassis_Path_At(&p, (float)t2, &o);
        const double v = std::hypot((double)o.vx_field_mm_s, (double)o.vy_field_mm_s);
        const double ds = 0.5 * (vprev + v) * (t2 - t);
        const double s2 = s + ds;
        while (next <= s2 + 1e-12) {
            const double frac = (ds > 1e-12) ? ((next - s) / ds) : 0.0;
            const double tt = t + frac * (t2 - t);
            chassis_path_out_t om;
            Chassis_Path_At(&p, (float)tt, &om);
            const double kk = (double)om.kappa_1_mm;
            if (have) maxdk = std::max(maxdk, std::fabs(kk - kprev_mark));
            kprev_mark = kk; have = true;
            next += 5.0;
        }
        t = t2; s = s2;
        vprev = v;
    }
    return maxdk;
}

// 1mm 弧长重采样 max|Δκ|（C2/κ 连续性细查；上限 = dκ/ds·1mm）
static double measure_dkappa_1mm(const chassis_path_t &p) {
    const double dt = 4.0e-5;
    chassis_path_out_t o;
    Chassis_Path_At(&p, 0.0f, &o);
    double t = 0.0, s = 0.0;
    double vprev = std::hypot((double)o.vx_field_mm_s, (double)o.vy_field_mm_s);
    double next = 1.0, kprev_mark = 0.0, maxdk = 0.0;
    bool have = false;
    int guard = 0;
    while (t < (double)p.total_s && guard++ < 4000000) {
        const double t2 = std::min(t + dt, (double)p.total_s);
        Chassis_Path_At(&p, (float)t2, &o);
        const double v = std::hypot((double)o.vx_field_mm_s, (double)o.vy_field_mm_s);
        const double ds = 0.5 * (vprev + v) * (t2 - t);
        const double s2 = s + ds;
        while (next <= s2 + 1e-12) {
            const double frac = (ds > 1e-12) ? ((next - s) / ds) : 0.0;
            const double tt = t + frac * (t2 - t);
            chassis_path_out_t om;
            Chassis_Path_At(&p, (float)tt, &om);
            const double kk = (double)om.kappa_1_mm;
            if (have) maxdk = std::max(maxdk, std::fabs(kk - kprev_mark));
            kprev_mark = kk; have = true;
            next += 1.0;
        }
        t = t2; s = s2;
        vprev = v;
    }
    return maxdk;
}

static double max_abs_heading_step_2ms(const chassis_path_t &p) {
    chassis_path_out_t a, b;
    double worst = 0.0;
    const double dt = 0.002;
    Chassis_Path_At(&p, 0.0f, &a);
    int n = (int)(p.total_s / dt) + 1;
    for (int i = 1; i <= n; ++i) {
        double t = std::min((double)i * dt, (double)p.total_s);
        Chassis_Path_At(&p, (float)t, &b);
        worst = std::max(worst, std::fabs(wrap180d((double)b.heading_deg - (double)a.heading_deg)));
        a = b;
    }
    return worst;
}

// ── 契约不变量统一检查（G1/G2/G3 + 速度约束 + 窗口语义）────────────────────
// end_x/end_y：期望末点（最后一个点位）；end_h：期望末航向（NAN 时不检查）；
// speed_cap：请求限速；tail_mm/w0/w1：窗口参数（用于核对转向只发生在窗口内）。
static void check_contract(const char *tag, const chassis_path_t &p,
                           double sx, double sy, double end_x, double end_y, double end_h,
                           double speed_cap, double tail_mm, double w0, double w1) {
    CHECK(p.built);
    CHECK(p.n_piece >= 1 && p.n_piece <= CHASSIS_PATH_MAX_PIECE);
    CHECK_NEAR((double)Chassis_Path_Duration(&p), (double)p.total_s, 1e-9);

    Scan sc;
    scan_path(p, sx, sy, &sc);

    // ── G3：末点/末航向/∫ω ──
    CHECK_NEAR(sc.end_x, end_x, 0.5);
    CHECK_NEAR(sc.end_y, end_y, 0.5);
    CHECK_NEAR(sc.s_total, (double)p.len_mm, 0.5);          // ∫v dt = 弧长
    if (std::isfinite(end_h)) {
        CHECK_NEAR(wrap180d(sc.end_heading - end_h), 0.0, 0.5);
        const double dh_expect = p.has_rot ? (double)p.rot_dh_deg : wrap180d(end_h - p.h_start_deg);
        CHECK_NEAR(sc.dh_int, dh_expect, 0.05);             // ∫ω dt = Δψ
    }

    // ── G1：5mm 弧长重采样 max|Δκ| ──
    const double dk5 = measure_g1(p);
    CHECK_LE(dk5, 5.0e-4);
    // C2：1mm 采样 |Δκ| ≤ |dκ/ds|·1mm（严格连续，无阶跃）
    const double dk1 = measure_dkappa_1mm(p);
    CHECK_LE(dk1, (double)p.kappa_slope_max_1_mm2 * 1.0 + 2.0e-6);   // 1mm·dκ/ds

    // ── G2：|ω| ≤ 180、|ω̇| ≤ 496（用 2ms 差分与 2ms 拍差判）──
    CHECK_LE(sc.max_w, (double)PATH_ROT_W_MAX_DPS * 1.0005);
    CHECK_LE(sc.max_wdot, 496.0 * 1.002);
    CHECK_LE(sc.max_dom_2ms, 1.0 * 1.002);
    CHECK_LE(sc.max_wdot, W_DOT_LIMIT * 1.002);             // 独立口径再算一遍

    // ── 速度约束：v ≤ 限速、|a| ≤ ACC/DEC、横向 |v²κ| ≤ LAT ──
    CHECK_LE(sc.max_v, speed_cap * 1.0005 + 0.5);
    CHECK_LE(sc.max_a, (double)PATH_ACC_MM_S2 * 1.002);
    CHECK_LE(sc.max_a, (double)PATH_DEC_MM_S2 * 1.002);
    CHECK_LE(sc.max_lat, (double)PATH_LAT_ACC_MM_S2 * 1.0005);

    // ── 航向窗口：转向只发生在该腿弧长 [w0·L, min(w1·L, L−tail)] 内 ──
    if (p.has_rot) {
        const double L = (double)p.len_mm;
        const double tail_eff = std::min(tail_mm, L);
        double want0 = std::max(0.0, std::min(w0, w1)) * L;
        double want1 = std::min(std::max(w0, w1) * L, L - tail_eff);
        if (want1 < want0) want1 = want0;
        CHECK(sc.rot_s0 >= -1.0);
        CHECK_LE(want0 - sc.rot_s0, 1.0 + 0.01 * L);         // 起点不早于窗口（采样精度 2ms）
        CHECK_LE(sc.rot_s1 - want1, 1.0 + 0.01 * L);         // 终点不晚于窗口
    } else {
        CHECK_NEAR(sc.max_w, 0.0, 1e-9);
    }
    // 起点/终点速度 = 0
    chassis_path_out_t o0, o1;
    Chassis_Path_At(&p, 0.0f, &o0);
    CHECK_NEAR(std::hypot((double)o0.vx_field_mm_s, (double)o0.vy_field_mm_s), 0.0, 1e-3);
    Chassis_Path_At(&p, (float)p.total_s, &o1);
    CHECK_NEAR(std::hypot((double)o1.vx_field_mm_s, (double)o1.vy_field_mm_s), 0.0, 1e-3);

    std::printf("  %-16s L=%7.1fmm T=%6.3fs v_pk=%5.0f v_scale=%.2f kappa_pk=%.4f(R=%5.1f) "
                "lam=%.1e inset=%4.1fmm |w|max=%5.1f wdot=%.1f G1=%.2e dk1mm=%.1e "
                "end_err=(%.3f,%.3f) dom2ms=%.3f\n",
                tag, (double)p.len_mm, (double)p.total_s, sc.max_v, (double)p.v_scale,
                sc.kappa_max, (sc.kappa_max > 1e-9) ? (1.0 / sc.kappa_max) : 0.0,
                (double)p.kappa_slope_max_1_mm2, (double)p.max_inset_mm,
                sc.max_w, sc.max_wdot, dk5, dk1,
                sc.end_x - end_x, sc.end_y - end_y, sc.max_dom_2ms);
}

static chassis_path_t build_leg(const std::vector<chassis_wp_t> &wps, float speed,
                                float sx, float sy, float sh, float end_h = NAN,
                                float tail = 0.0f, float w0 = 0.0f, float w1 = 1.0f) {
    chassis_path_t p;
    std::memset(&p, 0x5A, sizeof(p));
    const bool ok = Chassis_Path_BuildToW(&p, wps.data(), (uint8_t)wps.size(), speed,
                                          sx, sy, sh, end_h, tail, w0, w1);
    CHECK(ok);
    return p;
}

// ══ 1) 2 点腿：精确直线（起点/末点精确、κ≡0、无航向转向时航向恒为末段方向）══════
static void test_two_point_straight(void) {
    std::vector<chassis_wp_t> wps = {{1200.0f, 0.0f}};
    chassis_path_t p = build_leg(wps, 600.0f, 0.0f, 0.0f, 0.0f);
    CHECK(p.n_piece == 1);
    CHECK(p.has_rot == 0);
    CHECK_NEAR(p.len_mm, 1200.0, 1e-3);
    CHECK_NEAR(p.h_end_deg, 0.0, 1e-6);          // NAN ⇒ 末段方向
    check_contract("2pt-straight", p, 0, 0, 1200, 0, 0, 600, 0, 0, 1);
    // 全程 κ = 0、切向恒定、航向恒定
    chassis_path_out_t o;
    for (double t = 0; t <= (double)p.total_s; t += 0.05) {
        Chassis_Path_At(&p, (float)t, &o);
        CHECK_NEAR((double)o.kappa_1_mm, 0.0, 1e-9);
        CHECK_NEAR((double)o.heading_deg, 0.0, 1e-6);
        CHECK_NEAR((double)o.vy_field_mm_s, 0.0, 1e-6);
    }
    // 直线腿时长 = 梯形剖面（600 限速、1200mm）：t = 1200/600 + 600/800 = 2.75s。
    // 允许 ≤0.2% 的量化损失（速度表 1/16 mm/s 量化，时间最优性实测代价）。
    CHECK_NEAR((double)p.total_s, 2.75, 0.0055);
    CHECK_LE((double)p.total_s, 2.75 * 1.002);
}

// ══ 2) 共线点位：退化为精确直线（无圆角、无 S 摆、方向精确）═════════════════
static void test_collinear(void) {
    // (0,0) → (300,150) → (600,300)：精确共线（y = x/2）
    std::vector<chassis_wp_t> wps = {{300.0f, 150.0f}, {600.0f, 300.0f}};
    chassis_path_t p = build_leg(wps, 600.0f, 0.0f, 0.0f, 26.565051f);
    CHECK(p.n_piece == 1);
    CHECK(p.kappa_slope_max_1_mm2 == 0.0f);   // 没有圆角 ⇒ 无曲率变化
    const double dir = std::atan2(300.0, 600.0) * R2D;
    CHECK_NEAR((double)p.h_end_deg, dir, 1e-4);
    check_contract("collinear", p, 0, 0, 600, 300, dir, 600, 0, 0, 1);
    chassis_path_out_t o;
    for (double t = 0; t <= (double)p.total_s; t += 0.05) {
        Chassis_Path_At(&p, (float)t, &o);
        CHECK_NEAR((double)o.kappa_1_mm, 0.0, 1e-9);
        if (std::hypot((double)o.vx_field_mm_s, (double)o.vy_field_mm_s) > 1.0) {
            CHECK_NEAR(std::atan2((double)o.vy_field_mm_s, (double)o.vx_field_mm_s) * R2D,
                       dir, 1e-4);
        }
    }
    // 3 段共线（中间点也要精确落在直线上）
    std::vector<chassis_wp_t> wps3 = {{200.0f, 0.0f}, {400.0f, 0.0f}, {1000.0f, 0.0f}};
    chassis_path_t q = build_leg(wps3, 600.0f, 0.0f, 0.0f, 0.0f);
    CHECK(q.n_piece == 1);
    CHECK_NEAR((double)q.len_mm, 1000.0, 1e-3);
    check_contract("collinear3", q, 0, 0, 1000, 0, 0, 600, 0, 0, 1);
}

// ══ 3) 单拐直角：κ 连续圆角 + 宽区窗口 90° 航向 ═══════════════════════════
static void test_single_corner(void) {
    // (0,0) → (1000,0) → (1000,1000)，行进转 +90°；起点航向 0，到站航向 90。
    std::vector<chassis_wp_t> wps = {{1000.0f, 0.0f}, {1000.0f, 1000.0f}};
    chassis_path_t p = build_leg(wps, 600.0f, 0.0f, 0.0f, 0.0f, 90.0f, 0.0f, 0.3f, 0.7f);
    CHECK(p.has_rot == 1);
    CHECK_NEAR((double)p.rot_dh_deg, 90.0, 1e-4);
    // 圆角几何：T = T(90°, λ=6.5e-5) ≈ 185mm，单段回旋线 ell ≈ 155mm；
    // 整腿弧长 = 2000 − 2T + 2·ell ≈ 1940.8mm。
    CHECK_NEAR((double)p.len_mm, 1940.76, 1.0);
    CHECK_NEAR((double)p.kappa_slope_max_1_mm2, 6.5e-5, 1e-9);
    CHECK_NEAR((double)p.kappa_peak_1_mm, 0.01010, 2e-4);       // = √(θλ)，R≈99mm
    CHECK(p.max_inset_mm > 30.0f && p.max_inset_mm < 42.0f);    // 90° 切入折线 ≈39mm
    check_contract("L-90", p, 0, 0, 1000, 1000, 90, 600, 0, 0.3, 0.7);
    // 末段方向 = +y（90°），末尾直线上航向 = 到站航向
    chassis_path_out_t o;
    Chassis_Path_At(&p, (float)((double)p.total_s * 0.999), &o);
    CHECK_NEAR((double)o.heading_deg, 90.0, 0.5);
    CHECK_NEAR(std::atan2((double)o.vy_field_mm_s, (double)o.vx_field_mm_s) * R2D, 90.0, 0.5);
}

// ══ 4) 连续多拐（S/Z 形）：每个内点都圆角、全程 C2、转向窗口横跨整腿 ═════════
static void test_multi_corner(void) {
    // (0,0)→(800,0)→(800,600)→(1400,600)→(1400,1200)：三个 90° 转角
    std::vector<chassis_wp_t> wps = {{800.0f, 0.0f}, {800.0f, 600.0f},
                                     {1400.0f, 600.0f}, {1400.0f, 1200.0f}};
    chassis_path_t p = build_leg(wps, 800.0f, 0.0f, 0.0f, 0.0f, -90.0f, 0.0f, 0.2f, 0.9f);
    CHECK(p.has_rot == 1);
    CHECK(p.n_piece == 4 + 2 * 3);           // 4 条直线 + 3 个圆角×2 段
    CHECK_NEAR((double)p.kappa_slope_max_1_mm2, 6.5e-5, 1e-9);
    check_contract("multi-3corners", p, 0, 0, 1400, 1200, -90, 800, 0, 0.2, 0.9);
    // 三个圆角处的曲率峰值都应出现（采样 0.5mm，统计 |κ|>0.005 的弧长覆盖 3 个区间）
    chassis_path_out_t o;
    int regions = 0;
    bool in_region = false;
    for (double t = 0; t <= (double)p.total_s; t += 0.01) {
        Chassis_Path_At(&p, (float)t, &o);
        const bool hot = std::fabs((double)o.kappa_1_mm) > 0.005;
        if (hot && !in_region) { ++regions; in_region = true; }
        if (!hot) in_region = false;
    }
    CHECK(regions == 3);

    // 更贴近赛场的形态：route-opt 实测最坏腿（qr→raw：947/803，转角 71°，到站航向 180）
    // 起点 = 二维码名义停靠点 (2200,1200)、起步航向 90°（朝南），取固件 RT_ST 的到站名义值。
    std::vector<chassis_wp_t> wr = {{2000.0f, 275.0f}, {1200.0f, 180.0f}};
    chassis_path_t q = build_leg(wr, 600.0f, 2200.0f, 1200.0f, 90.0f, 180.0f, 200.0f, 0.35f, 1.0f);
    CHECK(q.has_rot == 1);
    check_contract("route-qr-raw", q, 2200, 1200, 1200, 180, 180, 600, 200, 0.35, 1.0);
    // rough→temp 单腿：起点 = 粗加工名义停靠点 (1200,2050)、终点 = 暂存区名义停靠点 (350,1200)，
    // 中间点只为构造 ≈83° 转角（本块是合成几何，不做跨腿语义/障碍复核）；站点事实唯一来源 = 固件 RT_ST，
    // 由 script/check_station_facts.py 校验。
    std::vector<chassis_wp_t> wt = {{365.0f, 1960.0f}, {350.0f, 1200.0f}};
    chassis_path_t r = build_leg(wt, 600.0f, 1200.0f, 2050.0f, 180.0f, 90.0f, 0.0f, 0.3f, 1.0f);
    check_contract("route-rough-temp", r, 1200, 2050, 350, 1200, 90, 600, 0, 0.3, 1.0);
}

// ══ 5) 180° 航向反转（宽区窗口）：∫ω=180、ω 与 ω̇ 仍受限 ═══════════════════
static void test_heading_180(void) {
    // 直线腿 L=2000，起点航向 0、到站航向 180（宽区窗口 [0.2,0.8]）
    std::vector<chassis_wp_t> wps = {{2000.0f, 0.0f}};
    chassis_path_t p = build_leg(wps, 600.0f, 0.0f, 0.0f, 0.0f, 180.0f, 0.0f, 0.2f, 0.8f);
    CHECK(p.has_rot == 1);
    CHECK_NEAR((double)p.rot_dh_deg, 180.0, 1e-4);
    check_contract("180-straight", p, 0, 0, 2000, 0, 180, 600, 0, 0.2, 0.8);
    // 起点窗内 ∫ω 曲线：t<rot_t0 航向 = 0，t≥rot_t1 航向 = 180
    chassis_path_out_t o;
    Chassis_Path_At(&p, (float)((double)p.rot_t0_s * 0.5), &o);
    CHECK_NEAR((double)o.heading_deg, 0.0, 1e-4);
    Chassis_Path_At(&p, (float)((double)p.rot_t1_s + 0.01), &o);
    CHECK_NEAR((double)o.heading_deg, 180.0, 1e-4);
    // 带拐角的 180° 反转（到站航向与末段方向相反：车头朝后走）
    std::vector<chassis_wp_t> w2 = {{600.0f, 0.0f}, {600.0f, 600.0f}};
    chassis_path_t q = build_leg(w2, 600.0f, 0.0f, 0.0f, 0.0f, -90.0f, 0.0f, 0.1f, 0.9f);
    CHECK(q.has_rot == 1);
    CHECK_NEAR((double)q.rot_dh_deg, -90.0, 1e-4);
    check_contract("corner-90", q, 0, 0, 600, 600, -90, 600, 0, 0.1, 0.9);
}

// ══ 6) 窄区窗口：时长不够装 Δψ ⇒ 整腿限速二分（v_scale<1；ω/ω̇ 仍受限）═══════
static void test_narrow_window_slowdown(void) {
    // 同 L 形腿，但窗口只有 [0.46, 0.54]（≈156mm 弧长）；90° 梯形时长下界 0.852s，
    // 全速时该窗口只有 ≈0.3s ⇒ 必须对整腿降速（如实反映在 v_scale/total_s 上）。
    std::vector<chassis_wp_t> wps = {{1000.0f, 0.0f}, {1000.0f, 1000.0f}};
    chassis_path_t wide = build_leg(wps, 600.0f, 0.0f, 0.0f, 0.0f, 90.0f, 0.0f, 0.1f, 0.5f);
    chassis_path_t narrow = build_leg(wps, 600.0f, 0.0f, 0.0f, 0.0f, 90.0f, 0.0f, 0.46f, 0.54f);
    CHECK(narrow.v_scale < 0.85f);                    // 确实降速了
    CHECK(narrow.total_s > wide.total_s + 0.5f);      // 整腿被拉长
    CHECK(narrow.v_max_mm_s < 600.0f);
    CHECK_LE((double)narrow.v_scale, 1.0);
    check_contract("narrow-window", narrow, 0, 0, 1000, 1000, 90, 600, 0, 0.46, 0.54);
    // 窗口时长达标 ⇒ ω̇ 仍必须 = 495.5（不是靠超斜率硬塞）
    const double dwin = (double)narrow.rot_t1_s - (double)narrow.rot_t0_s;
    const double need = 2.0 * std::sqrt(90.0 / 495.5);
    CHECK(dwin >= need - 1e-6);                          // 时长必须装得下
    CHECK(dwin <= need * 1.10);                          // 限速按 1/16mm/s 步长二分，不会明显过长
    // 整腿时长也装得下窗口
    CHECK_LE((double)narrow.rot_t1_s, (double)narrow.total_s + 1e-6);
    // 窗口退化（弧长为 0）且要转向 ⇒ 如实不可执行
    chassis_path_t bad;
    CHECK(!Chassis_Path_BuildToW(&bad, wps.data(), 2, 600.0f, 0.0f, 0.0f, 0.0f,
                                 90.0f, 0.0f, 0.5f, 0.5f));
}

// ══ 7) tail 段：末段直线（κ=0）且航向恒为到站航向 ═════════════════════════
static void test_tail(void) {
    // (0,0)→(800,0)→(800,600)，到站航向 180、末段直线入位 200mm
    std::vector<chassis_wp_t> wps = {{800.0f, 0.0f}, {800.0f, 600.0f}};
    chassis_path_t p = build_leg(wps, 600.0f, 0.0f, 0.0f, 0.0f, 180.0f, 200.0f, 0.0f, 1.0f);
    CHECK(p.has_rot == 1);
    // 窗口终点被 tail 截断：rot_t1 = t(L − 200)
    CHECK_LE((double)p.rot_t1_s, (double)p.total_s);
    // tail 段内：κ=0、航向=180、ω=0（用 2ms 采样核对最后 200mm 弧长）
    Scan sc;
    scan_path(p, 0.0, 0.0, &sc);
    const double tail_s0 = (double)p.len_mm - 200.0;
    chassis_path_out_t o;
    double s = 0.0;
    double t = 0.0;
    const double dt = 0.002;
    double vprev = 0.0;
    Chassis_Path_At(&p, 0.0f, &o);
    vprev = std::hypot((double)o.vx_field_mm_s, (double)o.vy_field_mm_s);
    while (t < (double)p.total_s) {
        const double t2 = std::min(t + dt, (double)p.total_s);
        Chassis_Path_At(&p, (float)t2, &o);
        const double v = std::hypot((double)o.vx_field_mm_s, (double)o.vy_field_mm_s);
        s += 0.5 * (vprev + v) * (t2 - t);
        if (s > tail_s0 + 0.5) {
            CHECK_NEAR((double)o.kappa_1_mm, 0.0, 1e-9);
            CHECK_NEAR((double)o.heading_deg, 180.0, 1e-3);
            CHECK_NEAR((double)o.heading_rate_dps, 0.0, 1e-9);
        }
        vprev = v;
        t = t2;
    }
    check_contract("tail-200", p, 0, 0, 800, 600, 180, 600, 200, 0, 1);
    // 不给 tail 时窗口可以用到腿末（rot_t1 = total_s）
    chassis_path_t q = build_leg(wps, 600.0f, 0.0f, 0.0f, 0.0f, 180.0f, 0.0f, 0.0f, 1.0f);
    CHECK_NEAR((double)q.rot_t1_s, (double)q.total_s, 1e-4);
}

// ══ 8) 退化输入：必须返回 false（不产生可执行计划）══════════════════════════
static void test_degenerate(void) {
    chassis_path_t plan;
    std::vector<chassis_wp_t> empty;
    CHECK(!Chassis_Path_Build(&plan, NULL, 1, 600.0f, 0.0f, 0.0f, 0.0f));
    CHECK(!Chassis_Path_Build(&plan, empty.data(), 0, 600.0f, 0.0f, 0.0f, 0.0f));
    // 超过协议点数上限
    std::vector<chassis_wp_t> many;
    for (int i = 1; i <= CHASSIS_PATH_MAX_WP + 1; ++i)
        many.push_back({(float)i * 100.0f, 0.0f});
    CHECK(!Chassis_Path_Build(&plan, many.data(), (uint8_t)many.size(), 600.0f, 0.0f, 0.0f, 0.0f));
    // 重合点 / 首点=起点 / 零长段
    std::vector<chassis_wp_t> dup = {{500.0f, 0.0f}, {500.0f, 0.0f}};
    CHECK(!Chassis_Path_Build(&plan, dup.data(), 2, 600.0f, 0.0f, 0.0f, 0.0f));
    std::vector<chassis_wp_t> same = {{0.0f, 0.0f}};
    CHECK(!Chassis_Path_Build(&plan, same.data(), 1, 600.0f, 0.0f, 0.0f, 0.0f));
    // 非有限输入
    std::vector<chassis_wp_t> bad = {{NAN, 0.0f}};
    CHECK(!Chassis_Path_Build(&plan, bad.data(), 1, 600.0f, 0.0f, 0.0f, 0.0f));
    CHECK(!Chassis_Path_Build(&plan, dup.data(), 1, 600.0f, NAN, 0.0f, 0.0f));
    // 折返尖点（180° 反向）：切点长→∞，C2 曲线在折返点必然出现尖点 ⇒ 如实拒绝
    std::vector<chassis_wp_t> back = {{1000.0f, 0.0f}, {0.0f, 0.0f}};
    CHECK(!Chassis_Path_Build(&plan, back.data(), 2, 600.0f, 0.0f, 0.0f, 0.0f));
    // tail 参数矛盾：tail 超过整条腿长
    std::vector<chassis_wp_t> ok = {{600.0f, 0.0f}};
    CHECK(!Chassis_Path_BuildTo2(&plan, ok.data(), 1, 600.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1000.0f));
    // speed<=0 ⇒ 用 PATH_SPEED_DEFAULT_MM_S
    chassis_path_t dflt;
    CHECK(Chassis_Path_Build(&dflt, ok.data(), 1, 0.0f, 0.0f, 0.0f, 0.0f));
    CHECK_NEAR((double)dflt.v_max_mm_s, (double)PATH_SPEED_DEFAULT_MM_S, 1e-3);
}

// ══ 9) 入口一致性 + 确定性 ═════════════════════════════════════════════════
static void test_wrappers_and_determinism(void) {
    std::vector<chassis_wp_t> wps = {{1000.0f, 0.0f}, {1000.0f, 800.0f}};
    chassis_path_t a, b, c;
    CHECK(Chassis_Path_Build(&a, wps.data(), 2, 600.0f, 0.0f, 0.0f, 0.0f));
    CHECK(Chassis_Path_BuildTo(&b, wps.data(), 2, 600.0f, 0.0f, 0.0f, 0.0f, NAN));
    CHECK(Chassis_Path_BuildTo2(&c, wps.data(), 2, 600.0f, 0.0f, 0.0f, 0.0f, NAN, 0.0f));
    CHECK(std::memcmp(&a, &b, sizeof(a)) == 0);   // NAN 与 Build 完全等价
    CHECK(std::memcmp(&a, &c, sizeof(a)) == 0);
    // 同一输入两次编译逐字节一致（无全局状态/无未初始化字段）
    chassis_path_t d, e;
    CHECK(Chassis_Path_BuildToW(&d, wps.data(), 2, 600.0f, 0.0f, 0.0f, 0.0f, 90.0f, 100.0f, 0.2f, 0.9f));
    std::memset(&e, 0xA5, sizeof(e));
    CHECK(Chassis_Path_BuildToW(&e, wps.data(), 2, 600.0f, 0.0f, 0.0f, 0.0f, 90.0f, 100.0f, 0.2f, 0.9f));
    CHECK(std::memcmp(&d, &e, sizeof(d)) == 0);
    // 采样输出逐位一致
    chassis_path_out_t o1, o2;
    for (int i = 0; i <= 200; ++i) {
        const float t = (float)((double)i * 0.01);
        Chassis_Path_At(&d, t, &o1);
        Chassis_Path_At(&e, t, &o2);
        CHECK(std::memcmp(&o1, &o2, sizeof(o1)) == 0);
    }
    // 未编译计划：At 输出全零、Duration=0
    chassis_path_t f;
    std::memset(&f, 0, sizeof(f));
    chassis_path_out_t o;
    Chassis_Path_At(&f, 1.0f, &o);
    CHECK_NEAR((double)o.vx_field_mm_s, 0.0, 0.0);
    CHECK_NEAR((double)o.heading_rate_dps, 0.0, 0.0);
    CHECK_NEAR((double)Chassis_Path_Duration(&f), 0.0, 0.0);
}

// ══ 10) 结构体预算 + 起点航向字段 ════════════════════════════════════════
static void test_struct_budget(void) {
    std::printf("  sizeof(chassis_path_t) = %zu B（工程预算 ≤1536，合同上限 2048）\n",
                sizeof(chassis_path_t));
    CHECK(sizeof(chassis_path_t) <= 1536);
    std::vector<chassis_wp_t> wps = {{600.0f, 0.0f}};
    chassis_path_t p;
    CHECK(Chassis_Path_Build(&p, wps.data(), 1, 600.0f, 120.0f, 340.0f, 42.0f));
    CHECK_NEAR((double)p.h_start_deg, 42.0, 1e-5);
}

// ══ 11) 最终优化层：Route 折线腿 → 可执行腿（窗口/tail/25mm+75mm 最终裁定）══════
// CompileLeg 契约：输入折线 + 起点位姿 + 到站航向 + 雷达点，输出可执行腿（w0/w1/tail/
// 速度/诊断）或不可行+原因。这里只测"最小充分"的语义，不复制内部算法。
static void test_compile_leg_final_opt(void) {
    // ① 中央十字通行区内禁止转向：整条腿都在十字区内 ⇒ 找不到可用航向窗口，如实失败。
    //    （用户 2026-10-27 裁决：300×300 车在 400mm 通道内转不开，只能保持航向平移通过。）
    std::vector<chassis_wp_t> cross_wps = {{1225.0f, 1200.0f}, {1300.0f, 1200.0f}};
    chassis_path_leg_t legx;
    CHECK(!Chassis_Path_CompileLeg(&legx, cross_wps.data(), (uint8_t)cross_wps.size(),
                                   1200.0f, 1200.0f, 0.0f, 90.0f, 600, NULL, 0));
    CHECK(legx.reason == 2);                                // NO_WINDOW（无十字外转向窗口）

    // ①b 同一条腿（首段方向、长度都相同）放在西侧外廊 ⇒ 宽区可转、可行。
    std::vector<chassis_wp_t> wps = {{400.0f, 1200.0f}, {500.0f, 1200.0f}};
    chassis_path_leg_t leg;
    const bool ok = Chassis_Path_CompileLeg(&leg, wps.data(), (uint8_t)wps.size(),
                                            350.0f, 1200.0f, 0.0f, 90.0f, 600,
                                            NULL, 0);
    CHECK(ok);
    if (ok) {
        CHECK(leg.reason == 0);
        CHECK(leg.n_wp == (uint8_t)wps.size());
        CHECK(leg.est_s > 0.0f);
        CHECK(leg.len_mm > 0.0f);
        CHECK(leg.speed_mm_s >= 10 && leg.speed_mm_s <= 600);
        CHECK(std::isfinite(leg.w0) && std::isfinite(leg.w1));
        CHECK(leg.w0 >= 0.0f && leg.w0 < leg.w1 && leg.w1 <= 1.0f + 1e-6f);
        CHECK(leg.tail_mm >= 0.0f && leg.tail_mm <= 150.0f + 1e-3f);
        CHECK_NEAR((double)leg.h_end_deg, 90.0, 0.3);        // 到站航向精确
        CHECK_NEAR((double)leg.wp[leg.n_wp - 1].x_mm, 500.0, 0.501);
        CHECK_NEAR((double)leg.wp[leg.n_wp - 1].y_mm, 1200.0, 0.501);
        // 最终裁定口径：边朝向 25mm 判据 ≥0、雷达/判据余量 ≥0、G8 窗口余量 ≥2mm
        CHECK_LE(-0.06, (double)leg.min_static_clear_mm);
        CHECK_LE(-0.06, (double)leg.min_margin_mm);
        // 窗口必须落在十字通行区之外（用户裁决：十字内不许转向）
        {
            chassis_path_t ck;
            CHECK(Chassis_Path_BuildToW(&ck, wps.data(), (uint8_t)wps.size(),
                                        (float)leg.speed_mm_s, 350.0f, 1200.0f, 0.0f,
                                        leg.h_end_deg, leg.tail_mm, leg.w0, leg.w1));
            const double L = (double)ck.len_mm;
            for (int q = 0; q <= 8; ++q) {
                const double w = (double)leg.w0 + ((double)leg.w1 - (double)leg.w0) * (double)q / 8.0;
                chassis_path_out_t o;
                Chassis_Path_At(&ck, Chassis_Path_TAtS(&ck, (float)(w * L)), &o);
                double x = 350.0, y = 1200.0, s = 0.0, t = 0.0;
                const double tt = (double)Chassis_Path_TAtS(&ck, (float)(w * L));
                while (t < tt) {
                    chassis_path_out_t ot;
                    Chassis_Path_At(&ck, (float)t, &ot);
                    double dt = (tt - t > 0.004) ? 0.004 : (tt - t);
                    x += (double)ot.vx_field_mm_s * dt;
                    y += (double)ot.vy_field_mm_s * dt;
                    s += hypot(ot.vx_field_mm_s, ot.vy_field_mm_s) * dt;
                    t += dt;
                }
                (void)s; (void)o;
                CHECK(!Chassis_Path_InCrossZone((float)x, (float)y));
            }
        }
        CHECK(leg.win_len_mm > 0.0f);
        CHECK_LE((double)CHASSIS_PATH_WIN_S_MIN_MM, (double)leg.win_s_min_mm + 0.5);
        CHECK_LE((double)leg.wheel_acc_ratio, 1.0 + 1e-3);
        // 编译入口可复现同一条 C2 轨迹（执行端 RunPathTo 用同一入口）
        chassis_path_t plan;
        CHECK(Chassis_Path_BuildToW(&plan, wps.data(), (uint8_t)wps.size(),
                                    (float)leg.speed_mm_s, 350.0f, 1200.0f, 0.0f,
                                    leg.h_end_deg, leg.tail_mm, leg.w0, leg.w1));
        // 速度字段按 u16 取整（leg.speed_mm_s）→ 重建时长允许 ~2% 差
        CHECK_NEAR((double)Chassis_Path_Duration(&plan), (double)leg.est_s,
                   (double)leg.est_s * 0.03 + 0.01);
    }

    // ② 中间腿（end_h=NAN）：不做航向变化，腿末航向 = 起点航向
    std::vector<chassis_wp_t> mid = {{1200.0f, 1200.0f}, {1200.0f, 1500.0f}};
    chassis_path_leg_t leg2;
    CHECK(Chassis_Path_CompileLeg(&leg2, mid.data(), (uint8_t)mid.size(), 1200.0f, 350.0f,
                                  90.0f, NAN, 600, NULL, 0));
    CHECK(leg2.n_wp == (uint8_t)mid.size());
    CHECK(leg2.end_h_deg != leg2.end_h_deg);                // 契约字段保留 NAN（中间腿）
    CHECK_NEAR((double)leg2.h_end_deg, 90.0, 0.3);          // 实际腿末航向 = 起点航向
    CHECK_NEAR((double)leg2.rot_w_pk_dps, 0.0, 1e-3);       // 无旋转

    // ③ 雷达点封住走廊：路径中点放障碍 ⇒ 如实不可行（reason=扫掠/无窗口/几何）
    std::vector<chassis_wp_t> path2 = {{1200.0f, 900.0f}, {1200.0f, 1800.0f}};
    chassis_path_obst_t obs[1];
    obs[0].x_mm = 1200.0f; obs[0].y_mm = 1200.0f;
    chassis_path_leg_t leg3;
    CHECK(!Chassis_Path_CompileLeg(&leg3, path2.data(), 2, 1200.0f, 350.0f, 270.0f,
                                   270.0f, 600, obs, 1));
    CHECK(leg3.reason >= 2 && leg3.reason <= 4);
    // 远离路径的障碍不影响可行性
    chassis_path_leg_t leg4;
    obs[0].x_mm = 2000.0f; obs[0].y_mm = 2000.0f;
    CHECK(Chassis_Path_CompileLeg(&leg4, path2.data(), 2, 1200.0f, 350.0f, 270.0f,
                                  270.0f, 600, obs, 1));

    // ④ 静态块 25mm 合规：贴块走（y=1000，车体包络 150 ⇒ 余量 -150）必须如实拒绝；
    //    离块 50mm 的走廊（y=1200）可行且 min_static ≥25mm。
    std::vector<chassis_wp_t> near_block = {{600.0f, 1000.0f}, {1200.0f, 1000.0f}};
    chassis_path_leg_t leg5;
    CHECK(!Chassis_Path_CompileLeg(&leg5, near_block.data(), 2, 350.0f, 1000.0f, 0.0f,
                                   0.0f, 600, NULL, 0));
    CHECK(leg5.reason == 3);                                // SWEEP
    std::vector<chassis_wp_t> clear_block = {{600.0f, 1200.0f}, {1200.0f, 1200.0f}};
    chassis_path_leg_t leg6;
    CHECK(Chassis_Path_CompileLeg(&leg6, clear_block.data(), 2, 350.0f, 1200.0f, 0.0f,
                                  0.0f, 600, NULL, 0));
    CHECK(leg6.min_static_margin_mm >= (float)CHASSIS_PATH_STATIC_CLEAR_MM - 0.06f);

    // ⑤ 计划装配（RouteTask 用）：腿列表 + 计划级极小余量/总时长/总长
    chassis_path_plan_t plan;
    Chassis_Path_PlanReset(&plan);
    CHECK(plan.n_leg == 0);
    Chassis_Path_PlanAddLeg(&plan, &leg);
    CHECK(plan.n_leg == 1);
    CHECK(plan.est_s > 0.0f && plan.total_len_mm > 0.0f);
    CHECK_NEAR((double)plan.min_static_margin_mm, (double)leg.min_static_margin_mm, 1e-6);
    Chassis_Path_PlanAddLeg(&plan, &leg2);
    CHECK(plan.n_leg == 2);
    CHECK_NEAR((double)plan.est_s, (double)(leg.est_s + leg2.est_s
              + 2.0f * (float)MOVE_SETTLE_MS * 0.001f), 1e-4);
    CHECK_NEAR((double)plan.total_len_mm, (double)(leg.len_mm + leg2.len_mm), 1e-3);

    // ⑥ 确定性：同输入两次调用逐字节一致
    chassis_path_leg_t a, b;
    CHECK(Chassis_Path_CompileLeg(&a, wps.data(), (uint8_t)wps.size(), 350.0f, 1200.0f,
                                  0.0f, 90.0f, 600, NULL, 0));
    CHECK(Chassis_Path_CompileLeg(&b, wps.data(), (uint8_t)wps.size(), 350.0f, 1200.0f,
                                  0.0f, 90.0f, 600, NULL, 0));
    CHECK(std::memcmp(&a, &b, sizeof(a)) == 0);

    // ⑦ 退化输入：点数/位姿非法 ⇒ false（Path 不接收 1 点腿）
    chassis_path_leg_t bad;
    CHECK(!Chassis_Path_CompileLeg(&bad, wps.data(), 1, 0.0f, 0.0f, 0.0f, 0.0f, 600, NULL, 0));
    CHECK(!Chassis_Path_CompileLeg(&bad, NULL, 2, 0.0f, 0.0f, 0.0f, 0.0f, 600, NULL, 0));
    CHECK(!Chassis_Path_CompileLeg(&bad, wps.data(), (uint8_t)wps.size(), NAN, 0.0f,
                                   0.0f, 0.0f, 600, NULL, 0));
    CHECK(!Chassis_Path_CompileLeg(NULL, wps.data(), (uint8_t)wps.size(), 0.0f, 0.0f,
                                   0.0f, 0.0f, 600, NULL, 0));
}

// ── 12) 静态块余量：25mm 只加在挨外廊的边，中央十字通行区侧边 0（用户 2026-10-27 裁决）──
static void test_static_clear_edge_orientation(void) {
    std::printf("  [边朝向 25mm] 外廊侧边 +25 / 中央十字侧边 +0\n");
    // 车体 300×300、cardinal 航向（半宽 150）。物理间距 = 10mm 的两侧对比：
    //   外廊侧（B0 西边 x0=550，车心 x=390）：判据余量 = 10−25 = −15 ⇒ **不合规**；
    //   十字侧（B0 东边 x1=1000，车心 x=1160）：判据余量 = 10 ⇒ **合规**（十字侧不额外加 25）。
    CHECK_NEAR((double)Chassis_Path_StaticGapMm(390.0f, 775.0f, 0.0f), 10.0, 0.06);
    CHECK_NEAR((double)Chassis_Path_StaticGapMm(1160.0f, 775.0f, 0.0f), 10.0, 0.06);
    CHECK(Chassis_Path_StaticClearMm(390.0f, 775.0f, 0.0f) < -5.0f);
    CHECK(Chassis_Path_StaticClearMm(1160.0f, 775.0f, 0.0f) >= 9.9f);
    // 外廊侧留到 25mm 正好 = 0（合规边界），多留为正
    CHECK_NEAR((double)Chassis_Path_StaticClearMm(375.0f, 775.0f, 0.0f), 0.0, 0.06);
    CHECK(Chassis_Path_StaticClearMm(370.0f, 775.0f, 0.0f) > 4.0f);
    // 四块都按"边朝向"判定（外廊边 25mm 处 = 0；十字侧同物理距离 = 25）
    CHECK_NEAR((double)Chassis_Path_StaticClearMm(1625.0f, 375.0f, 0.0f), 0.0, 0.06);   // B1 北边（外廊）
    CHECK_NEAR((double)Chassis_Path_StaticClearMm(1625.0f, 1175.0f, 0.0f), 25.0, 0.06); // B1 南边（十字）
    CHECK_NEAR((double)Chassis_Path_StaticClearMm(375.0f, 1625.0f, 0.0f), 0.0, 0.06);   // B2 西边（外廊）
    CHECK_NEAR((double)Chassis_Path_StaticClearMm(1175.0f, 1625.0f, 0.0f), 25.0, 0.06); // B2 东边（十字）
    CHECK_NEAR((double)Chassis_Path_StaticClearMm(2025.0f, 1625.0f, 0.0f), 0.0, 0.06);  // B3 东边（外廊）
    CHECK_NEAR((double)Chassis_Path_StaticClearMm(1225.0f, 1625.0f, 0.0f), 25.0, 0.06); // B3 西边（十字）
    // 45° 姿态（包络 212.13）在外廊侧同样按 25 计：车心 x=550−212.13−25=312.87 处 = 0
    CHECK_NEAR((double)Chassis_Path_StaticClearMm(312.87f, 775.0f, 45.0f), 0.0, 0.2);
}


// ── CompileLegToW：Route 显式给定 w0/w1/tail/speed，Path 不搜窗、只做最终构建+OBB 扫掠 ──
static void test_compile_leg_to_w(void) {
    std::printf("  [CompileLegToW] 显式窗口/tail 最终裁定\n");
    // 起点 (1200,180,180) → 320mm 站端腿，180° 转到位（与 raw->rough pivot leg 同形），
    // 窗口 265mm 只能整腿降速：Path 仍须编译成功并原样回报窗口/tail。
    chassis_wp_t wp[2] = {{1200.0f, 340.0f}, {1200.0f, 500.0f}};
    chassis_path_leg_t pl;
    memset(&pl, 0, sizeof pl);
    CHECK(Chassis_Path_CompileLegToW(&pl, wp, 2,
                                     (uint16_t)PATH_SPEED_DEFAULT_MM_S,
                                     1200.0f, 180.0f, 180.0f, 0.0f, 38.4f, 0.0069f, 0.8331f,
                                     nullptr, 0));
    CHECK(pl.reason == 0);
    CHECK(pl.n_wp >= 2);
    CHECK_NEAR((double)pl.tail_mm, 38.4, 1e-4);
    CHECK_NEAR((double)pl.w0, 0.0069, 1e-6);
    CHECK_NEAR((double)pl.w1, 0.8331, 1e-6);
    CHECK_NEAR((double)pl.h_end_deg, 0.0, 0.3);
    CHECK(pl.est_s > 0.0f);
    CHECK(pl.min_margin_mm >= -0.05f);
    CHECK(pl.min_static_margin_mm >= -0.05f);

    // 直腿（end_h = NAN = 本腿不做航向变化）：Path 保留契约字段 NAN，h_end = 起点航向
    chassis_wp_t wp2[2] = {{1200.0f, 1275.0f}, {1200.0f, 2050.0f}};
    chassis_path_leg_t pl2;
    memset(&pl2, 0, sizeof pl2);
    CHECK(Chassis_Path_CompileLegToW(&pl2, wp2, 2, 600, 1200.0f, 500.0f, 0.0f,
                                     NAN, 0.0f, 0.0f, 1.0f, nullptr, 0));
    CHECK(pl2.reason == 0);
    CHECK(std::isnan(pl2.end_h_deg));
    CHECK_NEAR((double)pl2.h_end_deg, 0.0, 0.3);

    // 非法窗口/尾段/点数是如实拒绝（reason=1），不静默改窗
    chassis_wp_t wp3[2] = {{1200.0f, 500.0f}, {1200.0f, 2050.0f}};
    chassis_path_leg_t pl3;
    memset(&pl3, 0, sizeof pl3);
    CHECK(!Chassis_Path_CompileLegToW(&pl3, wp3, 2, 600, 1200.0f, 180.0f, 180.0f,
                                      0.0f, 0.0f, 0.9f, 0.2f, nullptr, 0));
    CHECK(pl3.reason == 1);
    CHECK(!Chassis_Path_CompileLegToW(&pl3, wp3, 2, 600, 1200.0f, 180.0f, 180.0f,
                                      NAN, -1.0f, 0.0f, 1.0f, nullptr, 0));
    CHECK(pl3.reason == 1);
}

int main(void) {
    std::printf("== test_path（C2 连续路径 + 时间最优速度剖面 + 解耦梯形航向）==\n");
    std::printf("  |ω̇| 上界 = 496.0°/s²（PATH_WHEEL_ACC_MM_S2/TURN_RADIUS_MM = %.3f°/s²）\n",
                W_DOT_LIMIT);
    test_two_point_straight();
    test_collinear();
    test_single_corner();
    test_multi_corner();
    test_heading_180();
    test_narrow_window_slowdown();
    test_tail();
    test_degenerate();
    test_wrappers_and_determinism();
    test_struct_budget();
    test_compile_leg_final_opt();
    test_static_clear_edge_orientation();
    test_compile_leg_to_w();
    if (g_fail == 0) { std::printf("PASS test_path\n"); return 0; }
    std::printf("FAIL test_path: %d assertion(s)\n", g_fail);
    return 1;
}

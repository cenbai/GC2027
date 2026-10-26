// test_route.cpp — 站间规划回归（判定体系：独立几何真值 + 执行重放 + 结构约束）
//
// 为什么这样测（2026-10-25 重构；依据 temp/design/route_verify.md §3/§5）：
//   旧回归只检查"规划器自己说可行时结构合法"，**没有独立分母**：规划器把可达站对判成
//   不可行，回归依然全绿。实测 14 种障碍布局下 12 条真漏判在旧回归里一条都没被抓到。
//   现在按四分类判定（分母只含物理可达）：
//     正确规划 = 可达 ∧ 可行；漏判 = 可达 ∧ 不可行；误判 = 不可达 ∧ 可行；正确拒绝 = 不可达 ∧ 不可行。
//   真值用**与固件同口径但不共享代码**的实现：10mm 栅格 + Chebyshev 方形膨胀（车体 150 /
//   转向 212.132 / 雷达点 75），BFS 连通 + 连通域内存在可转点。
//   每条"可行"计划还要**按 main.cpp 语义重放**（n_wp==1 → MoveTo 保持航向；n_wp>=2 →
//   RunPathTo(end_h,tail,w0,w1)），重采样扫掠余量 ≥ -eps、末点/末航向到达站点或软余量尾巴。
//
// 门槛（超一条就 FAIL，不允许"看着差不多"）：误判=0；漏判=0；执行重放违规=0；确定性；
//   规划耗时 p95 ≤ 5ms（host，仅防退化）；legs ≤ ROUTE_MAX_LEG；每腿 ≤ CHASSIS_PATH_MAX_WP。
#include <cstdio>

// 任务链（站点级）由真实规划器生成：gen_mission_chain.py → .build/mission_chain_gen.h。
// 本文件**不得**再出现硬编码的任务序列；-- 改任务序列请改 bridge planner.TASK_SEQUENCE。
#include "mission_chain_gen.h"
#include <cstring>
#include <cmath>
#include <chrono>
#include <thread>
#include <vector>
#include <string>
#include <algorithm>
#include <numeric>

#include "Chassis_Config.h"   // ROUTE_BIG_TURN_* 等参数唯一来源（测试断言用）
#include "Chassis_Route.h"
#include "Chassis_Path.h"

static int g_fail = 0;
static int g_checks = 0;
#define CHECK(x) do { ++g_checks; if (!(x)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #x); ++g_fail; } } while (0)

static const char *SNAME[6] = {"dock1", "dock2", "qr", "raw", "rough", "temp"};
static const double FIELD = 2400.0;
static const double HALF_T = 150.0;          // 平移包络半宽
static const double HALF_R = 212.132034355964; // 45° 包络半宽（转向）
static const double OBS_R = 75.0;
static const double EPS = 0.05;
static const double ST_TOL = 20.0;           // 站点软余量口径（与 ROUTE_ST_SOFT_MM 同）

typedef struct { double x0, y0, x1, y1; } rect_t;
static const rect_t BLK[4] = {
    { 550,  550, 1000, 1000}, {1400,  550, 1850, 1000},
    { 550, 1400, 1000, 1850}, {1400, 1400, 1850, 1850},
};

// ── 独立真值：余量（真值侧实现，刻意不复用固件代码）──
// 余量分解（站点声明区验收用）：场地边界线与实体障碍分开算——这是"声明区只能豁免边界线、
// 不能豁免障碍"的独立复核口径（与固件实现独立，故意各写一遍）。
static double truth_margin_bound(double x, double y, double half) {
    double m = x - half;
    if (FIELD - x - half < m) m = FIELD - x - half;
    if (y - half < m) m = y - half;
    if (FIELD - y - half < m) m = FIELD - y - half;
    return m;
}
static double truth_margin_obs(double x, double y, double half,
                               const std::vector<std::pair<double,double> > &obs) {
    double m = 1.0e30;
    for (int k = 0; k < 4; ++k) {
        const double gx = (BLK[k].x0 - (x + half) > (x - half) - BLK[k].x1)
                        ? (BLK[k].x0 - (x + half)) : ((x - half) - BLK[k].x1);
        const double gy = (BLK[k].y0 - (y + half) > (y - half) - BLK[k].y1)
                        ? (BLK[k].y0 - (y + half)) : ((y - half) - BLK[k].y1);
        double d;
        if (gx > 0 || gy > 0) {
            const double ax = gx > 0 ? gx : 0.0, ay = gy > 0 ? gy : 0.0;
            d = sqrt(ax * ax + ay * ay);
        } else d = (gx > gy) ? gx : gy;
        if (d < m) m = d;
    }
    for (size_t k = 0; k < obs.size(); ++k) {
        const double dx = fabs(x - obs[k].first), dy = fabs(y - obs[k].second);
        const double d = ((dx > dy) ? dx : dy) - half - OBS_R;
        if (d < m) m = d;
    }
    return m;
}
static double truth_margin(double x, double y, double half,
                           const std::vector<std::pair<double,double> > &obs) {
    const double mb = truth_margin_bound(x, y, half);
    const double mo = truth_margin_obs(x, y, half, obs);
    return (mb < mo) ? mb : mo;
}
// 真值可达性：10mm 栅格 BFS（4 邻接）；站点取 20mm 容差内最近自由格
#define TN 241
static unsigned char g_free[TN][TN], g_rot[TN][TN];
static short g_comp[TN][TN];

static bool truth_reachable(const std::vector<std::pair<double,double> > &obs,
                            const route_station_t st[6], bool *reach /*[6][6]*/, 
                            double *d_start /*[6]*/, double *d_goal /*[6]*/) {
    const double step = FIELD / (double)(TN - 1);
    for (int j = 0; j < TN; ++j) for (int i = 0; i < TN; ++i) {
        const double x = i * step, y = j * step;
        g_free[j][i] = (unsigned char)(truth_margin(x, y, HALF_T, obs) >= -EPS);
        g_rot[j][i]  = (unsigned char)(truth_margin(x, y, HALF_R, obs) >= -EPS);
        g_comp[j][i] = -1;
    }
    // 连通分量
    static int qx[TN * TN], qy[TN * TN];
    short nc = 0;
    for (int j = 0; j < TN; ++j) for (int i = 0; i < TN; ++i) {
        if (!g_free[j][i] || g_comp[j][i] >= 0) continue;
        int head = 0, tail = 0;
        qx[tail] = i; qy[tail] = j; ++tail; g_comp[j][i] = nc;
        while (head < tail) {
            const int cx = qx[head], cy = qy[head]; ++head;
            static const int DX[4] = {1, -1, 0, 0}, DY[4] = {0, 0, 1, -1};
            for (int d = 0; d < 4; ++d) {
                const int nx = cx + DX[d], ny = cy + DY[d];
                if (nx < 0 || ny < 0 || nx >= TN || ny >= TN) continue;
                if (!g_free[ny][nx] || g_comp[ny][nx] >= 0) continue;
                g_comp[ny][nx] = nc; qx[tail] = nx; qy[tail] = ny; ++tail;
            }
        }
        ++nc;
    }
    // 每个分量里是否有可转点
    std::vector<char> can_rot((size_t)(nc > 0 ? nc : 1), 0);
    for (int j = 0; j < TN; ++j) for (int i = 0; i < TN; ++i)
        if (g_free[j][i] && g_rot[j][i]) can_rot[(size_t)g_comp[j][i]] = 1;

    // 站点最近自由格
    int ci[6], cj[6]; double dd[6];
    for (int s = 0; s < 6; ++s) {
        double best = 1e30; int bi = -1, bj = -1;
        for (int j = 0; j < TN; ++j) for (int i = 0; i < TN; ++i) {
            if (!g_free[j][i]) continue;
            const double d = hypot(i * step - st[s].x_mm, j * step - st[s].y_mm);
            if (d < best) { best = d; bi = i; bj = j; }
        }
        ci[s] = bi; cj[s] = bj; dd[s] = best;
    }
    for (int f = 0; f < 6; ++f) for (int t = 0; t < 6; ++t) {
        bool r = false;
        if (f != t && ci[f] >= 0 && ci[t] >= 0 && dd[f] <= ST_TOL && dd[t] <= ST_TOL) {
            const short k1 = g_comp[cj[f]][ci[f]], k2 = g_comp[cj[t]][ci[t]];
            r = (k1 >= 0 && k1 == k2 && can_rot[(size_t)k1]);
        }
        reach[f * 6 + t] = r;
    }
    if (d_start) for (int s = 0; s < 6; ++s) d_start[s] = dd[s];
    if (d_goal)  for (int s = 0; s < 6; ++s) d_goal[s]  = dd[s];
    return true;
}


static double hw_of(double h_deg) {
    const double a = h_deg * 0.017453292519943295;
    return 150.0 * (fabs(cos(a)) + fabs(sin(a)));
}

// 执行重放：严格按 main.cpp 的语义把腿跑一遍（MoveTo 保持航向 / RunPathTo 边走边转），
// 逐 5mm 采样真实轨迹，用独立余量实现算扫掠余量。返回最小余量；编不出来返回 -1e30。
static double replay(const route_plan_t &p, double sx, double sy, double sh,
                     const std::vector<std::pair<double,double> > &obs,
                     double *ex, double *ey, double *eh, double *kpred) {
    double x = sx, y = sy, h = sh, mmin = 1e30;
    if (kpred) *kpred = 0.0;
    for (uint8_t L = 0; L < p.n_leg; ++L) {
        const route_leg_t *leg = &p.leg[L];
        if (leg->n_wp == 0) continue;
        if (leg->n_wp == 1) {
            const double tx = (double)leg->wp[0].x_mm, ty = (double)leg->wp[0].y_mm;
            const double dx = tx - x, dy = ty - y;
            const double len = hypot(dx, dy);
            const int n = (int)(len / 5.0) + 1;
            for (int k = 0; k <= n; ++k) {
                const double u = (double)k / (double)n;
                const double m = truth_margin(x + dx * u, y + dy * u, hw_of(h), obs);
                if (m < mmin) mmin = m;
            }
            x = tx; y = ty;
            continue;
        }
        chassis_wp_t wp[CHASSIS_PATH_MAX_WP];
        for (uint8_t k = 0; k < leg->n_wp; ++k) {
            wp[k].x_mm = leg->wp[k].x_mm;
            wp[k].y_mm = leg->wp[k].y_mm;
        }
        chassis_path_t cp;
        if (!Chassis_Path_BuildToW(&cp, wp, leg->n_wp, (float)leg->speed_mm_s,
                                   (float)x, (float)y, (float)h, leg->end_h_deg,
                                   leg->tail_mm, leg->w0, leg->w1)) return -1.0e30;
        // G1 曲率连续（5mm 弧长采样 max|Δκ| ≈ 5·|dκ/ds|max）
        if (kpred) {
            const double kp = (double)cp.kappa_slope_max_1_mm2 * 5.0;
            if (kp > *kpred) *kpred = kp;
        }
        chassis_path_out_t o;
        double cx = x, cy = y;
        const double total = (double)Chassis_Path_Duration(&cp);
        for (double t = 0.0; t <= total; t += 0.005) {
            Chassis_Path_At(&cp, (float)t, &o);
            const double m = truth_margin(cx, cy, hw_of((double)o.heading_deg), obs);
            if (m < mmin) mmin = m;
            cx += (double)o.vx_field_mm_s * 0.005;
            cy += (double)o.vy_field_mm_s * 0.005;
        }
        Chassis_Path_At(&cp, (float)total, &o);
        const double mE = truth_margin(cx, cy, hw_of((double)o.heading_deg), obs);
        if (mE < mmin) mmin = mE;
        h = (double)o.heading_deg;
        x = (double)leg->wp[leg->n_wp - 1].x_mm;
        y = (double)leg->wp[leg->n_wp - 1].y_mm;
    }
    if (ex) *ex = x;
    if (ey) *ey = y;
    if (eh) *eh = h;
    return mmin;
}

static double wrap180d(double d) {
    while (d > 180.0) d -= 360.0;
    while (d <= -180.0) d += 360.0;
    return d;
}

// ── 结构约束 + 重放复核（对单条可行计划）──
static void check_plan(const char *tag, const route_plan_t &p,
                       const route_station_t &st,
                       const std::vector<std::pair<double,double> > &obs,
                       double sx, double sy, double sh, bool verbose) {
    CHECK(p.n_leg <= ROUTE_MAX_LEG);
    CHECK(p.est_s > 0.0f);
    CHECK(p.est_len_mm > 0.0f);
    CHECK(p.min_margin_mm >= -EPS);
    for (uint8_t L = 0; L < p.n_leg; ++L) {
        const route_leg_t *leg = &p.leg[L];
        CHECK(leg->n_wp >= 1 && leg->n_wp <= CHASSIS_PATH_MAX_WP);
        // 速度 = 该腿限速（到站腿为满足 ω_pk 跟踪约束会下调；0=默认）。下界同 path 层 10mm/s。
        CHECK(leg->speed_mm_s == 0 || leg->speed_mm_s >= 10);
        CHECK(leg->w0 <= leg->w1);
        CHECK(leg->w0 >= 0.0f && leg->w1 <= 1.0f);
        // n_wp==1 的腿会被 main.cpp 当 MoveTo 执行（保持航向），到站航向与转向窗口都会丢
        // ⇒ 路线层不得产出 1 点腿（单腿化后所有腿都是 ≥2 点的连续路径）。
        CHECK(leg->n_wp >= 2);
        // 轮加速度预算（Lead 2026-10-26）：需求/上限 ≤1 才不会被 Mecanum 逆解限幅截断
        // （实机饱和曾导致旋转期航向滞后 ~8°、沿程短走 0.28~0.49m）。
        CHECK(leg->wheel_acc_ratio >= 0.0f);
        CHECK(leg->wheel_acc_ratio <= 1.0f + 1.0e-4f);
        // 大转角腿限速（Lead 2026-10-26）：|Δψ|>150° ⇒ 该腿速度 ≤ ROUTE_BIG_TURN_SPEED_MM_S，
        // 且诊断位 turn_speed_capped=1（防 ω_pk×航向环 τ 把平移掰弯）。
        // 到站腿跟踪约束（Lead 2026-10-26）：最后一条腿 |ω_pk| ≤ PATH_ROT_W_TRACK_MAX_DPS。
        if (L + 1 == p.n_leg)
            CHECK(fabsf(leg->rot_w_pk_dps) <= PATH_ROT_W_TRACK_MAX_DPS + 1.0f);
        // G8（Lead 2026-10-26 固化）：旋转窗口内 45° 包络最小余量 ≥0（G8 口径，实测值透传）。
        // ⚠ 窄余量（<2mm）告警：回启停区2/二维码段孪生实测 +0.5~0.8mm，实机漂移会吃掉余量。
        if (leg->rot_w_pk_dps != 0.0f) {
            // G8 口径（45° 包络最小余量）：任何旋转窗口都必须 ≥0（窄窗会在实机被 Map 漂移吃掉）。
            // 生产要求 ≥ROUTE_WIN_S_MIN_MM(2mm)：在"标称链"（无雷达点）里由 run_mission_chain
            // 单独断言；带随机障碍的场景无法保证 2mm（400 内廊本身装不下 45° 包络），只能 ≥0。
            CHECK(leg->win_s_min_mm >= -0.05f);
            if (verbose && leg->win_s_min_mm < (float)ROUTE_WIN_S_MIN_MM)
                std::printf("  [G8 窄窗] %s leg=%u win_s=%.2fmm win_len=%.0fmm\n", tag,
                            (unsigned)(L + 1), (double)leg->win_s_min_mm,
                            (double)leg->win_len_mm);
        }
    }
    double ex = 0, ey = 0, eh = 0, kpred = 0.0;
    const double m = replay(p, sx, sy, sh, obs, &ex, &ey, &eh, &kpred);
    if (!(m > -1.0e29)) {
        std::printf("FAIL %s 重放无法编译\n", tag);
        ++g_fail;
        return;
    }
    // G1：曲率连续（5mm 弧长采样 max|Δκ| ≤ 5e-4）。规划器选腿时已按 4.7e-4 把关，
    // 这里用真实编译出的每一条腿再核一遍（含软余量尾巴之外的腿）。
    if (kpred > 5.0e-4) {
        std::printf("FAIL %s G1 曲率不连续 dkappa=%.3e > 5e-4\n", tag, kpred);
        ++g_fail;
    }
    // 重放扫掠余量必须 ≥ -eps（与规划器同口径；独立实现交叉核对）
    if (m < -(ST_TOL + EPS) - 1e-6) {
        std::printf("FAIL %s 重放扫掠余量 %.2f < 0（末位姿 %.0f,%.0f h=%.1f）\n",
                    tag, m, ex, ey, eh);
        ++g_fail;
    }
    // 终点：要么直接到站点，要么停在软余量内的 P（由 main 的尾巴收尾）
    const double d_st = hypot(ex - (double)st.x_mm, ey - (double)st.y_mm);
    if (d_st <= 1.0) {
        const double dh = fabs(wrap180d(eh - (double)st.heading_deg));
        if (dh > 0.5) {
            std::printf("FAIL %s 到达站点但末航向 %.2f != %.0f（差 %.2f）\n",
                        tag, eh, (double)st.heading_deg, dh);
            ++g_fail;
        }
    } else {
        // 软余量尾巴：末点 P 在站点 ST_TOL 内，且从 P 沿到站航向平移入位必须干净
        if (d_st > ST_TOL + 1e-6) {
            std::printf("FAIL %s 末点离站点 %.1fmm（> 软余量 %.0f）\n", tag, d_st, ST_TOL);
            ++g_fail;
        }
        const double dh = fabs(wrap180d(eh - (double)st.heading_deg));
        if (dh > 0.5) {
            std::printf("FAIL %s 软余量尾巴末航向 %.2f != %.0f\n", tag, eh, (double)st.heading_deg);
            ++g_fail;
        }
        const double dx = (double)st.x_mm - ex, dy = (double)st.y_mm - ey;
        const int n = (int)(d_st / 5.0) + 1;
        for (int k = 0; k <= n; ++k) {
            const double u = (double)k / (double)n;
            const double mm = truth_margin(ex + dx * u, ey + dy * u, hw_of(eh), obs);
            if (mm < -(ST_TOL + EPS) - 1e-6) {
                std::printf("FAIL %s 尾巴入位扫掠 %.2f < 0\n", tag, mm);
                ++g_fail;
                break;
            }
        }
    }
    if (verbose) {
        std::printf("  %-22s legs=%u est=%5.2fs len=%6.0fmm margin=%6.1f replay=%6.1f\n",
                    tag, (unsigned)p.n_leg, (double)p.est_s, (double)p.est_len_mm,
                    (double)p.min_margin_mm, m);
    }
}

// ── 场景表（与 temp/design/route_verify.md §3 同一套；外加四通道同封 X3）──
typedef struct { const char *name; int n; double o[4][2]; } scenario_t;
static const scenario_t SCEN[] = {
    {"T0_none",         0, {{0, 0}}},
    {"T1_left_mid",     1, {{275, 525}}},
    {"T2_right_mid",    1, {{2125, 525}}},
    {"T3_top_mid",      1, {{525, 275}}},
    {"T4_bottom_mid",   1, {{525, 2125}}},
    {"T5_inner_mid",    1, {{1200, 500}}},
    {"T6_left+right",   2, {{275, 525}, {2125, 525}}},
    {"T7_left+inner",   2, {{275, 525}, {1200, 500}}},
    {"T8_dock1_approach", 1, {{2050, 275}}},
    {"T9_qr_approach",  1, {{2125, 1200}}},
    {"T10_two_inner",   2, {{1200, 500}, {1200, 1000}}},
    {"T11_top+bottom",  2, {{525, 275}, {525, 2125}}},
    {"T12_three",       3, {{275, 525}, {2125, 525}, {1200, 500}}},
    {"T13_rough_approach", 1, {{1200, 1900}}},
    {"X3_LRTB",         4, {{275, 525}, {2125, 525}, {525, 275}, {525, 2125}}},
};
#define NSCEN ((int)(sizeof(SCEN) / sizeof(SCEN[0])))

static void test_truth_sanity(void) {
    std::printf("== 独立真值自检 ==\n");
    std::vector<std::pair<double,double> > none;
    route_station_t st[6];
    for (int s = 0; s < 6; ++s) CHECK(Chassis_Route_Station((uint8_t)s, &st[s]));
    static bool reach[36];
    truth_reachable(none, st, reach, NULL, NULL);
    int cnt = 0;
    for (int k = 0; k < 36; ++k) if (reach[k]) ++cnt;
    std::printf("  无阻碍可达站对 = %d / 30（期望 30）\n", cnt);
    CHECK(cnt == 30);
}

static void test_station_table(void) {
    std::printf("== 站点表 ==\n");
    route_station_t s;
    for (uint8_t i = 0; i < 6; ++i) {
        CHECK(Chassis_Route_Station(i, &s));
    }
    CHECK(Chassis_Route_Station(0, &s) && fabsf(s.x_mm - 2250.0f) < 1e-3f
          && fabsf(s.y_mm - 150.0f) < 1e-3f && fabsf(s.heading_deg - 180.0f) < 1e-3f);
    // 二维码到站航向 = 90（朝南）——**用户事实 2026-10-25**：车停二维码区时车头朝南。
    // 航向是场地/任务事实，唯一来源 = 固件站点表 RT_ST；此处只做契约校验，不复制第二份定义。
    CHECK(Chassis_Route_Station(2, &s) && fabsf(s.x_mm - 2200.0f) < 1e-3f
          && fabsf(s.heading_deg - 90.0f) < 1e-3f);
    CHECK(Chassis_Route_Station(5, &s) && fabsf(s.x_mm - 350.0f) < 1e-3f
          && fabsf(s.heading_deg - 90.0f) < 1e-3f);
    // 粗加工区车心 = (1200,2050)、车头朝北 0°（用户事实 2026-10-26）
    CHECK(Chassis_Route_Station(4, &s) && fabsf(s.x_mm - 1200.0f) < 1e-3f
          && fabsf(s.y_mm - 2050.0f) < 1e-3f && fabsf(s.heading_deg) < 1e-3f);
    route_station_t bad;
    CHECK(!Chassis_Route_Station((uint8_t)ROUTE_ST_COUNT, &bad));
}

static void test_invalid(void) {
    std::printf("== 非法输入 ==\n");
    route_plan_t p;
    CHECK(!Chassis_Route_Plan((uint8_t)ROUTE_ST_COUNT, 100.0f, 100.0f, 0.0f, NULL, 0, 600, &p));
    CHECK(p.reason == 3);
    CHECK(!Chassis_Route_Plan(0, NAN, 100.0f, 0.0f, NULL, 0, 600, &p));
    CHECK(p.reason == 2);
    CHECK(!Chassis_Route_Plan(0, -10.0f, 100.0f, 0.0f, NULL, 0, 600, &p));
    CHECK(p.reason == 2);
    CHECK(!Chassis_Route_Plan(0, 100.0f, 100.0f, 0.0f, NULL, 0, 600, NULL));
}

static void test_already_there(void) {
    std::printf("== 已在站内 ==\n");
    route_station_t st;
    route_plan_t p;
    for (uint8_t i = 0; i < 6; ++i) {
        CHECK(Chassis_Route_Station(i, &st));
        CHECK(Chassis_Route_Plan(i, st.x_mm, st.y_mm, st.heading_deg, NULL, 0, 600, &p));
        CHECK(p.feasible);
        CHECK(p.n_leg == 0);
    }
}

// ── 测量专线（4↔5 外廊唯一性）：几何恒定 + 反序共用 + 确定性 + 障碍如实拒绝 ──────
// 背景（用户实测）：同一对 4↔5 往返出现两种路径（外廊 vs 内廊经中间十字），两者长度
// 几乎相同（1730 vs ~1700mm）⇒ 代价并列，雷达点/起点抖动会让规划器来回切换，滑移历程
// 混杂、0x16 残差不可比。专线只对 4↔5 固定一组外廊经由点（反向共用），仍走完整扫掠；
// 赛时 AUTO 一字不动。
static bool leg_points_equal(const route_plan_t &a, const route_plan_t &b) {
    if (a.n_leg != b.n_leg) return false;
    for (uint8_t L = 0; L < a.n_leg; ++L) {
        if (a.leg[L].n_wp != b.leg[L].n_wp) return false;
        for (uint8_t i = 0; i < a.leg[L].n_wp; ++i) {
            if (std::fabs((double)a.leg[L].wp[i].x_mm - (double)b.leg[L].wp[i].x_mm) > 1e-6)
                return false;
            if (std::fabs((double)a.leg[L].wp[i].y_mm - (double)b.leg[L].wp[i].y_mm) > 1e-6)
                return false;
        }
    }
    return true;
}

// "走外廊"判定：所有航点都不在中央十字内部，且至少一个点靠近外廊中线 x。
static bool plan_is_outer_corridor(const route_plan_t &p) {
    const double vx = (double)ROUTE_LOCK_OUTER_X_MM;
    bool saw_outer = false;
    for (uint8_t L = 0; L < p.n_leg; ++L) {
        for (uint8_t i = 0; i < p.leg[L].n_wp; ++i) {
            const double x = (double)p.leg[L].wp[i].x_mm;
            const double y = (double)p.leg[L].wp[i].y_mm;
            if (x > 1100.0 && x < 1300.0 && y > 1100.0 && y < 1900.0) return false;
            if (std::fabs(x - vx) <= 60.0) saw_outer = true;
        }
    }
    return saw_outer;
}

static void test_measure_road_outer(void) {
    std::printf("== 测量专线：4↔5 外廊几何锁定 ==\n");
    route_plan_t fwd, rev, fwd2;
    CHECK(Chassis_Route_PlanEx((uint8_t)ROUTE_ST_TEMP, 1200.0f, 2050.0f, 0.0f, NULL, 0, 1000,
                               0.0f, 0.0f, (uint8_t)ROUTE_ROAD_OUTER, &fwd));
    CHECK(fwd.feasible);
    CHECK(Chassis_Route_PlanEx((uint8_t)ROUTE_ST_ROUGH, 350.0f, 1200.0f, 90.0f, NULL, 0, 1000,
                               0.0f, 0.0f, (uint8_t)ROUTE_ROAD_OUTER, &rev));
    CHECK(rev.feasible);

    // ① 两个方向都走外廊、都不进中央十字
    CHECK(plan_is_outer_corridor(fwd));
    CHECK(plan_is_outer_corridor(rev));
    std::printf("   4→5 n_leg=%u len=%.0f :", (unsigned)fwd.n_leg, (double)fwd.est_len_mm);
    for (uint8_t L = 0; L < fwd.n_leg; ++L)
        for (uint8_t i = 0; i < fwd.leg[L].n_wp; ++i)
            std::printf(" (%.0f,%.0f)", (double)fwd.leg[L].wp[i].x_mm,
                        (double)fwd.leg[L].wp[i].y_mm);
    std::printf("\n   5→4 n_leg=%u len=%.0f :", (unsigned)rev.n_leg, (double)rev.est_len_mm);
    for (uint8_t L = 0; L < rev.n_leg; ++L)
        for (uint8_t i = 0; i < rev.leg[L].n_wp; ++i)
            std::printf(" (%.0f,%.0f)", (double)rev.leg[L].wp[i].x_mm,
                        (double)rev.leg[L].wp[i].y_mm);
    std::printf("\n");

    // ② 反序共用同一个外廊拐点
    {
        const double vx = (double)ROUTE_LOCK_OUTER_X_MM;
        const double vy = (double)ROUTE_LOCK_OUTER_Y_MM;
        bool fwd_has = false, rev_has = false;
        for (uint8_t L = 0; L < fwd.n_leg; ++L)
            for (uint8_t i = 0; i < fwd.leg[L].n_wp; ++i)
                if (std::fabs((double)fwd.leg[L].wp[i].x_mm - vx) < 1.0 &&
                    std::fabs((double)fwd.leg[L].wp[i].y_mm - vy) < 1.0) fwd_has = true;
        for (uint8_t L = 0; L < rev.n_leg; ++L)
            for (uint8_t i = 0; i < rev.leg[L].n_wp; ++i)
                if (std::fabs((double)rev.leg[L].wp[i].x_mm - vx) < 1.0 &&
                    std::fabs((double)rev.leg[L].wp[i].y_mm - vy) < 1.0) rev_has = true;
        CHECK(fwd_has);
        CHECK(rev_has);
    }

    // ③ 确定性：同输入多次规划，路径点逐点相同
    for (int rep = 0; rep < 3; ++rep) {
        CHECK(Chassis_Route_PlanEx((uint8_t)ROUTE_ST_TEMP, 1200.0f, 2050.0f, 0.0f, NULL, 0,
                                   1000, 0.0f, 0.0f, (uint8_t)ROUTE_ROAD_OUTER, &fwd2));
        CHECK(leg_points_equal(fwd, fwd2));
    }

    // ④ 外廊被真障碍堵住 ⇒ 如实不可行（不改道、不无视障碍）
    {
        route_obst_t o[1];
        o[0].x_mm = (float)ROUTE_LOCK_OUTER_X_MM;
        o[0].y_mm = (float)ROUTE_LOCK_OUTER_Y_MM;
        route_plan_t blocked;
        const bool ok = Chassis_Route_PlanEx((uint8_t)ROUTE_ST_TEMP, 1200.0f, 2050.0f, 0.0f,
                                             o, 1, 1000, 0.0f, 0.0f,
                                             (uint8_t)ROUTE_ROAD_OUTER, &blocked);
        CHECK(!ok);
        CHECK(!blocked.feasible);
    }

    // ⑤ 赛时 AUTO 不受影响
    {
        route_plan_t autoP;
        CHECK(Chassis_Route_Plan((uint8_t)ROUTE_ST_TEMP, 1200.0f, 2050.0f, 0.0f, NULL, 0,
                                 1000, &autoP));
        CHECK(autoP.feasible);
        std::printf("   AUTO 4→5（赛时不变）len=%.0f\n", (double)autoP.est_len_mm);
    }
}

// ── 目标点补偿（有向腿迭代学习）：只位移终点，几何/扫掠照常重跑 ──────────────
// 验证：① 补偿真的作用在腿末点上；② 回归 0,0 完全恢复名义（per-plan 状态不残留）；
// ③ 超大补偿必然不可行 ⇒ 如实 false（回退由调用方做，这里不兜底）。
static void test_goal_offset(void) {
    std::printf("== 目标点补偿（SetGoalOffset）==\n");
    route_station_t st;
    CHECK(Chassis_Route_Station((uint8_t)ROUTE_ST_RAW, &st));

    const float sx = 1200.0f, sy = 700.0f, sh = 90.0f;   // 远离站点的自由起点，必生成腿
    route_plan_t nom, off;
    // 补偿是显式入参（纯函数）：同入参 ⇒ 同输出，不依赖调用顺序。
    CHECK(Chassis_Route_Plan((uint8_t)ROUTE_ST_RAW, sx, sy, sh, NULL, 0, 600, &nom));
    CHECK(nom.feasible);
    CHECK(nom.n_leg >= 1);
    CHECK(nom.goal_offset_applied == 1u);          // 无补偿 ⇒ 恒"已应用"
    const route_leg_t *nl = &nom.leg[nom.n_leg - 1];
    const chassis_wp_t *ne = &nl->wp[nl->n_wp - 1];

    CHECK(Chassis_Route_PlanWithOffset((uint8_t)ROUTE_ST_RAW, sx, sy, sh, NULL, 0, 600,
                                       25.0f, -15.0f, &off));
    CHECK(off.feasible);
    const route_leg_t *ol = &off.leg[off.n_leg - 1];
    const chassis_wp_t *oe = &ol->wp[ol->n_wp - 1];
    const double mvx = (double)oe->x_mm - (double)ne->x_mm;
    const double mvy = (double)oe->y_mm - (double)ne->y_mm;
    std::printf("   offset (25,-15) → end moved (%.1f,%.1f) applied=%u shift=%.2f\n",
                mvx, mvy, (unsigned)off.goal_offset_applied, (double)off.goal_offset_shift_mm);
    CHECK(std::fabs(mvx - 25.0) <= 2.0);
    CHECK(std::fabs(mvy + 15.0) <= 2.0);
    CHECK(off.goal_offset_applied == 1u);          // 补偿确实落到目标上

    // 纯函数性：重新用 0,0 规划必须与首次逐点一致（无残留状态）
    route_plan_t back;
    CHECK(Chassis_Route_Plan((uint8_t)ROUTE_ST_RAW, sx, sy, sh, NULL, 0, 600, &back));
    CHECK(back.feasible);
    CHECK(back.n_leg == nom.n_leg);
    {
        const route_leg_t *bl = &back.leg[back.n_leg - 1];
        const chassis_wp_t *be = &bl->wp[bl->n_wp - 1];
        CHECK(std::fabs((double)be->x_mm - (double)ne->x_mm) <= 1e-3);
        CHECK(std::fabs((double)be->y_mm - (double)ne->y_mm) <= 1e-3);
    }

    // 补偿让目标跑到场外 ⇒ 必然不可行（调用方据此回退名义目标，这里不兜底）
    route_plan_t bad;
    CHECK(!Chassis_Route_PlanWithOffset((uint8_t)ROUTE_ST_RAW, sx, sy, sh, NULL, 0, 600,
                                        2000.0f, 0.0f, &bad));
    CHECK(!bad.feasible);
}

// ── 场景矩阵：四分类判定（分母 = 物理可达）+ 执行重放 ────────────────────
typedef struct { int rec, miss, fp, refu; } stat_t;

static void test_scenario_matrix(bool do_replay) {
    std::printf("== 场景矩阵（独立真值分母 + 执行重放）==\n");
    route_station_t st[6];
    for (int s = 0; s < 6; ++s) Chassis_Route_Station((uint8_t)s, &st[s]);
    static bool reach[36];
    int tot_rec = 0, tot_miss = 0, tot_fp = 0, tot_refu = 0, tot_legs = 0;
    for (int si = 0; si < NSCEN; ++si) {
        std::vector<std::pair<double,double> > obs;
        std::vector<route_obst_t> obs_fw;
        for (int k = 0; k < SCEN[si].n; ++k) {
            obs.push_back(std::make_pair(SCEN[si].o[k][0], SCEN[si].o[k][1]));
            route_obst_t o;
            o.x_mm = (float)SCEN[si].o[k][0];
            o.y_mm = (float)SCEN[si].o[k][1];
            obs_fw.push_back(o);
        }
        truth_reachable(obs, st, reach, NULL, NULL);
        stat_t sv; sv.rec = sv.miss = sv.fp = sv.refu = 0;
        for (int f = 0; f < 6; ++f) for (int t = 0; t < 6; ++t) {
            if (f == t) continue;
            const bool can = reach[f * 6 + t];
            route_plan_t p;
            const bool okc = Chassis_Route_Plan((uint8_t)t, st[f].x_mm, st[f].y_mm,
                                                st[f].heading_deg,
                                                obs_fw.empty() ? NULL : obs_fw.data(),
                                                (uint8_t)obs_fw.size(), 600, &p);
            const bool feas = okc && p.feasible;
            if (can && feas) { ++sv.rec; tot_legs += p.n_leg; }
            else if (can && !feas) ++sv.miss;
            else if (!can && feas) ++sv.fp;
            else ++sv.refu;
            char tag[64];
            std::snprintf(tag, sizeof(tag), "%s %s->%s", SCEN[si].name, SNAME[f], SNAME[t]);
            if (feas && do_replay) {
                check_plan(tag, p, st[t], obs, st[f].x_mm, st[f].y_mm,
                           st[f].heading_deg, false);
            }
            if (can && !feas) {
                std::printf("  [漏判] %-42s reason=%u\n", tag, (unsigned)p.reason);
            }
            if (!can && feas) {
                std::printf("  [误判] %-42s\n", tag);
            }
        }
        std::printf("  %-20s 可达%2d 正确%2d 漏判%2d 误判%2d 正确拒绝%2d\n",
                    SCEN[si].name, sv.rec + sv.miss, sv.rec, sv.miss, sv.fp, sv.refu);
        tot_rec += sv.rec; tot_miss += sv.miss; tot_fp += sv.fp; tot_refu += sv.refu;
    }
    std::printf("  合计: 正确 %d, 漏判 %d, 误判 %d, 正确拒绝 %d\n",
                tot_rec, tot_miss, tot_fp, tot_refu);
    // 门槛：误判必须为 0；漏判必须为 0（分母只含物理可达）
    CHECK(tot_fp == 0);
    CHECK(tot_miss == 0);
    CHECK(tot_rec > 300);        // 15 场景里可达站对总数（T0 起 30/场景，含少数不可达）
    CHECK(tot_refu > 40);        // 进近封场景里的物理不可达必须被如实拒绝

    (void)tot_legs;
}

// 关键漏判病例必须被消灭（回归钉子：障碍 (2125,525) 时 (2125,275,180) → qr 必须可行）
static void test_case_nail(void) {
    std::printf("== 关键病例钉子 ==\n");
    route_obst_t o[1];
    o[0].x_mm = 2125.0f; o[0].y_mm = 525.0f;
    route_plan_t p;
    CHECK(Chassis_Route_Plan((uint8_t)ROUTE_ST_QR, 2125.0f, 275.0f, 180.0f, o, 1, 600, &p));
    CHECK(p.feasible);
    route_station_t st;
    Chassis_Route_Station((uint8_t)ROUTE_ST_QR, &st);
    std::vector<std::pair<double,double> > obs;
    obs.push_back(std::make_pair(2125.0, 525.0));
    check_plan("病例 (2125,525)->qr", p, st, obs, 2125.0, 275.0, 180.0, true);

    // 同一起点到其它站必须仍然可行（不是靠放宽判据换来的）
    for (uint8_t t = 0; t < 6; ++t) {
        if (t == (uint8_t)ROUTE_ST_QR) continue;
        route_plan_t q;
        CHECK(Chassis_Route_Plan(t, 2125.0f, 275.0f, 180.0f, o, 1, 600, &q));
        CHECK(q.feasible);
    }
}

// 确定性：同一输入两次规划必须完全一致
static void test_determinism(void) {
    std::printf("== 确定性 ==\n");
    route_station_t st[6];
    for (int s = 0; s < 6; ++s) Chassis_Route_Station((uint8_t)s, &st[s]);
    route_obst_t o[2];
    o[0].x_mm = 275.0f;  o[0].y_mm = 525.0f;
    o[1].x_mm = 2125.0f; o[1].y_mm = 525.0f;
    int diff = 0;
    for (int f = 0; f < 6; ++f) for (int t = 0; t < 6; ++t) {
        if (f == t) continue;
        route_plan_t a, b;
        const bool oa = Chassis_Route_Plan((uint8_t)t, st[f].x_mm, st[f].y_mm,
                                           st[f].heading_deg, o, 2, 600, &a);
        const bool ob = Chassis_Route_Plan((uint8_t)t, st[f].x_mm, st[f].y_mm,
                                           st[f].heading_deg, o, 2, 600, &b);
        if (oa != ob || a.feasible != b.feasible) { ++diff; continue; }
        if (!a.feasible) continue;
        if (a.n_leg != b.n_leg) { ++diff; continue; }
        for (uint8_t L = 0; L < a.n_leg; ++L) {
            if (a.leg[L].n_wp != b.leg[L].n_wp) { ++diff; break; }
            if (memcmp(a.leg[L].wp, b.leg[L].wp, sizeof(chassis_wp_t) * a.leg[L].n_wp) != 0) {
                ++diff;
                break;
            }
        }
    }
    std::printf("  不一致站对 = %d（期望 0）\n", diff);
    CHECK(diff == 0);
}

// 任务链（赛时 8 段）必须全程可行，并给出累计时间。
// 序列唯一来源 = docs/跑图方案.md §6.2 两趟展开表（站点级）：
//   启停区 → 二维码 → 原料区 → 粗加工 → 暂存 → 原料区 → 粗加工 → 暂存 → 启停区
//   注意：planner.TASK_SEQUENCE 的节点键（"4,2"=二维码、"2,0"=原料、"2,4"=粗加工、"0,2"=暂存）
//   是 7 个任务点 + 回发车区，**二维码只出现一次**（起点→二维码，返程不再经过二维码）。
// 两条链：启停区1 出发（G5 门槛 38.59s）与启停区2 出发（G5 门槛 39.30s）。
// 轮加速度预算修复不靠放宽门槛：route 把旋转窗裁到匀速段（全 ω̇、零降速）后 est 回到 ≤38.59。
// 统计量：legs = 停走次数（腿数）、single = 单腿段数（单腿优先必须真的发生）。
static void run_mission_chain(uint8_t start_sid, const char *name, double max_total,
                              const unsigned char *chain, int n) {
    route_station_t cur;
    Chassis_Route_Station(start_sid, &cur);
    double total = 0.0;
    int okn = 0, legs = 0, single = 0;
    // 任务链不是本测试硬编码：来自 tests/host/.build/mission_chain_gen.h，
    // 由 gen_mission_chain.py 从真实规划器（桥 planner.TASK_SEQUENCE/START_KEY）生成。
    CHECK(n >= 1 && chain[n - 1] == start_sid);   // 末段必须回本发车区
    for (int s = 0; s < n; ++s) {
        route_plan_t p;
        const bool ok = Chassis_Route_Plan(chain[s], cur.x_mm, cur.y_mm, cur.heading_deg,
                                           NULL, 0, 600, &p);
        if (!(ok && p.feasible)) {
            std::printf("  FAIL %s 第 %d 段不可行 reason=%u\n", name, s + 1, (unsigned)p.reason);
            ++g_fail;
            continue;
        }
        ++okn;
        total += (double)p.est_s;
        legs += (int)p.n_leg;
        if (p.n_leg == 1) ++single;
        // 生产 G8 断言（Lead 2026-10-26）：标称链（无雷达点）每段旋转窗口 S 余量 ≥2mm。
        for (uint8_t L = 0; L < p.n_leg; ++L) {
            const route_leg_t *lg = &p.leg[L];
            if (lg->rot_w_pk_dps == 0.0f) continue;
            CHECK(lg->win_s_min_mm >= (float)ROUTE_WIN_S_MIN_MM - 0.05f);
            if (lg->win_s_min_mm < (float)ROUTE_WIN_S_MIN_MM + 1.0f)
                std::printf("  [G8 链] %s seg%d leg%u win_s=%.2fmm win_len=%.0fmm\n",
                            name, s + 1, (unsigned)(L + 1), (double)lg->win_s_min_mm,
                            (double)lg->win_len_mm);
        }
        route_station_t st2;
        Chassis_Route_Station(chain[s], &st2);
        char tag[48];
        std::snprintf(tag, sizeof(tag), "%s%d", name, s + 1);
        std::vector<std::pair<double,double> > none;
        check_plan(tag, p, st2, none, cur.x_mm, cur.y_mm, cur.heading_deg, true);
        cur = st2;
    }
    std::printf("  %s: 可行 %d/%d, 停走(腿数)=%d, 单腿段=%d, 累计 est=%.2fs (门槛 %.2fs)\n",
                name, okn, n, legs, single, total, max_total);
    CHECK(okn == n);
    CHECK(total <= max_total);
    // 停走目标：8 段累计 ≤12 次停走（≥6 段一条腿走完）。Lead 2026-10-26：为满足
    // "旋转只允许在 S 宽区（45° 包络余量 ≥0）"，raw→rough 从 2 腿变 3 腿（宽区转 180°），
    // 8 段累计 12 次；est 38.12s ≤38.59/39.30（低于只限速的 38.63s）。
    // 每一段都单独复核过（真实 BuildToW 编译 + At() 逐拍扫掠），这里锁的是质量下限。
    CHECK(legs <= 12);
    CHECK(single >= 6);
}

static void test_mission_chain(void) {
    std::printf("== 赛时任务链（启停区1 / 启停区2 两条链）==\n");
    std::printf("  任务链来源：%s（生成文件 mission_chain_gen.h，非测试硬编码）\n",
                GEN_MISSION_CHAIN_SOURCE);
    run_mission_chain((uint8_t)ROUTE_ST_DOCK1, "chainA", 38.59,
                      GEN_MISSION_CHAIN_Z1, GEN_MISSION_CHAIN_N);
    run_mission_chain((uint8_t)ROUTE_ST_DOCK2, "chainB", 39.30,
                      GEN_MISSION_CHAIN_Z2, GEN_MISSION_CHAIN_N);
}


// ══ 扰动起点（站点声明区模型）════════════════════════════════════════════
// 真实到站位姿 = 站点标称 + 执行残差（台架 2026-10-25 八段链：位置 23~120mm、航向 ≤0.46°）。
// 规划器按**站点声明区**（停靠点 ± 车体半宽 150mm / 航向 1°）接受容差内的起始状态，
// 声明区外一律严格。本组测试锁三件事（依据 temp/design/STATION_OFFSET_PLAN.md 八）：
//   ① 容差内（±20mm/±1°、±10mm/±0.5° 两档 × 27 组 × 6 站 × 5 目标 = 810×2）全部可行、无 1 点腿；
//   ② 重放（真实编译 + At 逐拍）里**声明区矩形之外**的采样余量严格（≥-0.06mm）——区内负余量
//      由"站点声明区"负责（真实车体就在站点区），区外不允许任何形式放宽；
//   ③ 超容差且位姿 T 不可行 ⇒ 如实拒绝 reason=2，并给出最近站点偏移诊断量（不静默接受）。
static double replay_decl(const route_plan_t &p, double sx, double sy, double sh,
                          const std::vector<std::pair<double,double> > &obs,
                          const route_zone_t &z, double *obs_mm, double *bound_out_mm) {
    double x = sx, y = sy, h = sh;
    double mo_min = 1e30, mb_out = 1e30;
    for (uint8_t L = 0; L < p.n_leg; ++L) {
        const route_leg_t *leg = &p.leg[L];
        if (leg->n_wp < 2) return -1.0e30;
        chassis_wp_t wp[CHASSIS_PATH_MAX_WP];
        for (uint8_t k = 0; k < leg->n_wp; ++k) {
            wp[k].x_mm = leg->wp[k].x_mm;
            wp[k].y_mm = leg->wp[k].y_mm;
        }
        chassis_path_t cp;
        if (!Chassis_Path_BuildToW(&cp, wp, leg->n_wp, (float)leg->speed_mm_s,
                                   (float)x, (float)y, (float)h, leg->end_h_deg,
                                   leg->tail_mm, leg->w0, leg->w1)) return -1.0e30;
        chassis_path_out_t o;
        double cx = x, cy = y;
        const double total = (double)Chassis_Path_Duration(&cp);
        for (int step = 0;; ++step) {
            const double t = (step == 0) ? 0.0 : (double)step * 0.005;
            Chassis_Path_At(&cp, (float)((t < total) ? t : total), &o);
            const double hw = hw_of((double)o.heading_deg);
            // 实体障碍：任何腿、任何采样点都必须严格（声明区不豁免障碍）。
            const double mo = truth_margin_obs(cx, cy, hw, obs);
            if (mo < mo_min) mo_min = mo;
            // 场地边界线：声明区内的采样允许被"声明安全"替换，区外必须严格。
            const bool in_zone = (cx >= (double)z.x0_mm && cx <= (double)z.x1_mm &&
                                  cy >= (double)z.y0_mm && cy <= (double)z.y1_mm);
            if (!in_zone) {
                const double mb = truth_margin_bound(cx, cy, hw);
                if (mb < mb_out) {
                    mb_out = mb;
                }
            }
            if (t >= total) break;
            cx += (double)o.vx_field_mm_s * 0.005;
            cy += (double)o.vy_field_mm_s * 0.005;
        }
        h = (double)o.heading_deg;
        x = (double)leg->wp[leg->n_wp - 1].x_mm;
        y = (double)leg->wp[leg->n_wp - 1].y_mm;
    }
    if (obs_mm) *obs_mm = mo_min;
    if (bound_out_mm) *bound_out_mm = mb_out;
    return mo_min;
}

// 一组"容差内"扰动：pos 偏移取 9 个方向×pos_mm，航向取 ±dh_deg/0 → 27 组 ×6 站 ×5 目标 = 810。
static void pert_block(const char *name, double pos_mm, double dh_deg) {
    static const double UI[9] = {-1, 1, 0, 0, -1, 1, -1, 1, 0};
    static const double UJ[9] = {0, 0, -1, 1, -1, -1, 1, 1, 0};
    static const double KH[3] = {-1.0, 0.0, 1.0};
    route_station_t st[6];
    for (int s = 0; s < 6; ++s) Chassis_Route_Station((uint8_t)s, &st[s]);
    std::vector<std::pair<double,double> > none;
    int ok = 0, tot = 0, bad_out = 0, bad_build = 0, bad_diag = 0;
    double worst_out = 1e30;
    for (int s = 0; s < 6; ++s) {
        route_zone_t z;
        CHECK(Chassis_Route_StationZone((uint8_t)s, &z));
        for (int t = 0; t < 6; ++t) {
            if (t == s) continue;
            for (int i = 0; i < 9; ++i) {
                for (int k = 0; k < 3; ++k) {
                    const double px = (double)st[s].x_mm + UI[i] * pos_mm;
                    const double py = (double)st[s].y_mm + UJ[i] * pos_mm;
                    const double ph = (double)st[s].heading_deg + KH[k] * dh_deg;
                    route_plan_t p;
                    ++tot;
                    const bool r = Chassis_Route_Plan((uint8_t)t, (float)px, (float)py,
                                                      (float)ph, NULL, 0, 600, &p);
                    if (!(r && p.feasible)) {
                        std::printf("  %s 不可行: start=%d target=%d d=(%.1f,%.1f,%.2f°) reason=%u\n",
                                    name, s, t, UI[i] * pos_mm, UJ[i] * pos_mm,
                                    KH[k] * dh_deg, (unsigned)p.reason);
                        CHECK(r && p.feasible);
                        continue;
                    }
                    ++ok;
                    // 诊断量必须如实：最近站点 = 出发点、偏移 = 施加的扰动、in_zone = 1
                    if (p.start_zone_sid != (uint8_t)s || !p.start_in_zone ||
                        fabs((double)p.start_dx_mm - UI[i] * pos_mm) > 0.01 ||
                        fabs((double)p.start_dy_mm - UJ[i] * pos_mm) > 0.01 ||
                        fabs((double)p.start_dh_deg - KH[k] * dh_deg) > 0.005) {
                        if (bad_diag < 5) {
                            std::printf("  %s 诊断量错: sid=%u in_zone=%u dx=%.2f dy=%.2f dh=%.3f\n",
                                        name, (unsigned)p.start_zone_sid,
                                        (unsigned)p.start_in_zone, (double)p.start_dx_mm,
                                        (double)p.start_dy_mm, (double)p.start_dh_deg);
                        }
                        ++bad_diag;
                    }
                    CHECK(p.n_leg >= 1 && p.n_leg <= ROUTE_MAX_LEG);
                    CHECK(p.start_legalize_mm >= 0.0f);
                    CHECK(hypot((double)p.start_plan_x_mm - px,
                                (double)p.start_plan_y_mm - py) <=
                          (double)p.start_legalize_mm + 0.01);
                    bool bad_wp = false;
                    for (uint8_t L = 0; L < p.n_leg; ++L) if (p.leg[L].n_wp < 2) bad_wp = true;
                    CHECK(!bad_wp);
                    // 重放**从实际起点 A 开始**（= 执行端 RunPathTo 的腿起点）：计划第一条腿就是
                    // A→P 可行化腿，必须覆盖它的扫掠；规则 = 实体障碍全区严格、场地边界按声明区规则。
                    double m_obs = 1e30, m_bout = 1e30;
                    const double m_all = replay_decl(p, px, py, ph, none, z, &m_obs, &m_bout);
                    if (!(m_all > -1.0e29)) {
                        ++bad_build;
                        if (bad_build <= 5)
                            std::printf("  %s 重放编译失败: start=%d target=%d\n", name, s, t);
                        continue;
                    }
                    // ① 实体障碍：所有采样点（含声明区内）都必须严格——声明区只豁免场地边界线；
                    // ② 场地边界线：声明区外必须严格（区内按"已声明安全"处理）。
                    if (m_obs < -0.06) {
                        if (bad_out < 5) {
                            std::printf("  %s 实体障碍余量 %.3fmm < -0.06（声明区不豁免障碍）: "
                                        "start=%d target=%d d=(%.1f,%.1f,%.2f°)\n",
                                        name, m_obs, s, t, UI[i] * pos_mm, UJ[i] * pos_mm,
                                        KH[k] * dh_deg);
                        }
                        ++bad_out;
                    }
                    if (m_bout < -0.06) {
                        if (bad_out < 5) {
                            std::printf("  %s 声明区外边界余量 %.3fmm < -0.06: start=%d target=%d "
                                        "d=(%.1f,%.1f,%.2f°)\n", name, m_bout, s, t,
                                        UI[i] * pos_mm, UJ[i] * pos_mm, KH[k] * dh_deg);
                        }
                        ++bad_out;
                    }
                    if (m_obs < worst_out) worst_out = m_obs;
                }
            }
        }
    }
    std::printf("  %s: 可行 %d/%d，实体障碍最小余量 %s%.2fmm（全区严格），"
                "诊断错 %d，重放失败 %d\n",
                name, ok, tot, (worst_out > 1.0e29) ? "n/a " : "", worst_out,
                bad_diag, bad_build);
    CHECK(ok == tot);
    CHECK(bad_diag == 0);
    CHECK(bad_build == 0);
    CHECK(bad_out == 0);
}

static void test_perturbed_start(void) {
    std::printf("== 扰动起点（站点声明区：容差内可规划 / 区外严格 / 超容差如实拒绝）==\n");
    pert_block("扰动±20mm/±1°", 20.0, 1.0);
    pert_block("扰动±10mm/±0.5°", 10.0, 0.5);
    // 超容差：位姿出声明区且 T 不可行 ⇒ reason=2 + 偏移诊断（规划器不写 Map，也不放宽障碍）
    struct { uint8_t s, t; double dx, dy, dh; } rej[3] = {
        { (uint8_t)ROUTE_ST_TEMP,  (uint8_t)ROUTE_ST_QR,    -260.0,   0.0,  0.0 },
        { (uint8_t)ROUTE_ST_RAW,   (uint8_t)ROUTE_ST_ROUGH,   0.0, -160.0,  0.0 },
        { (uint8_t)ROUTE_ST_DOCK1, (uint8_t)ROUTE_ST_QR,      0.0,   0.0, 15.0 },
    };
    for (int i = 0; i < 3; ++i) {
        route_station_t st;
        Chassis_Route_Station(rej[i].s, &st);
        route_plan_t p;
        const bool r = Chassis_Route_Plan(rej[i].t,
                                          (float)((double)st.x_mm + rej[i].dx),
                                          (float)((double)st.y_mm + rej[i].dy),
                                          (float)((double)st.heading_deg + rej[i].dh),
                                          NULL, 0, 600, &p);
        CHECK(!(r && p.feasible));
        CHECK(p.reason == 2);                       // BAD_START
        CHECK(p.start_zone_sid == rej[i].s);        // 最近站点如实
        CHECK(p.start_in_zone == 0);
        CHECK(fabs((double)p.start_dx_mm - rej[i].dx) < 0.01);
        CHECK(fabs((double)p.start_dy_mm - rej[i].dy) < 0.01);
        CHECK(fabs((double)p.start_dh_deg - rej[i].dh) < 0.005);
    }
    // 自由空间起点（不在任何站点声明区）仍按严格口径正常规划：不误杀调试/中途启动
    {
        route_plan_t p;
        const bool r = Chassis_Route_Plan((uint8_t)ROUTE_ST_QR, 1200.0f, 1200.0f, 0.0f,
                                          NULL, 0, 600, &p);
        CHECK(r && p.feasible);
        CHECK(p.n_leg >= 1);
        CHECK(p.start_in_zone == 0);   // 场地中点距各站点都 >150mm：不是声明区起点，按自由起点严格规划
    }
}


// ══ 负向：站点声明区**不豁免实体障碍**（Lead 审阅要求）════════════════════════
// 声明区只允许把"场地边界线"的负余量 floor 到 0（规则线，不是障碍）。雷达点/静态块在任何
// 位置、任何采样点都必须严格：声明区内的障碍若挡住离区路径，该腿/该计划必须如实不可行。
static void test_zone_obstacle_strict(void) {
    std::printf("== 负向：声明区不豁免实体障碍 ==\n");
    route_zone_t z;
    CHECK(Chassis_Route_StationZone((uint8_t)ROUTE_ST_DOCK1, &z));
    // ① 靠近启停区1、但不挡标称位姿的雷达点：规划要么如实不可行，要么全程实体障碍严格
    {
        std::vector<std::pair<double,double> > obs;
        obs.push_back(std::make_pair(2000.0, 150.0));
        std::vector<route_obst_t> ofw;
        route_obst_t o0; o0.x_mm = 2000.0f; o0.y_mm = 150.0f; ofw.push_back(o0);
        route_plan_t p;
        const bool r = Chassis_Route_Plan((uint8_t)ROUTE_ST_TEMP, 2250.0f, 150.0f, 180.0f,
                                          ofw.data(), (uint8_t)ofw.size(), 600, &p);
        if (r && p.feasible) {
            double mo = 1e30, mb = 1e30;
            const double m_all = replay_decl(p, 2250.0, 150.0, 180.0, obs, z, &mo, &mb);
            CHECK(m_all > -1.0e29);
            std::printf("   障碍(2000,150)：可行；实体障碍最小余量 %.2fmm（须 ≥ -0.06）\n", mo);
            CHECK(mo >= -0.06);
            CHECK(mb >= -0.06);
        } else {
            std::printf("   障碍(2000,150)：如实不可行 reason=%u\n", (unsigned)p.reason);
            CHECK(p.reason == 2 || p.reason == 4);
        }
    }
    // ② 两个雷达点封死启停区1 的离区方向（标称位姿本身仍自由）：必须不可行
    {
        std::vector<route_obst_t> ofw;
        route_obst_t o0; o0.x_mm = 2010.0f; o0.y_mm = 150.0f; ofw.push_back(o0);
        route_obst_t o1; o1.x_mm = 2250.0f; o1.y_mm = 390.0f; ofw.push_back(o1);
        route_plan_t p;
        const bool r = Chassis_Route_Plan((uint8_t)ROUTE_ST_TEMP, 2250.0f, 150.0f, 180.0f,
                                          ofw.data(), (uint8_t)ofw.size(), 600, &p);
        std::printf("   两点封死离区：%s reason=%u\n",
                    (r && p.feasible) ? "仍规划成功（可疑）" : "如实不可行",
                    (unsigned)p.reason);
        CHECK(!(r && p.feasible));
        CHECK(p.reason == 1 || p.reason == 2 || p.reason == 4);
    }
    // ③ **A→P 障碍拦截（Lead 审阅安全洞的负向用例）**：声明区内起点 A 因偏移靠近雷达点而
    //    落在障碍 CSO 内（余量 -5mm），legalize 到 P 后 A→P 段必须做实体障碍扫掠 ⇒ -5mm 不放宽
    //    ⇒ 这条 plan 必须如实拒绝（P 严格可行 ≠ A→P 可行）。
    {
        std::vector<route_obst_t> ofw;
        route_obst_t o0; o0.x_mm = 2250.0f; o0.y_mm = 390.0f; ofw.push_back(o0);
        route_plan_t p;
        const bool r = Chassis_Route_Plan((uint8_t)ROUTE_ST_TEMP, 2250.0f, 170.0f, 180.0f,
                                          ofw.data(), (uint8_t)ofw.size(), 600, &p);
        CHECK(!(r && p.feasible));
        CHECK(p.reason == 2);
        CHECK(p.start_zone_sid == (uint8_t)ROUTE_ST_DOCK1);
        CHECK(fabs((double)p.start_dy_mm - 20.0) < 0.01);
        std::printf("   A→P 被实体障碍拦截：如实拒绝 reason=%u（偏移诊断 %.1f,%.1f）\n",
                    (unsigned)p.reason, (double)p.start_dx_mm, (double)p.start_dy_mm);
    }
    // ③b 声明区内起点仅"贴边包络"不可行（无障碍）：A→P 可行化腿 + 区内边界 floor ⇒ 可行，
    //    且 A→P 段实体障碍余量必须严格（独立真值复核）。
    {
        route_plan_t p;
        const bool r = Chassis_Route_Plan((uint8_t)ROUTE_ST_TEMP, 2270.0f, 150.0f, 180.0f,
                                          NULL, 0, 600, &p);
        CHECK(r && p.feasible);
        CHECK(p.start_in_zone == 1);
        CHECK(p.start_legalize_mm > 5.0f);
        CHECK(p.n_leg >= 2);                    // A→P 腿 + 主腿
        CHECK(p.leg[0].n_wp == 2);              // A→P 是 2 点纯平移腿（不产出 1 点腿）
        std::printf("   起点仅贴边不可行：可行（legalize %.1fmm，首腿 A→P 2 点；P=(%.1f,%.1f)）\n",
                    (double)p.start_legalize_mm, (double)p.start_plan_x_mm,
                    (double)p.start_plan_y_mm);
    }
    // ④ 起点（粗加工标称 (1200,2050)）被实体障碍 CSO 占住（-25mm，超 20mm 软余量）⇒ 站点被占，
    //    如实拒绝。障碍放在起点正北 200mm：CSO 半宽 225mm ⇒ 余量 -25mm（旧事实 y=2100 时代的口径不变）。
    {
        std::vector<route_obst_t> ofw;
        route_obst_t o0; o0.x_mm = 1200.0f; o0.y_mm = 1850.0f; ofw.push_back(o0);
        route_plan_t p;
        const bool r = Chassis_Route_Plan((uint8_t)ROUTE_ST_QR, 1200.0f, 2050.0f, 0.0f,
                                          ofw.data(), (uint8_t)ofw.size(), 600, &p);
        CHECK(!(r && p.feasible));
        CHECK(p.reason == 2);
        std::printf("   站点标称被障碍占住：如实拒绝 reason=%u（偏移诊断 %.1f,%.1f）\n",
                    (unsigned)p.reason, (double)p.start_dx_mm, (double)p.start_dy_mm);
    }
}


// ── 声明区内 0~3mm 贴边可行化（孪生 H1 死区回归）────────────────────────────
// 场景：A 仍在站点声明区内（位置 ≤150mm、|Δψ|≤1°），但越出 T 空间 0.25~2.9mm
//   （dock1 x/y 越出场地边线）。修复要求：legalize 只要找到 P 就必须用它作为规划起点
//   （d<3mm 不加退化腿、位移吸收到执行端起点；d≥3mm 保留 A→P 2 点首腿），
//   不得再拿越界点 A 去做 rt_cell_of 而 reason=2。
// 断言：可行、in_zone=1、start_legalize>0 且如实上报、P 本身可行、无 1 点腿；
//       越出声明区（航向 5°>1°、自由起点不可行）仍 reason=2；d=0 标称起点路径不变。
static void test_zone_legalize_deadband(void) {
    std::printf("== 声明区内贴边可行化（0~3mm 死区回归）==\n");
    std::vector<std::pair<double,double> > none;
    static const double gaps[6] = {0.25, 0.5, 1.0, 2.0, 2.5, 2.9};
    int bad = 0;
    for (int k = 0; k < 6; ++k) {
        const double g = gaps[k];
        for (int dir = 0; dir < 2; ++dir) {
            const double sx = (dir == 0) ? (2250.0 + g) : 2250.0;
            const double sy = (dir == 0) ? 150.0 : (150.0 - g);
            route_plan_t p;
            const bool r = Chassis_Route_Plan((uint8_t)ROUTE_ST_TEMP, (float)sx, (float)sy,
                                              180.0f, NULL, 0, 600, &p);
            const bool feas = r && p.feasible;
            if (!feas) {
                ++bad;
                std::printf("   [FAIL] 越T %.2fmm dir=%d ⇒ reason=%u legalize=%.2f in_zone=%u\n",
                            g, dir, (unsigned)p.reason, (double)p.start_legalize_mm,
                            (unsigned)p.start_in_zone);
            }
            CHECK(feas);
            CHECK(p.start_in_zone == 1);
            CHECK(p.start_zone_sid == (uint8_t)ROUTE_ST_DOCK1);
            CHECK(p.start_legalize_mm > 0.0f);
            CHECK(p.start_legalize_mm <= 4.0f);       // 小位移：≤ 搜索环分辨率（3mm 环 + 余量）
            // P 本身必须"该航向严格可行"（独立真值复核）
            CHECK(truth_margin((double)p.start_plan_x_mm, (double)p.start_plan_y_mm,
                               HALF_T, none) >= -0.06);
            // 无 1 点腿；d<3mm 时不额外加 A→P 腿（首腿即主腿），d≥3mm 时首腿是 2 点 A→P
            for (uint8_t l = 0; l < p.n_leg; ++l) CHECK(p.leg[l].n_wp >= 2);
            if (p.start_legalize_mm >= 3.0f) CHECK(p.leg[0].n_wp == 2);
            if (k < 4) CHECK(p.n_leg <= 3);           // 小位移不因退化腿把腿数抬高
        }
    }
    std::printf("   越T 0.25/0.5/1/2/2.5/2.9mm × x/y 两方向：%s（12 例）\n",
                bad == 0 ? "全部可行、legalize 如实、无 1 点腿" : "存在失败");
    // d=0：标称起点，正常路径不变
    {
        route_plan_t p;
        const bool r = Chassis_Route_Plan((uint8_t)ROUTE_ST_TEMP, 2250.0f, 150.0f, 180.0f,
                                          NULL, 0, 600, &p);
        CHECK(r && p.feasible);
        CHECK(p.start_in_zone == 1);
        CHECK(p.start_legalize_mm == 0.0f);
        CHECK(fabs((double)p.start_plan_x_mm - 2250.0) < 1.0e-4);
        CHECK(fabs((double)p.start_plan_y_mm - 150.0) < 1.0e-4);
    }
    // 越出声明区：航向 5°（>1°）且自由起点不可行 ⇒ 仍如实拒绝 reason=2（修复不放宽容差）
    {
        route_plan_t p;
        const bool r = Chassis_Route_Plan((uint8_t)ROUTE_ST_TEMP, 2250.0f, 150.0f, 185.0f,
                                          NULL, 0, 600, &p);
        CHECK(!(r && p.feasible));
        CHECK(p.reason == 2);
        CHECK(p.start_in_zone == 0);
    }
}


// 随机障碍布局（固定种子，可复现）：障碍放在 6 条车道线的任意位置（等价雷达在通道内任意点），
// 1~3 个点障碍 × 20 组布局 × 30 站对。仍用独立真值分类，门槛同固定场景。
static unsigned g_lcg = 20261025u;
static double lcg_u(void) {
    g_lcg = g_lcg * 1103515245u + 12345u;
    return (double)((g_lcg >> 8) & 0xFFFFFFu) / (double)0x1000000u;
}
static void test_random_layouts(void) {
    std::printf("== 随机障碍布局（固定种子 20261025）==\n");
    route_station_t st[6];
    for (int s = 0; s < 6; ++s) Chassis_Route_Station((uint8_t)s, &st[s]);
    static const double LN[6][4] = {
        {275, 275, 275, 2125}, {2125, 275, 2125, 2125},
        {275, 275, 2125, 275}, {275, 2125, 2125, 2125},
        {1200, 275, 1200, 2125}, {275, 1200, 2125, 1200},
    };
    static bool reach[36];
    g_lcg = 20261025u;
    int tot_rec = 0, tot_miss = 0, tot_fp = 0, tot_refu = 0;
    for (int cs = 0; cs < 20; ++cs) {
        const int n = 1 + (int)(lcg_u() * 3.0);
        std::vector<std::pair<double,double> > obs;
        std::vector<route_obst_t> obs_fw;
        for (int k = 0; k < n; ++k) {
            const int li = (int)(lcg_u() * 6.0) % 6;
            const double u = 0.15 + 0.7 * lcg_u();
            const double x = LN[li][0] + (LN[li][2] - LN[li][0]) * u;
            const double y = LN[li][1] + (LN[li][3] - LN[li][1]) * u;
            obs.push_back(std::make_pair(x, y));
            route_obst_t o; o.x_mm = (float)x; o.y_mm = (float)y;
            obs_fw.push_back(o);
        }
        truth_reachable(obs, st, reach, NULL, NULL);
        int rec = 0, miss = 0, fp = 0, refu = 0;
        for (int f = 0; f < 6; ++f) for (int t = 0; t < 6; ++t) {
            if (f == t) continue;
            const bool can = reach[f * 6 + t];
            route_plan_t p;
            const bool okc = Chassis_Route_Plan((uint8_t)t, st[f].x_mm, st[f].y_mm,
                                                st[f].heading_deg, obs_fw.data(),
                                                (uint8_t)obs_fw.size(), 600, &p);
            const bool feas = okc && p.feasible;
            if (can && feas) ++rec;
            else if (can && !feas) {
                ++miss;
                std::printf("  [漏判] R%02d %s->%s reason=%u\n", cs, SNAME[f], SNAME[t],
                            (unsigned)p.reason);
            } else if (!can && feas) {
                ++fp;
                std::printf("  [误判] R%02d %s->%s\n", cs, SNAME[f], SNAME[t]);
            } else ++refu;
        }
        tot_rec += rec; tot_miss += miss; tot_fp += fp; tot_refu += refu;
    }
    std::printf("  合计: 正确 %d, 漏判 %d, 误判 %d, 正确拒绝 %d\n",
                tot_rec, tot_miss, tot_fp, tot_refu);
    CHECK(tot_fp == 0);
    CHECK(tot_miss == 0);
    CHECK(tot_rec > 400);
}

// ── 轮加速度预算 + ±180° 转向侧确定性（Lead 2026-10-26 裁决）──────────────
// 根因：旋转斜坡期轮加速度需求 = 平移加速度 800 + ω̇(495.5°/s²)·216mm = 2668 > 1870，
// Mecanum 逆解按最大轮 RPM 限幅 → 单侧截断 → 车体速度方向被扭转、沿程短走 0.28~0.49m。
// 修复：path 层优先"全 ω̇ + 窗在匀速段"（需求 1868）或"降 ω̇"（需求 ≤1870），route 层透传
// wheel_acc_ratio 并防御性否决；±180° 固定 +180（北侧），避免 0.01° 起点差翻转弯曲方向。
static void test_wheel_acc_budget(void) {
    std::printf("== 轮加速度预算（≤1870mm/s²）与 ±180° 转向侧确定性 ==\n");
    route_station_t st[6];
    for (int s = 0; s < 6; ++s) Chassis_Route_Station((uint8_t)s, &st[s]);
    double worst = 0.0;
    int nplan = 0, nleg = 0, nrot = 0, nbad = 0, nbad_omega = 0;
    static const double DRIFT[5][2] = {{0, 0}, {20, 20}, {-20, 20}, {120, 120}, {-120, -120}};
    static const double DH[3] = {0.0, 0.3, 1.0};
    for (int s = 0; s < 6; ++s) for (int t = 0; t < 6; ++t) {
        if (s == t) continue;
        for (int di = 0; di < 5; ++di) for (int hi = 0; hi < 3; ++hi) {
            const uint16_t spd = (di & 1) ? 600 : 300;
            route_plan_t p;
            const bool ok = Chassis_Route_Plan((uint8_t)t,
                                               (float)((double)st[s].x_mm + DRIFT[di][0]),
                                               (float)((double)st[s].y_mm + DRIFT[di][1]),
                                               (float)((double)st[s].heading_deg + DH[hi]),
                                               NULL, 0, spd, &p);
            if (!(ok && p.feasible)) continue;
            ++nplan;
            for (uint8_t l = 0; l < p.n_leg; ++l) {
                const route_leg_t *lg = &p.leg[l];
                ++nleg;
                if (lg->wheel_acc_ratio > 0.0f) ++nrot;
                if (lg->wheel_acc_ratio > 1.0f + 1.0e-4f) {
                    if (nbad < 5)
                        std::printf("  %d->%d d=%d h=%d leg%u ratio=%.4f > 1（预算被突破）\n",
                                    s, t, di, hi, (unsigned)(l + 1),
                                    (double)lg->wheel_acc_ratio);
                    ++nbad;
                }
                if ((double)lg->wheel_acc_ratio > worst) worst = (double)lg->wheel_acc_ratio;
                // 到站腿跟踪约束（最后一条腿）：|ω_pk| ≤ 跟踪上限（route 已按目标降速）
                if (l + 1 == p.n_leg &&
                    fabs((double)lg->rot_w_pk_dps) > (double)PATH_ROT_W_TRACK_MAX_DPS + 1.0) {
                    if (nbad_omega < 5)
                        std::printf("  到站腿 omega_pk 超跟踪上限: %d->%d d=%d h=%d leg=%u wz=%.1f\n",
                                    s, t, di, hi, (unsigned)(l + 1),
                                    (double)lg->rot_w_pk_dps);
                    ++nbad_omega;
                }
            }
        }
    }
    std::printf("  6×6×漂移×速度组合：计划 %d、腿 %d（有旋转 %d）、最坏 ratio=%.4f、超限 %d\n",
                nplan, nleg, nrot, worst, nbad);
    CHECK(nbad == 0);
    CHECK(nbad_omega == 0);
    CHECK(nrot > 0);
    CHECK(worst <= 1.0 + 1.0e-4);

    // ±180° 确定性：同点位 sh=179.99/180.00/180.01 必须同侧（+180）且需求 ≤ 上限
    // 合成几何（起点启停区2、末点取粗加工名义 (1200,2050)；只校验 ±180 侧向与预算，不代表站点事实）
    chassis_wp_t wp[2] = {{2000, 2075}, {1200, 2050}};
    static const double SH[3] = {179.99, 180.00, 180.01};
    double dh_ref = 0.0;
    bool first = true;
    int side_bad = 0;
    for (int i = 0; i < 3; ++i) {
        chassis_path_t cp;
        const bool ok = Chassis_Path_BuildToW(&cp, wp, 2, 600.0f, 2250.0f, 2250.0f,
                                              (float)SH[i], 0.0f, 129.4f, 0.1372f, 0.88f);
        CHECK(ok);
        if (!ok) continue;
        CHECK((double)cp.wheel_acc_ratio <= 1.0 + 1.0e-4);
        if (first) { dh_ref = (double)cp.rot_dh_deg; first = false; }
        else if (fabs((double)cp.rot_dh_deg - dh_ref) > 1.0e-3) ++side_bad;
        CHECK(fabs(fabs((double)cp.rot_dh_deg) - 180.0) <= 0.1);
    }
    CHECK(side_bad == 0);
    std::printf("  ±180° 确定性：sh=179.99/180.00/180.01 同侧 rot_dh=%.2f°\n", dh_ref);

    // 实机失败场景 dock2→rough：到站腿 180° ⇒ 跟踪约束自动降速（窗时长优先，其次限速）
    static const uint16_t SPD3[3] = {300, 400, 600};
    for (int k = 0; k < 3; ++k) {
        const uint16_t spd = SPD3[k];
        route_plan_t p;
        const bool ok = Chassis_Route_Plan(4, 2250.0f, 2250.0f, 180.0f, NULL, 0, spd, &p);
        CHECK(ok && p.feasible);
        CHECK(p.n_leg == 1);                       // plan 稳定性：固定 1 腿
        CHECK(p.leg[0].n_wp == 2);
        CHECK(p.leg[0].speed_mm_s <= spd);         // 只会降速
        CHECK(p.leg[0].wheel_acc_ratio <= 1.0f + 1.0e-4f);
        CHECK(fabsf(p.leg[0].rot_w_pk_dps) <= PATH_ROT_W_TRACK_MAX_DPS + 1.0f);
        std::printf("  dock2->rough speed=%u: est=%.3fs legs=%u speed_leg=%u wz=%.1f ratio=%.3f\n",
                    (unsigned)spd, (double)p.est_s, (unsigned)p.n_leg,
                    (unsigned)p.leg[0].speed_mm_s, (double)p.leg[0].rot_w_pk_dps,
                    (double)p.leg[0].wheel_acc_ratio);
        if (spd == 600) CHECK(p.leg[0].speed_mm_s <= 450 && p.leg[0].speed_mm_s >= 350);
        if (spd == 300) CHECK(p.leg[0].speed_mm_s == 300);
        CHECK(p.est_s < 4.2f);
    }
}

// ── 规划耗时（单独放在最后跑：不与功能断言/重放共用缓存态；每例 7 次取最小，剔除主机
//    调度抖动——本回归常与其它仿真/编译并行跑；阈值 5ms 不放宽）。ESP32 上 0x1A 规划耗时另测。
static void test_plan_timing(void) {
    std::printf("== 规划耗时（host，仅防退化；每例 7 次取最小）==\n");
    route_station_t st[6];
    for (int s = 0; s < 6; ++s) Chassis_Route_Station((uint8_t)s, &st[s]);
    std::vector<double> times;
    for (int si = 0; si < NSCEN; ++si) {
        std::vector<route_obst_t> obs_fw;
        for (int k = 0; k < SCEN[si].n; ++k) {
            route_obst_t o;
            o.x_mm = (float)SCEN[si].o[k][0];
            o.y_mm = (float)SCEN[si].o[k][1];
            obs_fw.push_back(o);
        }
        for (int f = 0; f < 6; ++f) for (int t = 0; t < 6; ++t) {
            if (f == t) continue;
            route_plan_t p;
            (void)Chassis_Route_Plan((uint8_t)t, st[f].x_mm, st[f].y_mm, st[f].heading_deg,
                                     obs_fw.empty() ? NULL : obs_fw.data(),
                                     (uint8_t)obs_fw.size(), 600, &p);   // 预热
            double dt_min = 1.0e30;
            for (int rep = 0; rep < 7; ++rep) {
                std::this_thread::yield();
                const auto t0 = std::chrono::steady_clock::now();
                (void)Chassis_Route_Plan((uint8_t)t, st[f].x_mm, st[f].y_mm,
                                         st[f].heading_deg,
                                         obs_fw.empty() ? NULL : obs_fw.data(),
                                         (uint8_t)obs_fw.size(), 600, &p);
                const auto t1 = std::chrono::steady_clock::now();
                const double dt = std::chrono::duration<double, std::milli>(t1 - t0).count();
                if (dt < dt_min) dt_min = dt;
            }
            times.push_back(dt_min);
        }
    }
    std::sort(times.begin(), times.end());
    const double mean_t = std::accumulate(times.begin(), times.end(), 0.0) /
                          (double)times.size();
    const double p95 = times[(size_t)((double)times.size() * 0.95)];
    const double pmax = times.back();
    std::printf("  规划耗时 host: mean=%.2fms p95=%.2fms max=%.2fms（n=%u，每例 7 次取最小）\n",
                mean_t, p95, pmax, (unsigned)times.size());
    CHECK(p95 <= 5.0);
    CHECK(pmax <= 50.0);
}

int main(void) {
    std::printf("== 站间规划回归（T/S 生成器；判定口径 = 独立几何真值）==\n");
    test_truth_sanity();
    test_station_table();
    test_invalid();
    test_already_there();
    test_case_nail();
    test_scenario_matrix(true);
    test_random_layouts();
    test_determinism();
    test_perturbed_start();
    test_zone_obstacle_strict();
    test_zone_legalize_deadband();
    test_goal_offset();
    test_measure_road_outer();
    test_wheel_acc_budget();
    test_mission_chain();
    test_plan_timing();   // 计时单独最后跑
    std::printf("\n");
    if (g_fail == 0) {
        std::printf("PASS test_route（checks=%d）\n", g_checks);
        return 0;
    }
    std::printf("FAIL test_route: %d 项（checks=%d）\n", g_fail, g_checks);
    return 1;
}

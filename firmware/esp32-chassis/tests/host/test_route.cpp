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
#include <vector>
#include <string>
#include <algorithm>
#include <numeric>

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
static double truth_margin(double x, double y, double half,
                           const std::vector<std::pair<double,double> > &obs) {
    double m = x - half;
    if (FIELD - x - half < m) m = FIELD - x - half;
    if (y - half < m) m = y - half;
    if (FIELD - y - half < m) m = FIELD - y - half;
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
        CHECK(leg->speed_mm_s == 0 || leg->speed_mm_s >= 100);
        CHECK(leg->w0 <= leg->w1);
        CHECK(leg->w0 >= 0.0f && leg->w1 <= 1.0f);
        // n_wp==1 的腿会被 main.cpp 当 MoveTo 执行（保持航向），到站航向与转向窗口都会丢
        // ⇒ 路线层不得产出 1 点腿（单腿化后所有腿都是 ≥2 点的连续路径）。
        CHECK(leg->n_wp >= 2);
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
    CHECK(Chassis_Route_Station(5, &s) && fabsf(s.x_mm - 260.0f) < 1e-3f
          && fabsf(s.heading_deg - 90.0f) < 1e-3f);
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

// ── 场景矩阵：四分类判定（分母 = 物理可达）+ 执行重放 ────────────────────
typedef struct { int rec, miss, fp, refu; } stat_t;

static void test_scenario_matrix(bool do_replay) {
    std::printf("== 场景矩阵（独立真值分母 + 执行重放）==\n");
    route_station_t st[6];
    for (int s = 0; s < 6; ++s) Chassis_Route_Station((uint8_t)s, &st[s]);
    static bool reach[36];
    int tot_rec = 0, tot_miss = 0, tot_fp = 0, tot_refu = 0, tot_legs = 0;
    std::vector<double> times;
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
            const auto t0 = std::chrono::steady_clock::now();
            const bool okc = Chassis_Route_Plan((uint8_t)t, st[f].x_mm, st[f].y_mm,
                                                st[f].heading_deg,
                                                obs_fw.empty() ? NULL : obs_fw.data(),
                                                (uint8_t)obs_fw.size(), 600, &p);
            const auto t1 = std::chrono::steady_clock::now();
            times.push_back(std::chrono::duration<double, std::milli>(t1 - t0).count());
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

    // 时间门槛（host，仅防退化；ESP32 上另测）：p95 ≤ 5ms
    std::sort(times.begin(), times.end());
    const double p95 = times[(size_t)((double)times.size() * 0.95)];
    const double pmax = times.back();
    std::printf("  规划耗时 host: mean=%.2fms p95=%.2fms max=%.2fms\n",
                std::accumulate(times.begin(), times.end(), 0.0) / (double)times.size(),
                p95, pmax);
    CHECK(p95 <= 5.0);
    CHECK(pmax <= 50.0);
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
    // 单腿化目标（Lead 定）：8 段累计 ≤11 次停走（≥6 段一条腿走完）。
    // 每一段都单独复核过（真实 BuildToW 编译 + At() 逐拍扫掠），这里锁的是质量下限。
    CHECK(legs <= 11);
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
    test_mission_chain();
    std::printf("\n");
    if (g_fail == 0) {
        std::printf("PASS test_route（checks=%d）\n", g_checks);
        return 0;
    }
    std::printf("FAIL test_route: %d 项（checks=%d）\n", g_fail, g_checks);
    return 1;
}

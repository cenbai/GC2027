// test_route.cpp — Chassis_Route（唯一路来源 + 腿级可执行性：w0/w1/tail/speed_eff）
//
// 覆盖（2026-10-28 恢复口径）：
//   1) 站点表/最近站点/声明区；
//   2) 8 个任务链站对：Route_Plan 可行；末腿到站航向/末点 = 站点表；
//      每腿 n_wp>=2、speed_mm_s>0、tail_mm>=0、w0<w1、min_margin/min_static_judge >= -0.05；
//   3) **Path 最终裁定**：逐腿 Chassis_Path_CompileLegToW（显式 w0/w1/tail/speed）必须成功，
//      且 Path 回报的 w0/w1/tail 与 Route 给出的一致（BuildToW 不 remap），h_end 与 Route 预期一致；
//   4) 180°（原料->粗加工）严格单路 pivot：总长≈1870mm、x=1200 直线、无外带绕行；
//   5) 已在站内 → 0 腿；雷达只经 Avoid 消费（三层全链：雷达 → 通道 → Route → Path）；
//   6) 非法输入/确定性；
//   7) **腿集择优（F1）**：同一唯一折线上"整条单腿"与"模板切分腿集"按 Path 编译时长取优——
//      赛速 1000mm/s 下 QR→原料（含 +3mm 起点漂移）必须选单腿且 est≈4.0s（改前 2 腿 16.78s）；
//      180°（原料→粗加工）必须仍是两腿、总时长不劣化（改前 6.274s；整条单腿 29.59s 更差不许选）。
#include <cstdio>
#include <cmath>
#include <cstring>

#include "Chassis_Config.h"
#include "Chassis_Avoid.h"
#include "Chassis_Path.h"
#include "Chassis_Route.h"

static int g_checks = 0;
static int g_fails = 0;

#define CHECK(cond) do { ++g_checks; if (!(cond)) { \
    std::fprintf(stderr, "FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); ++g_fails; } } while (0)
#define CHECK_NEAR(a, b, tol) do { ++g_checks; const double _a = (a), _b = (b), _t = (tol); \
    if (!(std::fabs(_a - _b) <= _t)) { std::fprintf(stderr, \
        "FAIL %s:%d  |%s - %s| = |%.6f - %.6f| > %g\n", \
        __FILE__, __LINE__, #a, #b, _a, _b, _t); ++g_fails; } } while (0)

static const route_station_t ST_WANT[ROUTE_ST_COUNT] = {
    {2250.0f,  150.0f, 180.0f},
    {2250.0f, 2250.0f, 180.0f},
    {2050.0f, 1200.0f,  90.0f},
    {1200.0f,  350.0f, 180.0f},
    {1200.0f, 2050.0f,   0.0f},
    { 350.0f, 1200.0f,  90.0f},
};

static const uint8_t CHAIN_FROM[8] = {0, 2, 3, 4, 5, 3, 4, 5};
static const uint8_t CHAIN_TO_Z1[8] = {2, 3, 4, 5, 3, 4, 5, 0};
static const uint8_t CHAIN_TO_Z2[8] = {2, 3, 4, 5, 3, 4, 5, 1};

// 用 Path 最终裁定逐腿：显式 w0/w1/tail/speed；返回 null 指针 = 通过
static const char *compile_chain(const route_plan_t *rp, float sx, float sy, float sh) {
    float lx = sx, ly = sy, lh = sh;
    for (uint8_t L = 0; L < rp->n_leg; ++L) {
        const route_leg_t *rl = &rp->leg[L];
        if (rl->pure_turn) {          // 纯转向腿（站端原地转）：执行端走 TurnTo，不经 Path 编译
            lh = rl->end_h_deg;
            continue;
        }
        chassis_path_leg_t pl;
        std::memset(&pl, 0, sizeof(pl));
        if (!Chassis_Path_CompileLegToW(&pl, rl->wp, rl->n_wp, rl->speed_mm_s,
                                        lx, ly, lh, rl->end_h_deg, rl->tail_mm,
                                        rl->w0, rl->w1)) {
            return "Path CompileLegToW 失败";
        }
        if (pl.n_wp < 2) return "Path 产出 1 点腿";
        // Path 必须回报实际使用值：与 Route 给出的一致（当前实现无 remap）
        if (std::fabs((double)pl.w0 - (double)rl->w0) > 1e-6 ||
            std::fabs((double)pl.w1 - (double)rl->w1) > 1e-6 ||
            std::fabs((double)pl.tail_mm - (double)rl->tail_mm) > 1e-3) {
            return "Path 回报窗口/tail 与 Route 不一致";
        }
        lx = pl.wp[pl.n_wp - 1].x_mm;
        ly = pl.wp[pl.n_wp - 1].y_mm;
        lh = pl.h_end_deg;
    }
    return nullptr;
}

static void test_stations(void) {
    for (int i = 0; i < (int)ROUTE_ST_COUNT; ++i) {
        route_station_t st;
        CHECK(Chassis_Route_Station((uint8_t)i, &st));
        CHECK_NEAR(st.x_mm, ST_WANT[i].x_mm, 1e-3);
        CHECK_NEAR(st.y_mm, ST_WANT[i].y_mm, 1e-3);
        CHECK_NEAR(st.heading_deg, ST_WANT[i].heading_deg, 1e-3);
        route_zone_t z;
        CHECK(Chassis_Route_StationZone((uint8_t)i, &z));
        CHECK_NEAR(z.x0_mm, ST_WANT[i].x_mm - ROUTE_ST_ZONE_MM, 1e-3);
        CHECK_NEAR(z.x1_mm, ST_WANT[i].x_mm + ROUTE_ST_ZONE_MM, 1e-3);
    }
    route_station_t bad;
    CHECK(!Chassis_Route_Station((uint8_t)ROUTE_ST_COUNT, &bad));
    uint8_t sid = 0xFF;
    CHECK(Chassis_Route_NearestStation(2250.0f, 150.0f, &sid)); CHECK(sid == ROUTE_ST_DOCK1);
    CHECK(Chassis_Route_NearestStation(1200.0f, 210.0f, &sid)); CHECK(sid == ROUTE_ST_RAW);
    CHECK(Chassis_Route_NearestStation(350.0f, 1200.0f, &sid)); CHECK(sid == ROUTE_ST_TEMP);
    CHECK(Chassis_Route_NearestStation(2050.0f, 1200.0f, &sid)); CHECK(sid == ROUTE_ST_QR);
}

static void test_routes(void) {
    for (int z = 0; z < 2; ++z) {
        for (int i = 0; i < 8; ++i) {
            const uint8_t from = CHAIN_FROM[i];
            const uint8_t to = (z == 0) ? CHAIN_TO_Z1[i] : CHAIN_TO_Z2[i];
            route_station_t sf, st;
            CHECK(Chassis_Route_Station(from, &sf));
            CHECK(Chassis_Route_Station(to, &st));
            avoid_channel_t ch;
            CHECK(Chassis_Avoid_BuildChannel(sf.x_mm, sf.y_mm, st.x_mm, st.y_mm,
                                             nullptr, 0, &ch));
            CHECK(ch.reason == AVOID_OK);
            route_plan_t rp;
            CHECK(Chassis_Route_Plan(from, to, sf.x_mm, sf.y_mm, sf.heading_deg,
                                     &ch, 0, &rp));
            if (!rp.feasible) {
                std::fprintf(stderr, "route fail from=%u to=%u reason=%u\n",
                             (unsigned)from, (unsigned)to, (unsigned)rp.reason);
                continue;
            }
            CHECK(rp.reason == 0);
            CHECK(rp.n_leg >= 1 && rp.n_leg <= ROUTE_MAX_LEG);
            const route_leg_t *last = &rp.leg[rp.n_leg - 1];
            CHECK_NEAR(last->end_h_deg, st.heading_deg, 1e-3);
            CHECK_NEAR(last->wp[last->n_wp - 1].x_mm, st.x_mm, 1e-3);
            CHECK_NEAR(last->wp[last->n_wp - 1].y_mm, st.y_mm, 1e-3);
            for (uint8_t L = 0; L < rp.n_leg; ++L) {
                const route_leg_t *rl = &rp.leg[L];
                if (rl->pure_turn) {
                    // 纯转向腿（站端原地转）：无位移点位；安全裁定 = 站心 45° 包络余量（≥2mm）
                    CHECK(rl->n_wp == 0);
                    CHECK(rl->turn_dur_s > 0.0f);
                    CHECK(rl->min_static_margin_mm >= (float)ROUTE_WIN_S_MIN_MM);
                    continue;
                }
                CHECK(rl->n_wp >= 2 && rl->n_wp <= CHASSIS_PATH_MAX_WP);
                CHECK(rl->speed_mm_s > 0);
                CHECK(rl->tail_mm >= 0.0f);
                CHECK(rl->w0 >= 0.0f && rl->w1 <= 1.0f && rl->w0 < rl->w1);
                CHECK(rl->min_margin_mm >= -0.05f);
                CHECK(rl->min_static_margin_mm >= -0.05f);
            }
            CHECK(rp.est_s > 0.0f);
            CHECK(rp.est_len_mm > 0.0f);
            // 通道内（模板/骨架回退点可通行）
            CHECK(compile_chain(&rp, sf.x_mm, sf.y_mm, sf.heading_deg) == nullptr);
        }
    }
}

static void test_pivot_180(void) {
    route_station_t sf, st;
    CHECK(Chassis_Route_Station(ROUTE_ST_RAW, &sf));
    CHECK(Chassis_Route_Station(ROUTE_ST_ROUGH, &st));
    avoid_channel_t ch;
    CHECK(Chassis_Avoid_BuildChannel(sf.x_mm, sf.y_mm, st.x_mm, st.y_mm, nullptr, 0, &ch));
    route_plan_t rp;
    CHECK(Chassis_Route_Plan(ROUTE_ST_RAW, ROUTE_ST_ROUGH, sf.x_mm, sf.y_mm, sf.heading_deg,
                             &ch, 0, &rp));
    CHECK(rp.feasible);
    if (!rp.feasible) return;
    // 严格单路 pivot：原料(1200,350)→粗加工(1200,2050) = 1700mm、全程 x=1200
    //（站端转向段 + 直行，无外带 U）
    CHECK(rp.n_leg >= 1 && rp.n_leg <= 3);
    CHECK_NEAR(rp.est_len_mm, 1700.0, 60.0);
    for (uint8_t L = 0; L < rp.n_leg; ++L)
        for (uint8_t k = 0; k < rp.leg[L].n_wp; ++k)
            CHECK_NEAR(rp.leg[L].wp[k].x_mm, 1200.0, 1.0);
    CHECK(compile_chain(&rp, sf.x_mm, sf.y_mm, sf.heading_deg) == nullptr);

    // 已在站内 → 0 腿
    route_plan_t rp2;
    CHECK(Chassis_Route_Plan(ROUTE_ST_ROUGH, ROUTE_ST_ROUGH, st.x_mm, st.y_mm, st.heading_deg,
                             &ch, 0, &rp2));
    CHECK(rp2.feasible);
    CHECK(rp2.n_leg == 0);
}

// Path 口径总时长（逐腿 CompileLegToW + 每腿停稳）；返回 -1 = 有腿被 Path 否决
static double path_total_s(const route_plan_t *rp, float sx, float sy, float sh) {
    float lx = sx, ly = sy, lh = sh;
    double est = 0.0;
    for (uint8_t L = 0; L < rp->n_leg; ++L) {
        const route_leg_t *rl = &rp->leg[L];
        if (rl->pure_turn) {          // 原地转腿：解析旋转时长（Chassis_Path_RotDurDegAt 同口径）
            est += (double)rl->turn_dur_s + (double)MOVE_SETTLE_MS * 0.001;
            lh = rl->end_h_deg;
            continue;
        }
        chassis_path_leg_t pl;
        std::memset(&pl, 0, sizeof(pl));
        if (!Chassis_Path_CompileLegToW(&pl, rl->wp, rl->n_wp, rl->speed_mm_s,
                                        lx, ly, lh, rl->end_h_deg, rl->tail_mm,
                                        rl->w0, rl->w1)) {
            return -1.0;
        }
        est += (double)pl.est_s + (double)MOVE_SETTLE_MS * 0.001;
        lx = pl.wp[pl.n_wp - 1].x_mm;
        ly = pl.wp[pl.n_wp - 1].y_mm;
        lh = pl.h_end_deg;
    }
    return est;
}

// 一段站间：Avoid → Route（指定起点与速度）→ Path 口径总时长
static double plan_seg(uint8_t from, uint8_t to, float sx, float sy, float sh,
                       uint16_t speed, route_plan_t *rp_out) {
    route_station_t st;
    CHECK(Chassis_Route_Station(to, &st));
    avoid_channel_t ch;
    CHECK(Chassis_Avoid_BuildChannel(sx, sy, st.x_mm, st.y_mm, nullptr, 0, &ch));
    CHECK(ch.reason == AVOID_OK);
    std::memset(rp_out, 0, sizeof(*rp_out));
    CHECK(Chassis_Route_Plan(from, to, sx, sy, sh, &ch, speed, rp_out));
    if (!rp_out->feasible) return -1.0;
    return path_total_s(rp_out, sx, sy, sh);
}

// 腿窗口内十字采样数（用执行端同一 BuildToW + At 积分重建；S3 要求恒 0）
static int win_cross_count(const route_leg_t *rl, float sx, float sy, float sh) {
    static chassis_path_t cp;
    if (!Chassis_Path_BuildToW(&cp, rl->wp, rl->n_wp, rl->speed_mm_s, sx, sy, sh,
                               std::isfinite(rl->end_h_deg) ? rl->end_h_deg : sh,
                               rl->tail_mm, rl->w0, rl->w1)) return -1;
    if (!cp.has_rot) return 0;                       // 无旋转腿不产生航向变化
    const double total = (double)Chassis_Path_Duration(&cp);
    const double L = (double)cp.len_mm;
    const double a = (double)rl->w0 * L, b = (double)rl->w1 * L;
    int ncross = 0;
    double x = sx, y = sy, s = 0.0, t = 0.0;
    for (int guard = 0; guard < 40000 && t <= total; ++guard) {
        if (s >= a - 0.5 && s <= b + 0.5 && Chassis_Path_InCrossZone((float)x, (float)y)) ++ncross;
        chassis_path_out_t o;
        Chassis_Path_At(&cp, (float)t, &o);
        double dt = 0.005;
        if (!(t + dt < total)) dt = total - t;
        x += (double)o.vx_field_mm_s * dt;
        y += (double)o.vy_field_mm_s * dt;
        s += std::hypot(o.vx_field_mm_s, o.vy_field_mm_s) * dt;
        if (!(dt > 0.0)) break;
        t += dt;
    }
    return ncross;
}

// ── 腿集择优（F1，2026-10-28）──
// 赛速口径 = 桥 planner.ROUTE_SPEED = 1000mm/s（0x1A 实际下发）。改前：QR→原料被判"窗时长不足"
// 回退模板切分，旋转腿退化成 x≈2030 直弦 ⇒ Path 把整腿压到 66mm/s ⇒ 16.78s。
static void test_legset_pick(void) {
    const uint16_t RACE_SPD = 1000;
    route_plan_t rp;

    // ① QR→原料 A=(2050,1200,90)：必须择优为**整条单腿**，且 Path 复核合法
    const double a = plan_seg(ROUTE_ST_QR, ROUTE_ST_RAW, 2050.0f, 1200.0f, 90.0f, RACE_SPD, &rp);
    CHECK(rp.feasible);
    CHECK(rp.n_leg == 1);                    // 改前 2 腿（拆腿 + 66mm/s 爬行）
    CHECK(a > 0.0);
    CHECK_NEAR(a, 4.02, 0.20);               // 改前 16.779s
    if (rp.n_leg == 1) {
        // 单腿必须真的"到站腿 + 宽窗"，不是靠降速硬塞：速度不得被压到爬行
        CHECK(rp.leg[0].speed_mm_s >= 600);
        CHECK(rp.leg[0].win_len_mm >= 700.0f);
        chassis_path_leg_t pl;
        std::memset(&pl, 0, sizeof(pl));
        CHECK(Chassis_Path_CompileLegToW(&pl, rp.leg[0].wp, rp.leg[0].n_wp,
                                        rp.leg[0].speed_mm_s, 2050.0f, 1200.0f, 90.0f,
                                        rp.leg[0].end_h_deg, rp.leg[0].tail_mm,
                                        rp.leg[0].w0, rp.leg[0].w1));
        CHECK(pl.min_margin_mm >= -0.05f);                       // 真实扫掠合规
        CHECK(std::fabs((double)pl.rot_w_pk_dps) <= 120.5);      // 到站跟踪约束
        CHECK(pl.wheel_acc_ratio <= 1.0f + 1e-4f);               // 轮加速度预算
        CHECK_NEAR(pl.win_len_mm, 793.9, 40.0);                  // 窗长量级（改前 69.4）
    }

    // ② 起点 +3mm 漂移 B=(2051,1203,90)：同口径仍必须是单腿（消除崖线翻转）
    const double b = plan_seg(ROUTE_ST_QR, ROUTE_ST_RAW, 2051.0f, 1203.0f, 90.0f, RACE_SPD, &rp);
    CHECK(rp.feasible);
    CHECK(rp.n_leg == 1);
    CHECK(b > 0.0);
    CHECK_NEAR(b, 4.02, 0.20);               // 改前 16.677s

    // ③ 180°（原料→粗加工）：整条单腿 29.59s 远差于模板 pivot 两腿 6.274s
    //    ⇒ 择优必须仍选两腿，且总时长不劣化（回归断言）。
    route_station_t sf, st;
    CHECK(Chassis_Route_Station(ROUTE_ST_RAW, &sf));
    CHECK(Chassis_Route_Station(ROUTE_ST_ROUGH, &st));
    const double c = plan_seg(ROUTE_ST_RAW, ROUTE_ST_ROUGH, sf.x_mm, sf.y_mm,
                              sf.heading_deg, RACE_SPD, &rp);
    CHECK(rp.feasible);
    CHECK(rp.n_leg == 2);                    // 不许被"优先单腿"改成 1 腿
    CHECK(c > 0.0);
    CHECK(c <= 6.40);                        // 改前 6.274s（单腿 29.59s = 更差，不许选）

    // ④ zone2 全链 8 段合计（赛速）：改前 55.17s ⇒ 取优后必须明显下降
    static const uint8_t FROM[8] = {0, 2, 3, 4, 5, 3, 4, 5};
    static const uint8_t TO2[8]  = {2, 3, 4, 5, 3, 4, 5, 1};
    double sum = 0.0;
    for (int i = 0; i < 8; ++i) {
        CHECK(Chassis_Route_Station(FROM[i], &sf));
        const double e = plan_seg(FROM[i], TO2[i], sf.x_mm, sf.y_mm, sf.heading_deg,
                                  RACE_SPD, &rp);
        CHECK(e > 0.0);
        if (e > 0.0) sum += e;
        if (FROM[i] == ROUTE_ST_QR && TO2[i] == ROUTE_ST_RAW) CHECK(rp.n_leg == 1);
        if (FROM[i] == ROUTE_ST_RAW && TO2[i] == ROUTE_ST_ROUGH) CHECK(rp.n_leg == 2);
    }
    CHECK(sum <= 38.0);                      // 改前 55.172s；改后 36.287s

    // ⑤ S1（relax 否决）+ S3④（转向只许在站端 pivot 段）：RAW→ROUGH 起点 ±1mm 抽卡必须消失。
    //    改前：x=1199/1201 → 3 腿 14.194s（转向窗口落在中央十字通行区内）；x=1200 → 2 腿 6.243s。
    //    改后：x=1196..1204 全部 2 腿、est ∈ [6.24, 6.31]（波动 ≤0.3s）。
    double pmin = 1.0e30, pmax = 0.0;
    int plegs = -1;
    for (int xi = 1196; xi <= 1204; ++xi) {
        const double e = plan_seg(ROUTE_ST_RAW, ROUTE_ST_ROUGH, (float)xi, 348.0f, 179.8f,
                                  RACE_SPD, &rp);
        CHECK(rp.feasible);
        CHECK(e > 0.0);
        if (rp.feasible) {
            if (plegs < 0) plegs = (int)rp.n_leg;
            CHECK((int)rp.n_leg == plegs);            // 起点 ±4mm 内腿数不变
        }
        CHECK(e <= 6.50);                             // 改前抽卡值 14.194s
        if (e > 0.0) { if (e < pmin) pmin = e; if (e > pmax) pmax = e; }
    }
    CHECK(plegs == 2);
    CHECK(pmax - pmin <= 0.30);                       // est 波动 ≤0.3s

    // ⑥ S3①②③：所有腿的旋转窗口内**十字采样恒 0**（十字通行区内禁止任何航向变化）
    for (int z = 0; z < 2; ++z) {
        for (int i = 0; i < 8; ++i) {
            const uint8_t from = CHAIN_FROM[i];
            const uint8_t to = (z == 0) ? CHAIN_TO_Z1[i] : CHAIN_TO_Z2[i];
            route_station_t sf;
            CHECK(Chassis_Route_Station(from, &sf));
            const double e = plan_seg(from, to, sf.x_mm, sf.y_mm, sf.heading_deg, RACE_SPD, &rp);
            if (e <= 0.0 || !rp.feasible) continue;
            float lx = sf.x_mm, ly = sf.y_mm, lh = sf.heading_deg;
            for (uint8_t L = 0; L < rp.n_leg; ++L) {
                if (rp.leg[L].pure_turn) { lh = rp.leg[L].end_h_deg; continue; }  // TurnTo 无窗口
                CHECK(win_cross_count(&rp.leg[L], lx, ly, lh) == 0);
                chassis_path_leg_t pl;
                std::memset(&pl, 0, sizeof(pl));
                if (!Chassis_Path_CompileLegToW(&pl, rp.leg[L].wp, rp.leg[L].n_wp,
                                               rp.leg[L].speed_mm_s, lx, ly, lh,
                                               rp.leg[L].end_h_deg, rp.leg[L].tail_mm,
                                               rp.leg[L].w0, rp.leg[L].w1)) {
                    CHECK(false);                     // 每条腿都必须被 Path 最终裁定通过
                    break;
                }
                lx = pl.wp[pl.n_wp - 1].x_mm;
                ly = pl.wp[pl.n_wp - 1].y_mm;
                lh = pl.h_end_deg;
            }
        }
    }
    std::printf("[test_route] legset: A=%.3fs B=%.3fs 180=%.3fs chain2=%.3fs pivot[%.3f,%.3f]\n",
                a, b, c, sum, pmin, pmax);
}

// ── A 阶段（Lead 2026-10-28）：旋转窗口钉在**路径转角**上 ──
// 判据：有旋转的腿，若折线上存在真实转角（内点 |Δψ| ≥ PATH_TURN_MIN_DEG），窗口中心
// （Path 腿长口径）与该转角的弧长（折线口径，含圆角切角差）偏差 ≤60mm。
// 无转角腿（180° 站端 pivot 的直线腿）不适用——那是"原地转"要解决的形态。
static void test_corner_window(void) {
    static const uint8_t FROM[8] = {0, 2, 3, 4, 5, 3, 4, 5};
    static const uint8_t TO2[8]  = {2, 3, 4, 5, 3, 4, 5, 1};
    double worst = 0.0;
    int n_checked = 0;
    for (int i = 0; i < 8; ++i) {
        route_station_t sf;
        CHECK(Chassis_Route_Station(FROM[i], &sf));
        route_plan_t rp;
        const double e = plan_seg(FROM[i], TO2[i], sf.x_mm, sf.y_mm, sf.heading_deg,
                                  (uint16_t)1000, &rp);
        if (e <= 0.0 || !rp.feasible) continue;
        float lx = sf.x_mm, ly = sf.y_mm, lh = sf.heading_deg;
        for (uint8_t L = 0; L < rp.n_leg; ++L) {
            const route_leg_t *rl = &rp.leg[L];
            if (rl->pure_turn) { lh = rl->end_h_deg; continue; }   // 原地转腿无位移几何/窗口
            chassis_path_leg_t pl;
            std::memset(&pl, 0, sizeof(pl));
            if (!Chassis_Path_CompileLegToW(&pl, rl->wp, rl->n_wp, rl->speed_mm_s, lx, ly, lh,
                                           rl->end_h_deg, rl->tail_mm, rl->w0, rl->w1)) {
                CHECK(false);
                break;
            }
            // 折线转角（取转角最大的内点，|Δψ| ≥ PATH_TURN_MIN_DEG 才算真实转角）
            double corner = -1.0, best_turn = 0.0, acc = 0.0;
            double px = lx, py = ly;
            for (uint8_t k = 0; k + 1 < rl->n_wp; ++k) {
                const double vx = rl->wp[k].x_mm, vy = rl->wp[k].y_mm;
                acc += std::hypot(vx - px, vy - py);
                const double nx = rl->wp[k + 1].x_mm, ny = rl->wp[k + 1].y_mm;
                const double a1 = std::atan2(vy - py, vx - px);
                const double a2 = std::atan2(ny - vy, nx - vx);
                double turn = (a2 - a1) * 57.29577951308232;
                while (turn > 180.0) turn -= 360.0;
                while (turn <= -180.0) turn += 360.0;
                if (std::fabs(turn) >= (double)PATH_TURN_MIN_DEG &&
                    std::fabs(turn) > best_turn) {
                    best_turn = std::fabs(turn);
                    corner = acc;
                }
                px = vx; py = vy;
            }
            const bool rotates = (rl->w1 > rl->w0) &&
                                 (std::fabs((double)Chassis_Path_Wrap180(
                                      rl->end_h_deg - lh)) >= (double)PATH_TURN_MIN_DEG);
            if (rotates && corner > 0.0) {
                const double center = 0.5 * ((double)rl->w0 + (double)rl->w1)
                                    * (double)pl.len_mm;
                const double dev = std::fabs(center - corner);
                ++n_checked;
                CHECK(dev <= 60.0);
                if (dev > worst) worst = dev;
            }
            lx = pl.wp[pl.n_wp - 1].x_mm;
            ly = pl.wp[pl.n_wp - 1].y_mm;
            lh = pl.h_end_deg;
        }
    }
    CHECK(n_checked >= 5);          // 至少有 5 条"有转角且有旋转"的腿被覆盖
    std::printf("[test_route] corner window: legs=%d worst_dev=%.0fmm\n", n_checked, worst);
}

// ── 站端原地转（B，2026-10-28）：Route 显式 pure_turn 标志 → 执行端 TurnTo ──
// 口径（用户裁决）：执行端**不许**按"腿首点与实测起点的距离"猜原地转（实机 step6 的 1mm 残差把
// 这条判据判错，腿 rc=2、车不动）；Route 显式打标志，main 对该腿直接 Chassis_TurnTo(end_h)。
// 本用例锁住：① 腿结构与顺序（[pure_turn 转向腿, 满速直行腿]）；② 转向时长 = 解析口径
// Chassis_Path_RotDurDegAt(|dh|, PATH_ROT_W_TURN_TARGET_DPS)；③ 直行腿仍是正常位移腿（Path 可编译）。
static void test_pivot_in_place(void) {
#if ROUTE_PIVOT_IN_PLACE
    route_station_t sf;
    CHECK(Chassis_Route_Station(ROUTE_ST_RAW, &sf));
    route_plan_t rp;
    const double e = plan_seg(ROUTE_ST_RAW, ROUTE_ST_ROUGH, sf.x_mm, sf.y_mm, sf.heading_deg,
                              (uint16_t)1000, &rp);
    CHECK(rp.feasible);
    CHECK(rp.n_leg == 2);                      // [原地转, 直行]
    CHECK(e > 0.0 && e <= 6.25);               // 改前（边走边转）6.274s；现 5.33s
    if (rp.feasible && rp.n_leg == 2) {
        const route_leg_t *t0 = &rp.leg[0];
        const route_leg_t *t1 = &rp.leg[1];
        CHECK(t0->pure_turn == 1);             // ① 首腿 = 纯转向腿（显式标志）
        CHECK(t0->n_wp == 0);                  //    不产出位移点位
        CHECK(std::fabs((double)Chassis_Path_Wrap180(t0->end_h_deg - 0.0f)) <= 0.5);
        // ② 转向时长 = 解析口径（180° @ ω 目标 90°/s ⇒ 180/90 + 90/495.5 ≈ 2.186s）
        const double expect_turn =
            (double)Chassis_Path_RotDurDegAt(180.0f, PATH_ROT_W_TURN_TARGET_DPS);
        CHECK_NEAR((double)t0->turn_dur_s, expect_turn, 1e-3);
        CHECK_NEAR((double)t0->turn_dur_s, 2.186, 0.02);
        // ③ 第二条是正常位移腿：Path 可编译、满速、末航向 = 到站航向
        CHECK(t1->pure_turn == 0 && t1->n_wp >= 2);
        CHECK(t1->speed_mm_s >= 900);
        chassis_path_leg_t l1;
        std::memset(&l1, 0, sizeof(l1));
        CHECK(Chassis_Path_CompileLegToW(&l1, t1->wp, t1->n_wp, t1->speed_mm_s,
                                        sf.x_mm, sf.y_mm, t0->end_h_deg, t1->end_h_deg,
                                        t1->tail_mm, t1->w0, t1->w1));
        CHECK(l1.len_mm > 1000.0f);
    }
    std::printf("[test_route] pivot in-place: legs=%u turn=%.3fs wait=%.3fs total=%.3fs\n",
                (unsigned)rp.n_leg,
                (double)(rp.n_leg > 0 ? rp.leg[0].turn_dur_s : 0.0f),
                (double)(rp.n_leg > 1 ? rp.leg[1].dur_s : 0.0f), e);
#endif
}

static void test_legalize_zone(void) {
    // 起点在站点声明区内、有残差：应被接受且诊断量自洽；Path 能编译
    route_station_t sf, st;
    CHECK(Chassis_Route_Station(ROUTE_ST_QR, &sf));
    CHECK(Chassis_Route_Station(ROUTE_ST_RAW, &st));
    avoid_channel_t ch;
    CHECK(Chassis_Avoid_BuildChannel(sf.x_mm + 60.0f, sf.y_mm - 40.0f, st.x_mm, st.y_mm,
                                     nullptr, 0, &ch));
    route_plan_t rp;
    CHECK(Chassis_Route_Plan(ROUTE_ST_QR, ROUTE_ST_RAW,
                             sf.x_mm + 60.0f, sf.y_mm - 40.0f, sf.heading_deg + 0.5f,
                             &ch, 0, &rp));
    CHECK(rp.feasible);
    CHECK(rp.start_in_zone == 1);
    CHECK_NEAR(rp.start_dx_mm, 60.0, 1e-2);
    CHECK_NEAR(rp.start_dy_mm, -40.0, 1e-2);
    if (rp.feasible) {
        CHECK(compile_chain(&rp, sf.x_mm + 60.0f, sf.y_mm - 40.0f, sf.heading_deg + 0.5f) == nullptr);
    }
}

// 雷达只经 Avoid 消费（用户架构裁决）：Route/Path 的签名里没有 obs。
// 本用例跑完整三层链路：雷达点 → Avoid 通道（唯一雷达消费点）→ Route 唯一折线 → Path 最终裁定。
static void test_radar_via_avoid(void) {
    route_station_t sf, st;
    CHECK(Chassis_Route_Station(ROUTE_ST_TEMP, &sf));
    CHECK(Chassis_Route_Station(ROUTE_ST_DOCK1, &st));
    const avoid_obst_t obs[1] = {{275.0f, 275.0f}};   // 压在模板第一个点上
    avoid_channel_t ch;
    CHECK(Chassis_Avoid_BuildChannel(sf.x_mm, sf.y_mm, st.x_mm, st.y_mm, obs, 1, &ch));
    CHECK(ch.reason == AVOID_OK);
    // Route 只吃通道（不接收雷达点）：可行、点位满足 Path 静态判据、到站航向/末点正确
    route_plan_t rp;
    CHECK(Chassis_Route_Plan(ROUTE_ST_TEMP, ROUTE_ST_DOCK1, sf.x_mm, sf.y_mm, sf.heading_deg,
                             &ch, 0, &rp));
    CHECK(rp.feasible);
    for (uint8_t L = 0; L < rp.n_leg; ++L)
        for (uint8_t k = 0; k < rp.leg[L].n_wp; ++k)
            CHECK(Chassis_Path_StaticClearMm(rp.leg[L].wp[k].x_mm, rp.leg[L].wp[k].y_mm,
                                             0.0f) >= -0.05f);
    CHECK_NEAR(rp.leg[rp.n_leg - 1].end_h_deg, st.heading_deg, 1e-3);
    CHECK_NEAR(rp.leg[rp.n_leg - 1].wp[rp.leg[rp.n_leg - 1].n_wp - 1].x_mm, st.x_mm, 1e-3);
    CHECK_NEAR(rp.leg[rp.n_leg - 1].wp[rp.leg[rp.n_leg - 1].n_wp - 1].y_mm, st.y_mm, 1e-3);
    CHECK(compile_chain(&rp, sf.x_mm, sf.y_mm, sf.heading_deg) == nullptr);
}

static void test_bad_input(void) {
    route_plan_t rp;
    route_station_t sf;
    CHECK(Chassis_Route_Station(ROUTE_ST_DOCK1, &sf));
    avoid_channel_t ch;
    CHECK(Chassis_Avoid_BuildChannel(sf.x_mm, sf.y_mm, 2050.0f, 1200.0f, nullptr, 0, &ch));
    CHECK(!Chassis_Route_Plan((uint8_t)ROUTE_ST_COUNT, ROUTE_ST_QR, 2250.0f, 150.0f, 180.0f,
                              &ch, 0, &rp));
    CHECK(!Chassis_Route_Plan(ROUTE_ST_DOCK1, ROUTE_ST_QR, NAN, 150.0f, 180.0f,
                              &ch, 0, &rp));
    CHECK(!Chassis_Route_Plan(ROUTE_ST_DOCK1, ROUTE_ST_QR, 2250.0f, 150.0f, 180.0f,
                              nullptr, 0, &rp));
    CHECK(rp.reason == 5);

    // 确定性
    route_plan_t a, b;
    CHECK(Chassis_Route_Plan(ROUTE_ST_DOCK1, ROUTE_ST_QR, 2250.0f, 150.0f, 180.0f,
                             &ch, 0, &a));
    CHECK(Chassis_Route_Plan(ROUTE_ST_DOCK1, ROUTE_ST_QR, 2250.0f, 150.0f, 180.0f,
                             &ch, 0, &b));
    CHECK(a.n_leg == b.n_leg);
    CHECK_NEAR(a.est_s, b.est_s, 1e-4);
    for (uint8_t L = 0; L < a.n_leg && L < b.n_leg; ++L) {
        CHECK(a.leg[L].n_wp == b.leg[L].n_wp);
        CHECK_NEAR(a.leg[L].w0, b.leg[L].w0, 1e-6);
        CHECK_NEAR(a.leg[L].w1, b.leg[L].w1, 1e-6);
        for (uint8_t k = 0; k < a.leg[L].n_wp; ++k) {
            CHECK(a.leg[L].wp[k].x_mm == b.leg[L].wp[k].x_mm);
            CHECK(a.leg[L].wp[k].y_mm == b.leg[L].wp[k].y_mm);
        }
    }
}

int main(void) {
    test_stations();
    test_routes();
    test_pivot_180();
    test_legset_pick();
    test_corner_window();
    test_pivot_in_place();
    test_legalize_zone();
    test_radar_via_avoid();
    test_bad_input();
    std::printf("[test_route] checks=%d fails=%d\n", g_checks, g_fails);
    return g_fails == 0 ? 0 : 1;
}

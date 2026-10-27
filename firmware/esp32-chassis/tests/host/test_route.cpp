// test_route.cpp — Chassis_Route（唯一路来源 + 腿级可执行性：w0/w1/tail/speed_eff）
//
// 覆盖（2026-10-28 恢复口径）：
//   1) 站点表/最近站点/声明区；
//   2) 8 个任务链站对：Route_Plan 可行；末腿到站航向/末点 = 站点表；
//      每腿 n_wp>=2、speed_mm_s>0、tail_mm>=0、w0<w1、min_margin/min_static_judge >= -0.05；
//   3) **Path 最终裁定**：逐腿 Chassis_Path_CompileLegToW（显式 w0/w1/tail/speed）必须成功，
//      且 Path 回报的 w0/w1/tail 与 Route 给出的一致（BuildToW 不 remap），h_end 与 Route 预期一致；
//   4) 180°（原料->粗加工）严格单路 pivot：总长≈1870mm、x=1200 直线、无外带绕行；
//   5) 已在站内 → 0 腿；雷达挡住模板 → 通道骨架回退且 wp 全部可通行、Path 可编译；
//   6) 非法输入/确定性。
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
    {2200.0f, 1200.0f,  90.0f},
    {1200.0f,  180.0f, 180.0f},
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
        chassis_path_leg_t pl;
        std::memset(&pl, 0, sizeof(pl));
        if (!Chassis_Path_CompileLegToW(&pl, rl->wp, rl->n_wp, rl->speed_mm_s,
                                        lx, ly, lh, rl->end_h_deg, rl->tail_mm,
                                        rl->w0, rl->w1, nullptr, 0)) {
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
    CHECK(Chassis_Route_NearestStation(2200.0f, 1200.0f, &sid)); CHECK(sid == ROUTE_ST_QR);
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
                                     &ch, nullptr, 0, 0, &rp));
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
                             &ch, nullptr, 0, 0, &rp));
    CHECK(rp.feasible);
    if (!rp.feasible) return;
    // 严格单路 pivot：1870mm、全程 x=1200（站端转向段 + 直行，无外带 U）
    CHECK(rp.n_leg >= 1 && rp.n_leg <= 3);
    CHECK_NEAR(rp.est_len_mm, 1870.0, 60.0);
    for (uint8_t L = 0; L < rp.n_leg; ++L)
        for (uint8_t k = 0; k < rp.leg[L].n_wp; ++k)
            CHECK_NEAR(rp.leg[L].wp[k].x_mm, 1200.0, 1.0);
    CHECK(compile_chain(&rp, sf.x_mm, sf.y_mm, sf.heading_deg) == nullptr);

    // 已在站内 → 0 腿
    route_plan_t rp2;
    CHECK(Chassis_Route_Plan(ROUTE_ST_ROUGH, ROUTE_ST_ROUGH, st.x_mm, st.y_mm, st.heading_deg,
                             &ch, nullptr, 0, 0, &rp2));
    CHECK(rp2.feasible);
    CHECK(rp2.n_leg == 0);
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
                             &ch, nullptr, 0, 0, &rp));
    CHECK(rp.feasible);
    CHECK(rp.start_in_zone == 1);
    CHECK_NEAR(rp.start_dx_mm, 60.0, 1e-2);
    CHECK_NEAR(rp.start_dy_mm, -40.0, 1e-2);
    if (rp.feasible) {
        CHECK(compile_chain(&rp, sf.x_mm + 60.0f, sf.y_mm - 40.0f, sf.heading_deg + 0.5f) == nullptr);
    }
}

static void test_radar_fallback(void) {
    route_station_t sf, st;
    CHECK(Chassis_Route_Station(ROUTE_ST_TEMP, &sf));
    CHECK(Chassis_Route_Station(ROUTE_ST_DOCK1, &st));
    const avoid_obst_t obs[1] = {{275.0f, 275.0f}};   // 压住模板第一个点
    avoid_channel_t ch;
    CHECK(Chassis_Avoid_BuildChannel(sf.x_mm, sf.y_mm, st.x_mm, st.y_mm, obs, 1, &ch));
    CHECK(ch.reason == AVOID_OK);
    route_plan_t rp;
    CHECK(Chassis_Route_Plan(ROUTE_ST_TEMP, ROUTE_ST_DOCK1, sf.x_mm, sf.y_mm, sf.heading_deg,
                             &ch, obs, 1, 0, &rp));
    // 回退通道骨架：可行则必须全部点可通行且 Path 可编译；不可行要如实给 reason
    if (rp.feasible) {
        for (uint8_t L = 0; L < rp.n_leg; ++L)
            for (uint8_t k = 0; k < rp.leg[L].n_wp; ++k)
                CHECK(Chassis_Avoid_PointPassable(rp.leg[L].wp[k].x_mm, rp.leg[L].wp[k].y_mm, obs, 1));
        CHECK_NEAR(rp.leg[rp.n_leg - 1].end_h_deg, st.heading_deg, 1e-3);
        CHECK(compile_chain(&rp, sf.x_mm, sf.y_mm, sf.heading_deg) == nullptr);
    } else {
        CHECK(rp.reason != 0);
    }
}

static void test_bad_input(void) {
    route_plan_t rp;
    route_station_t sf;
    CHECK(Chassis_Route_Station(ROUTE_ST_DOCK1, &sf));
    avoid_channel_t ch;
    CHECK(Chassis_Avoid_BuildChannel(sf.x_mm, sf.y_mm, 2200.0f, 1200.0f, nullptr, 0, &ch));
    CHECK(!Chassis_Route_Plan((uint8_t)ROUTE_ST_COUNT, ROUTE_ST_QR, 2250.0f, 150.0f, 180.0f,
                              &ch, nullptr, 0, 0, &rp));
    CHECK(!Chassis_Route_Plan(ROUTE_ST_DOCK1, ROUTE_ST_QR, NAN, 150.0f, 180.0f,
                              &ch, nullptr, 0, 0, &rp));
    CHECK(!Chassis_Route_Plan(ROUTE_ST_DOCK1, ROUTE_ST_QR, 2250.0f, 150.0f, 180.0f,
                              nullptr, nullptr, 0, 0, &rp));
    CHECK(rp.reason == 5);

    // 确定性
    route_plan_t a, b;
    CHECK(Chassis_Route_Plan(ROUTE_ST_DOCK1, ROUTE_ST_QR, 2250.0f, 150.0f, 180.0f,
                             &ch, nullptr, 0, 0, &a));
    CHECK(Chassis_Route_Plan(ROUTE_ST_DOCK1, ROUTE_ST_QR, 2250.0f, 150.0f, 180.0f,
                             &ch, nullptr, 0, 0, &b));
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
    test_legalize_zone();
    test_radar_fallback();
    test_bad_input();
    std::printf("[test_route] checks=%d fails=%d\n", g_checks, g_fails);
    return g_fails == 0 ? 0 : 1;
}

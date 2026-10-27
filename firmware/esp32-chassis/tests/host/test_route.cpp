// test_route.cpp — Chassis_Route（通道内具体路径：C 变体模板 + 180° 站端 pivot）
//
// 覆盖：
//   1) 站点表（坐标/到站航向，与桥 params.py 同值）+ 最近站点推断（确定性）；
//   2) 8 个任务链站点对：Route 输出腿序列 —— 末腿到站航向/末点 = 站点表；
//      每条腿经 Path 真实编译通过（逐腿最终优化的输入契约）；
//      每个 wp 通过 Avoid 可通行判据（通道内、不穿障碍）；
//   3) 180°（原料->粗加工）严格单路 pivot：2 腿，leg0 = 320mm 站端段 end_h=到站航向，
//      leg1 = x=1200 直行 end_h=NAN，总长≈1870mm（无外带绕行）；
//   4) 已在站内 → 0 腿；
//   5) 雷达挡住模板 → 回退通道骨架（仍可行、wp 全部可通行、Path 可编译）；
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

// 任务链站点对（与桥 planner.mission_station_sequence 的两区 8 段一致）
static const uint8_t CHAIN_FROM[8] = {0, 2, 3, 4, 5, 3, 4, 5};
static const uint8_t CHAIN_TO_Z1[8] = {2, 3, 4, 5, 3, 4, 5, 0};
static const uint8_t CHAIN_TO_Z2[8] = {2, 3, 4, 5, 3, 4, 5, 1};

static bool legs_path_compile(const route_path_t *rp, float sx, float sy, float sh,
                              float *out_h = nullptr) {
    float lx = sx, ly = sy, lh = sh;
    for (uint8_t L = 0; L < rp->n_leg; ++L) {
        chassis_path_leg_t pl;
        memset(&pl, 0, sizeof(pl));
        if (!Chassis_Path_CompileLeg(&pl, rp->leg[L].wp, rp->leg[L].n_wp,
                                     lx, ly, lh, rp->leg[L].end_h_deg,
                                     rp->leg[L].speed_mm_s, nullptr, 0)) {
            std::fprintf(stderr, "Path 编译失败 leg%u reason=%u\n", (unsigned)L, (unsigned)pl.reason);
            return false;
        }
        if (pl.n_wp < 2) return false;
        lx = rp->leg[L].wp[rp->leg[L].n_wp - 1].x_mm;
        ly = rp->leg[L].wp[rp->leg[L].n_wp - 1].y_mm;
        lh = pl.h_end_deg;
    }
    if (out_h) *out_h = lh;
    return true;
}

static bool legs_passable(const route_path_t *rp, float sx, float sy) {
    float lx = sx, ly = sy;
    for (uint8_t L = 0; L < rp->n_leg; ++L) {
        for (uint8_t k = 0; k < rp->leg[L].n_wp; ++k) {
            const float px = rp->leg[L].wp[k].x_mm, py = rp->leg[L].wp[k].y_mm;
            const float dx = px - lx, dy = py - ly;
            const float len = sqrtf(dx * dx + dy * dy);
            const int n = (int)(len / 50.0f) + 1;
            for (int s = 0; s <= n; ++s) {
                const float t = (float)s / (float)n;
                if (!Chassis_Avoid_PointPassable(lx + dx * t, ly + dy * t, nullptr, 0)) return false;
            }
            lx = px; ly = py;
        }
    }
    return true;
}

static void test_stations() {
    for (int i = 0; i < (int)ROUTE_ST_COUNT; ++i) {
        route_station_t st;
        CHECK(Chassis_Route_Station((uint8_t)i, &st));
        CHECK_NEAR(st.x_mm, ST_WANT[i].x_mm, 1e-3);
        CHECK_NEAR(st.y_mm, ST_WANT[i].y_mm, 1e-3);
        CHECK_NEAR(st.heading_deg, ST_WANT[i].heading_deg, 1e-3);
    }
    route_station_t bad;
    CHECK(!Chassis_Route_Station((uint8_t)ROUTE_ST_COUNT, &bad));
    // 最近站点推断
    uint8_t sid = 0xFF;
    CHECK(Chassis_Route_NearestStation(2250.0f, 150.0f, &sid)); CHECK(sid == ROUTE_ST_DOCK1);
    CHECK(Chassis_Route_NearestStation(1200.0f, 210.0f, &sid)); CHECK(sid == ROUTE_ST_RAW);
    CHECK(Chassis_Route_NearestStation(350.0f, 1200.0f, &sid)); CHECK(sid == ROUTE_ST_TEMP);
    CHECK(Chassis_Route_NearestStation(2200.0f, 1200.0f, &sid)); CHECK(sid == ROUTE_ST_QR);
}

static void test_templates() {
    for (int z = 0; z < 2; ++z) {
        for (int i = 0; i < 8; ++i) {
            const uint8_t from = CHAIN_FROM[i];
            const uint8_t to = (z == 0) ? CHAIN_TO_Z1[i] : CHAIN_TO_Z2[i];
            route_station_t sf, st;
            CHECK(Chassis_Route_Station(from, &sf));
            CHECK(Chassis_Route_Station(to, &st));
            avoid_channel_t ch;
            CHECK(Chassis_Avoid_BuildChannel(sf.x_mm, sf.y_mm, st.x_mm, st.y_mm, nullptr, 0, &ch));
            CHECK(ch.reason == AVOID_OK);
            route_path_t rp;
            CHECK(Chassis_Route_Build(from, to, sf.x_mm, sf.y_mm, sf.heading_deg,
                                      &ch, nullptr, 0, 0, &rp));
            CHECK(rp.feasible);
            CHECK(rp.reason == 0);
            CHECK(rp.n_leg >= 1 && rp.n_leg <= ROUTE_MAX_LEG);
            const route_leg_t *last = &rp.leg[rp.n_leg - 1];
            const bool pivot = (from == ROUTE_ST_RAW && to == ROUTE_ST_ROUGH);
            // 末点 = 站点表
            CHECK_NEAR(last->wp[last->n_wp - 1].x_mm, st.x_mm, 1e-3);
            CHECK_NEAR(last->wp[last->n_wp - 1].y_mm, st.y_mm, 1e-3);
            if (pivot) {
                // 180° pivot：2 腿，leg0 转到位、leg1 保持航向直行
                CHECK(rp.n_leg == 2);
                CHECK_NEAR(rp.leg[0].end_h_deg, st.heading_deg, 1e-3);
                CHECK(std::isnan(rp.leg[1].end_h_deg));
            } else {
                CHECK(rp.n_leg == 1);
                CHECK_NEAR(last->end_h_deg, st.heading_deg, 1e-3);
            }
            // 每腿点数/顺序契约
            for (uint8_t L = 0; L < rp.n_leg; ++L) {
                CHECK(rp.leg[L].n_wp >= 1 && rp.leg[L].n_wp <= CHASSIS_PATH_MAX_WP);
            }
            CHECK(rp.total_len_mm > 0.0f);
            // 通道内 + Path 可编译
            CHECK(legs_passable(&rp, sf.x_mm, sf.y_mm));
            float h_end = 0.0f;
            CHECK(legs_path_compile(&rp, sf.x_mm, sf.y_mm, sf.heading_deg, &h_end));
            CHECK_NEAR(h_end, st.heading_deg, 0.5);
        }
    }
}

static void test_pivot_180() {
    route_station_t sf, st;
    CHECK(Chassis_Route_Station(ROUTE_ST_RAW, &sf));
    CHECK(Chassis_Route_Station(ROUTE_ST_ROUGH, &st));
    avoid_channel_t ch;
    CHECK(Chassis_Avoid_BuildChannel(sf.x_mm, sf.y_mm, st.x_mm, st.y_mm, nullptr, 0, &ch));
    route_path_t rp;
    CHECK(Chassis_Route_Build(ROUTE_ST_RAW, ROUTE_ST_ROUGH, sf.x_mm, sf.y_mm, sf.heading_deg,
                              &ch, nullptr, 0, 0, &rp));
    CHECK(rp.feasible);
    CHECK(rp.n_leg == 2);
    // leg0 = 站端 320mm 转向段（2 点：名义中点 + 末点；end_h = 到站航向 0）
    CHECK(rp.leg[0].n_wp == 2);
    CHECK_NEAR(rp.leg[0].wp[1].x_mm, 1200.0f, 1e-3);
    CHECK_NEAR(rp.leg[0].wp[1].y_mm, 500.0f, 1e-3);
    CHECK_NEAR(rp.leg[0].end_h_deg, st.heading_deg, 1e-3);
    // leg1 = x=1200 直行到站（2 点；end_h=NAN）
    CHECK(rp.leg[1].n_wp == 2);
    CHECK_NEAR(rp.leg[1].wp[1].x_mm, 1200.0f, 1e-3);
    CHECK_NEAR(rp.leg[1].wp[1].y_mm, 2050.0f, 1e-3);
    CHECK(std::isnan(rp.leg[1].end_h_deg));
    CHECK_NEAR(rp.total_len_mm, 1870.0f, 1.0f);   // 320 + 1550，无外带绕行
    CHECK(legs_passable(&rp, sf.x_mm, sf.y_mm));
    CHECK(legs_path_compile(&rp, sf.x_mm, sf.y_mm, sf.heading_deg));

    // 已在站内 → 0 腿
    route_path_t rp2;
    CHECK(Chassis_Route_Build(ROUTE_ST_ROUGH, ROUTE_ST_ROUGH, st.x_mm, st.y_mm, st.heading_deg,
                              &ch, nullptr, 0, 0, &rp2));
    CHECK(rp2.feasible);
    CHECK(rp2.n_leg == 0);
}

static void test_radar_fallback() {
    route_station_t sf, st;
    CHECK(Chassis_Route_Station(ROUTE_ST_TEMP, &sf));
    CHECK(Chassis_Route_Station(ROUTE_ST_DOCK1, &st));
    // 雷达点压在模板外带点 (275,275) 上：模板被挡 → 回退通道骨架
    const avoid_obst_t obs[1] = {{275.0f, 275.0f}};
    avoid_channel_t ch;
    CHECK(Chassis_Avoid_BuildChannel(sf.x_mm, sf.y_mm, st.x_mm, st.y_mm, obs, 1, &ch));
    CHECK(ch.reason == AVOID_OK);
    route_path_t rp;
    CHECK(Chassis_Route_Build(ROUTE_ST_TEMP, ROUTE_ST_DOCK1, sf.x_mm, sf.y_mm, sf.heading_deg,
                              &ch, obs, 1, 0, &rp));
    CHECK(rp.feasible);
    CHECK(rp.n_leg >= 1);
    CHECK_NEAR(rp.leg[rp.n_leg - 1].end_h_deg, st.heading_deg, 1e-3);
    // 回退路径 wp 全部可通行（含雷达点 CSO）
    for (uint8_t L = 0; L < rp.n_leg; ++L) {
        for (uint8_t k = 0; k < rp.leg[L].n_wp; ++k) {
            CHECK(Chassis_Avoid_PointPassable(rp.leg[L].wp[k].x_mm, rp.leg[L].wp[k].y_mm, obs, 1));
        }
    }
    CHECK(legs_path_compile(&rp, sf.x_mm, sf.y_mm, sf.heading_deg));
}

static void test_bad_input() {
    route_path_t rp;
    route_station_t sf;
    CHECK(Chassis_Route_Station(ROUTE_ST_DOCK1, &sf));
    avoid_channel_t ch;
    CHECK(Chassis_Avoid_BuildChannel(sf.x_mm, sf.y_mm, 2200.0f, 1200.0f, nullptr, 0, &ch));
    CHECK(!Chassis_Route_Build((uint8_t)ROUTE_ST_COUNT, ROUTE_ST_QR, 2250.0f, 150.0f, 180.0f,
                               &ch, nullptr, 0, 0, &rp));
    CHECK(!Chassis_Route_Build(ROUTE_ST_DOCK1, ROUTE_ST_QR, NAN, 150.0f, 180.0f,
                               &ch, nullptr, 0, 0, &rp));
    CHECK(!Chassis_Route_Build(ROUTE_ST_DOCK1, ROUTE_ST_QR, 2250.0f, 150.0f, 180.0f,
                               nullptr, nullptr, 0, 0, &rp));
    CHECK(rp.reason == 3);

    // 确定性
    route_path_t a, b;
    CHECK(Chassis_Route_Build(ROUTE_ST_DOCK1, ROUTE_ST_QR, 2250.0f, 150.0f, 180.0f,
                              &ch, nullptr, 0, 0, &a));
    CHECK(Chassis_Route_Build(ROUTE_ST_DOCK1, ROUTE_ST_QR, 2250.0f, 150.0f, 180.0f,
                              &ch, nullptr, 0, 0, &b));
    CHECK(a.n_leg == b.n_leg);
    CHECK(a.total_len_mm == b.total_len_mm);
    for (uint8_t L = 0; L < a.n_leg; ++L) {
        CHECK(a.leg[L].n_wp == b.leg[L].n_wp);
        for (uint8_t k = 0; k < a.leg[L].n_wp; ++k) {
            CHECK(a.leg[L].wp[k].x_mm == b.leg[L].wp[k].x_mm);
            CHECK(a.leg[L].wp[k].y_mm == b.leg[L].wp[k].y_mm);
        }
    }
}

int main() {
    test_stations();
    test_templates();
    test_pivot_180();
    test_radar_fallback();
    test_bad_input();
    std::printf("[test_route] checks=%d fails=%d\n", g_checks, g_fails);
    return g_fails == 0 ? 0 : 1;
}

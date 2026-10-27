// test_avoid.cpp — Chassis_Avoid（可通行区域/通道 + 半宽）
//
// 覆盖（C 变体落地口径）：
//   1) 可通行判据：车方形不碰四角块；雷达点 CSO（车心 225mm 方形禁止区）；NaN 障碍点忽略；
//   2) 通道：起点=当前位姿、末点=目标站点；每点半宽 >=0；通道点全部可通行；
//   3) 雷达点压中心通道时，通道仍可通行（绕行）且所有点都避开 CSO；
//   4) 目标站点被雷达点封死 → 如实失败（reason=GOAL_BLOCKED）；
//   5) 确定性（两次调用逐位一致）+ 非法输入。
#include <cstdio>
#include <cmath>

#include "Chassis_Avoid.h"

static int g_checks = 0;
static int g_fails = 0;

#define CHECK(cond) do { ++g_checks; if (!(cond)) { \
    std::fprintf(stderr, "FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); ++g_fails; } } while (0)
#define CHECK_NEAR(a, b, tol) do { ++g_checks; const double _a = (a), _b = (b), _t = (tol); \
    if (!(std::fabs(_a - _b) <= _t)) { std::fprintf(stderr, \
        "FAIL %s:%d  |%s - %s| = |%.6f - %.6f| > %g\n", \
        __FILE__, __LINE__, #a, #b, _a, _b, _t); ++g_fails; } } while (0)

static bool channel_all_passable(const avoid_channel_t *ch,
                                 const avoid_obst_t *obs, uint8_t n_obs) {
    for (uint8_t i = 0; i < ch->n; ++i) {
        if (!Chassis_Avoid_PointPassable(ch->pt[i].x_mm, ch->pt[i].y_mm, obs, n_obs)) return false;
        if (!(ch->pt[i].half_w_mm >= 0.0f)) return false;
    }
    return true;
}

static void test_point_passable() {
    // 中心十字可通行；块内不可通行
    CHECK(Chassis_Avoid_PointPassable(1200.0f, 1200.0f, nullptr, 0));
    CHECK(!Chassis_Avoid_PointPassable(775.0f, 775.0f, nullptr, 0));
    // 块边：车方形碰到块 ⇒ 不可通行（x=1000-150=850 处车方形刚好贴块边）
    CHECK(Chassis_Avoid_PointPassable(1200.0f, 900.0f, nullptr, 0));
    CHECK(!Chassis_Avoid_PointPassable(900.0f, 750.0f, nullptr, 0));    // 车方形与块 (550..1000,550..1000) 重叠
    // 雷达点 CSO：车心距点 <225mm（方形）不可通行
    const avoid_obst_t p = {1200.0f, 1000.0f};
    CHECK(!Chassis_Avoid_PointPassable(1200.0f, 1000.0f, &p, 1));
    CHECK(!Chassis_Avoid_PointPassable(1420.0f, 1200.0f, &p, 1));       // dx=220 < 225
    CHECK(Chassis_Avoid_PointPassable(1450.0f, 1200.0f, &p, 1));        // dx=250 >= 225
    CHECK(Chassis_Avoid_PointPassable(1200.0f, 1300.0f, &p, 1));        // dy=300 >= 225
    // NaN 障碍点忽略
    const avoid_obst_t bad = {NAN, NAN};
    CHECK(Chassis_Avoid_PointPassable(1200.0f, 1200.0f, &bad, 1));
    // 非法输入
    CHECK(!Chassis_Avoid_PointPassable(NAN, 1200.0f, nullptr, 0));
}

static void test_channel_static() {
    avoid_channel_t ch;
    CHECK(Chassis_Avoid_BuildChannel(2250.0f, 150.0f, 2200.0f, 1200.0f, nullptr, 0, &ch));
    CHECK(ch.reason == AVOID_OK);
    CHECK(ch.n >= 2 && ch.n <= AVOID_CH_MAX_PT);
    CHECK_NEAR(ch.pt[0].x_mm, 2250.0f, 1e-3);
    CHECK_NEAR(ch.pt[0].y_mm, 150.0f, 1e-3);
    CHECK_NEAR(ch.pt[ch.n - 1].x_mm, 2200.0f, 1e-3);
    CHECK_NEAR(ch.pt[ch.n - 1].y_mm, 1200.0f, 1e-3);
    CHECK(channel_all_passable(&ch, nullptr, 0));

    // 原料区 -> 粗加工：直线通道（中心 x=1200）
    CHECK(Chassis_Avoid_BuildChannel(1200.0f, 180.0f, 1200.0f, 2050.0f, nullptr, 0, &ch));
    CHECK(ch.reason == AVOID_OK);
    CHECK(channel_all_passable(&ch, nullptr, 0));
    // 直线通道上 x 基本不变（中心走廊）
    CHECK(fabsf(ch.pt[ch.n / 2].x_mm - 1200.0f) < 60.0f);

    // 确定性（用独立变量：ch 已被上面 raw->rough 调用覆盖）
    avoid_channel_t a0, b0;
    CHECK(Chassis_Avoid_BuildChannel(2250.0f, 150.0f, 2200.0f, 1200.0f, nullptr, 0, &a0));
    CHECK(Chassis_Avoid_BuildChannel(2250.0f, 150.0f, 2200.0f, 1200.0f, nullptr, 0, &b0));
    CHECK(a0.n == b0.n);
    for (uint8_t i = 0; i < a0.n && i < b0.n; ++i) {
        CHECK(a0.pt[i].x_mm == b0.pt[i].x_mm);
        CHECK(a0.pt[i].y_mm == b0.pt[i].y_mm);
        CHECK(a0.pt[i].half_w_mm == b0.pt[i].half_w_mm);
    }
}

static void test_channel_radar() {
    // 雷达点压在中心通道 (1200,1200)：通道必须绕行，且所有点避开 CSO
    const avoid_obst_t p = {1200.0f, 1200.0f};
    avoid_channel_t ch;
    CHECK(Chassis_Avoid_BuildChannel(1200.0f, 180.0f, 1200.0f, 2050.0f, &p, 1, &ch));
    CHECK(ch.reason == AVOID_OK);
    CHECK(channel_all_passable(&ch, &p, 1));
    CHECK(!Chassis_Avoid_PointPassable(1200.0f, 1200.0f, &p, 1));

    // 目标站点被雷达点封死 → 如实失败
    const avoid_obst_t q = {2200.0f, 1200.0f};
    CHECK(!Chassis_Avoid_BuildChannel(2250.0f, 150.0f, 2200.0f, 1200.0f, &q, 1, &ch));
    CHECK(ch.reason == AVOID_ERR_GOAL_BLOCKED);

    // 非法输入
    CHECK(!Chassis_Avoid_BuildChannel(NAN, 150.0f, 2200.0f, 1200.0f, nullptr, 0, &ch));
    CHECK(ch.reason == AVOID_ERR_BAD_INPUT);
    CHECK(!Chassis_Avoid_BuildChannel(2250.0f, 150.0f, 2200.0f, 1200.0f, nullptr, 17, &ch));
    CHECK(ch.reason == AVOID_ERR_BAD_INPUT);
}

int main() {
    test_point_passable();
    test_channel_static();
    test_channel_radar();
    std::printf("[test_avoid] checks=%d fails=%d\n", g_checks, g_fails);
    return g_fails == 0 ? 0 : 1;
}

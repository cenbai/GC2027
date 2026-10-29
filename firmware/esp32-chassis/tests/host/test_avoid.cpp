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


// ── 3×3 节点图与站点行驶序列（选路唯一决策点）─────────────────────────────
static void test_grid_nodes() {
    // 节点索引 = row*3 + col；坐标 = {350,1200,2050}
    float x = 0.0f, y = 0.0f;
    CHECK(Chassis_Avoid_NodeXY(0, &x, &y));   CHECK_NEAR(x, 350.0f, 1e-3);  CHECK_NEAR(y, 350.0f, 1e-3);
    CHECK(Chassis_Avoid_NodeXY(4, &x, &y));   CHECK_NEAR(x, 1200.0f, 1e-3); CHECK_NEAR(y, 1200.0f, 1e-3);
    CHECK(Chassis_Avoid_NodeXY(8, &x, &y));   CHECK_NEAR(x, 2050.0f, 1e-3); CHECK_NEAR(y, 2050.0f, 1e-3);
    CHECK(!Chassis_Avoid_NodeXY(9, &x, &y));
    // 9 个节点全部可通行（图不需要剔除节点）
    for (uint8_t i = 0; i < 9; ++i) {
        CHECK(Chassis_Avoid_NodeXY(i, &x, &y));
        CHECK(Chassis_Avoid_PointPassable(x, y, nullptr, 0));
    }
    // 就近吸附
    uint8_t idx = 0xFF;
    CHECK(Chassis_Avoid_NearestNode(1200.0f, 2050.0f, &idx));   CHECK(idx == 7);   // 粗加工 (1,2)
    CHECK(Chassis_Avoid_NearestNode(350.0f, 1200.0f, &idx));    CHECK(idx == 3);   // 暂存 (0,1)
    CHECK(Chassis_Avoid_NearestNode(2262.0f, 2259.0f, &idx));   CHECK(idx == 8);   // 停靠位吸附到 (2,2)
    CHECK(!Chassis_Avoid_NearestNode(NAN, 0.0f, &idx));
}

static void test_route_sequence() {
    avoid_route_t rt;
    // ① 无障碍：原料区(1,0)=1 -> 粗加工(1,2)=7：直上，3 个节点
    CHECK(Chassis_Avoid_PlanRoute(1, 7, nullptr, 0, &rt));
    CHECK(rt.reason == AVOID_OK);
    CHECK(rt.n == 3 && rt.node[0] == 1 && rt.node[1] == 4 && rt.node[2] == 7);
    // ② 对角（暂存(0,1)=3 -> 粗加工(1,2)=7）：最短 2 段，序列 3->4->7 或 3->6->7 之一
    CHECK(Chassis_Avoid_PlanRoute(3, 7, nullptr, 0, &rt));
    CHECK(rt.reason == AVOID_OK);
    CHECK(rt.n == 3 && rt.node[0] == 3 && rt.node[2] == 7);
    CHECK((rt.node[1] == 4) || (rt.node[1] == 6));
    // ③ 中间走廊被打点：点 (1200,1200) 封死节点 4 附近 ⇒ 直上序列改走外侧
    const avoid_obst_t p = {1200.0f, 1200.0f};
    CHECK(!Chassis_Avoid_PointPassable(1200.0f, 1200.0f, &p, 1));
    CHECK(Chassis_Avoid_PlanRoute(1, 7, &p, 1, &rt));
    CHECK(rt.reason == AVOID_OK);
    CHECK(rt.n >= 4);                          // 必须绕行（比 3 个节点更长）
    for (uint8_t i = 0; i < rt.n; ++i) CHECK(rt.node[i] != 4);
    CHECK(rt.node[0] == 1 && rt.node[rt.n - 1] == 7);
    // ④ 起终同节点
    CHECK(Chassis_Avoid_PlanRoute(4, 4, nullptr, 0, &rt));
    CHECK(rt.n == 1 && rt.node[0] == 4);
    // ⑤ 全封死：把四个出入口都压住 ⇒ 如实 NO_PATH
    const avoid_obst_t wall[4] = {{1200.0f, 350.0f}, {1200.0f, 2050.0f},
                                  {350.0f, 1200.0f}, {2050.0f, 1200.0f}};
    CHECK(!Chassis_Avoid_PlanRoute(4, 8, wall, 4, &rt));
    CHECK(rt.reason == AVOID_ERR_NO_PATH);
    // ⑥ 确定性（同输入两次逐位一致）
    avoid_route_t r2;
    CHECK(Chassis_Avoid_PlanRoute(1, 7, &p, 1, &rt));
    CHECK(Chassis_Avoid_PlanRoute(1, 7, &p, 1, &r2));
    CHECK(rt.n == r2.n);
    for (uint8_t i = 0; i < rt.n && i < r2.n; ++i) CHECK(rt.node[i] == r2.node[i]);
    // ⑦ 非法节点
    CHECK(!Chassis_Avoid_PlanRoute(0, 9, nullptr, 0, &rt));
    CHECK(rt.reason == AVOID_ERR_BAD_INPUT);
}


// ── 随机障碍：1~3 个随机点，返回的序列**绝不能穿越障碍**（独立逐点复核）──────
static unsigned g_rng = 20261029u;
static float rnd01() {
    g_rng = g_rng * 1103515245u + 12345u;
    return (float)((g_rng >> 16) & 0x7FFFu) / 32767.0f;
}
static float rnd_range(float a, float b) { return a + (b - a) * rnd01(); }

// 独立复核：序列每一段必须是相邻节点（轴对齐），且沿段每 12.5mm 采样都必须可通行。
static bool seq_crosses_obstacle(const avoid_route_t *rt, const avoid_obst_t *obs, uint8_t n) {
    for (uint8_t i = 1; i < rt->n; ++i) {
        float ax = 0, ay = 0, bx = 0, by = 0;
        if (!Chassis_Avoid_NodeXY(rt->node[i - 1], &ax, &ay)) return true;
        if (!Chassis_Avoid_NodeXY(rt->node[i], &bx, &by)) return true;
        if (std::fabs(ax - bx) > 0.01f && std::fabs(ay - by) > 0.01f) return true;  // 非轴对齐
        const int steps = 68;                                                       // 850mm / 12.5mm
        for (int k = 0; k <= steps; ++k) {
            const float t = (float)k / (float)steps;
            if (!Chassis_Avoid_PointPassable(ax + (bx - ax) * t, ay + (by - ay) * t, obs, n)) {
                return true;
            }
        }
    }
    return false;
}

static void test_random_obstacles() {
    int feasible = 0, blocked = 0, detour = 0;
    for (int iter = 0; iter < 300; ++iter) {
        avoid_obst_t obs[3];
        const int n = 1 + (int)(rnd01() * 3.0f) % 3;                 // 1~3 个点
        for (int i = 0; i < n; ++i) {
            obs[i].x_mm = rnd_range(150.0f, 2250.0f);
            obs[i].y_mm = rnd_range(150.0f, 2250.0f);
        }
        const uint8_t a = (uint8_t)(rnd01() * 8.99f);
        const uint8_t b = (uint8_t)(rnd01() * 8.99f);
        avoid_route_t rt;
        const bool ok = Chassis_Avoid_PlanRoute(a, b, obs, (uint8_t)n, &rt);
        if (!ok) {
            ++blocked;
            CHECK(rt.reason == AVOID_ERR_NO_PATH);
            continue;
        }
        ++feasible;
        CHECK(rt.n >= 1 && rt.n <= AVOID_ROUTE_MAX_NODE);
        CHECK(rt.node[0] == a);
        CHECK(rt.node[rt.n - 1] == b);
        // 相邻步进（同一行内 ±1，或跨行 ±3），不允许跳格
        for (uint8_t i = 1; i < rt.n; ++i) {
            const int p = (int)rt.node[i - 1], q = (int)rt.node[i];
            const bool same_row = (p / 3) == (q / 3) && std::abs(p - q) == 1;
            const bool same_col = (p % 3) == (q % 3) && std::abs(p - q) == 3;
            CHECK(same_row || same_col);
        }
        // 核心不变式：序列绝不穿越障碍
        if (seq_crosses_obstacle(&rt, obs, (uint8_t)n)) {
            std::fprintf(stderr, "  穿越障碍: iter=%d obs=%d a=%u b=%u seq=", iter, n, a, b);
            for (uint8_t i = 0; i < rt.n; ++i) std::fprintf(stderr, "%u%s", rt.node[i],
                                                            (i + 1u < rt.n) ? "->" : "\n");
            CHECK(false);
        }
        // 步数不短于曼哈顿最短；更长 = 绕行
        const int dx = std::abs((int)(b % 3) - (int)(a % 3));
        const int dy = std::abs((int)(b / 3) - (int)(a / 3));
        CHECK((int)(rt.n - 1) >= dx + dy);
        if ((int)(rt.n - 1) > dx + dy) ++detour;
    }
    std::printf("  random: feasible=%d blocked=%d detour=%d\n", feasible, blocked, detour);
    // 至少要有绕行样本，否则说明测试没打到障碍（强度不足）
    CHECK(detour > 0);
}

int main() {
    test_point_passable();
    test_channel_static();
    test_channel_radar();
    test_grid_nodes();
    test_route_sequence();
    test_random_obstacles();
    std::printf("[test_avoid] checks=%d fails=%d\n", g_checks, g_fails);
    return g_fails == 0 ? 0 : 1;
}

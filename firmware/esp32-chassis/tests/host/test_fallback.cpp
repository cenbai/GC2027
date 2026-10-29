// test_fallback.cpp — Chassis_Fallback（把 Avoid 的节点序列展开成最少的轴对齐动作）
//
// 覆盖：
//   1) 停靠位进/出：端点不在节点上 ⇒ 自动补一段支路（进出启停区都走出站口节点）；
//   2) 相邻节点间每段必须轴对齐（支路除外，支路与桥原先发车那一步同一条直线）；
//   3) 节点序列决定路线（含绕行序列）——保底不自己选路；
//   4) 到站转向只在需要时出现；空序列/NaN ⇒ false；动作数不超上限。
#include <cstdio>
#include <cmath>
#include <initializer_list>

#include "Chassis.h"
#include "Chassis_Avoid.h"
#include "Chassis_Fallback.h"

// 执行端替身（本用例只验证"序列 → 动作表"，不验证运动）
bool Chassis_TurnTo(float) { return true; }
bool Chassis_MoveTo(int32_t, int32_t, uint16_t) { return true; }
void Map_Pose(float *x_mm, float *y_mm, float *heading_deg) {
    if (x_mm) *x_mm = 0.0f;
    if (y_mm) *y_mm = 0.0f;
    if (heading_deg) *heading_deg = 0.0f;
}

static int g_checks = 0;
static int g_fails = 0;

#define CHECK(cond) do { ++g_checks; if (!(cond)) { \
    std::fprintf(stderr, "FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); ++g_fails; } } while (0)

static void dump(const char *tag, const chassis_fb_plan_t *p) {
    std::printf("  %s: acts=%u", tag, (unsigned)p->n_action);
    for (uint8_t i = 0; i < p->n_action; ++i) {
        if (p->action[i].type == CHASSIS_FB_TURN) {
            std::printf("  TURN(%.0f)", (double)p->action[i].heading_deg);
        } else {
            std::printf("  MOVE(%.0f,%.0f)", (double)p->action[i].x_mm, (double)p->action[i].y_mm);
        }
    }
    std::printf("\n");
}

static void seq_of(avoid_route_t *rt, std::initializer_list<uint8_t> nodes) {
    rt->n = 0;
    rt->reason = AVOID_OK;
    for (uint8_t v : nodes) rt->node[rt->n++] = v;
}

int main() {
    chassis_fb_plan_t p;
    avoid_route_t rt;

    // 1) 启停区2(2250,2250,180) → 二维码(2050,1200,90)，序列 8→5：
    //    出站支路到出站口节点 (2050,2050)，再一段轴对齐到 (2050,1200)，最后转 90°。
    seq_of(&rt, {8, 5});
    CHECK(Chassis_Fallback_Plan(2250, 2250, 180, 2050, 1200, 90, 500, &rt, &p));
    dump("dock2->qr", &p);
    CHECK(p.n_action == 3);
    CHECK(p.action[0].type == CHASSIS_FB_MOVE);
    CHECK(std::fabs(p.action[0].x_mm - 2050.0f) < 0.01f && std::fabs(p.action[0].y_mm - 2050.0f) < 0.01f);
    CHECK(std::fabs(p.action[1].x_mm - 2050.0f) < 0.01f && std::fabs(p.action[1].y_mm - 1200.0f) < 0.01f);
    CHECK(p.action[2].type == CHASSIS_FB_TURN && std::fabs(p.action[2].heading_deg - 90.0f) < 0.01f);

    // 2) 暂存区(350,1200,90) → 原料区(1200,350,90)：序列 3→0→1，末航向与当前相同 ⇒ 无转向。
    seq_of(&rt, {3, 0, 1});
    CHECK(Chassis_Fallback_Plan(350, 1200, 90, 1200, 350, 90, 500, &rt, &p));
    dump("sid5->sid3", &p);
    CHECK(p.n_action == 2);
    CHECK(std::fabs(p.action[0].x_mm - 350.0f) < 0.01f && std::fabs(p.action[0].y_mm - 350.0f) < 0.01f);
    CHECK(std::fabs(p.action[1].x_mm - 1200.0f) < 0.01f && std::fabs(p.action[1].y_mm - 350.0f) < 0.01f);

    // 3) 顺路绕行：同一对端点，序列改走外廊 1→0→3→4（节点不同 ⇒ 动作不同）——证明"路线由序列决定"
    seq_of(&rt, {1, 0, 3, 4});
    CHECK(Chassis_Fallback_Plan(1200, 350, 180, 1200, 2050, 0, 500, &rt, &p));
    dump("detour", &p);
    // 序列把车带到 (1200,1200)，目标 (1200,2050) 不在末节点上 ⇒ 自动补一段进站支路（与停靠支路同一条规则）。
    CHECK(p.n_action == 5);   // 3 段节点间 + 1 段进站支路 + 1 次到站转向
    CHECK(std::fabs(p.action[0].x_mm - 350.0f) < 0.01f && std::fabs(p.action[0].y_mm - 350.0f) < 0.01f);
    CHECK(std::fabs(p.action[1].x_mm - 350.0f) < 0.01f && std::fabs(p.action[1].y_mm - 1200.0f) < 0.01f);
    CHECK(std::fabs(p.action[2].x_mm - 1200.0f) < 0.01f && std::fabs(p.action[2].y_mm - 1200.0f) < 0.01f);
    CHECK(std::fabs(p.action[3].x_mm - 1200.0f) < 0.01f && std::fabs(p.action[3].y_mm - 2050.0f) < 0.01f);
    CHECK(p.action[4].type == CHASSIS_FB_TURN);

    // 4) 回启停区2：序列 3→4→7→8，再由末节点 (2050,2050) 补一段进站支路到 (2250,2250)。
    seq_of(&rt, {3, 4, 7, 8});
    CHECK(Chassis_Fallback_Plan(350, 1200, 90, 2250, 2250, 180, 500, &rt, &p));
    dump("sid5->dock2", &p);
    CHECK(p.n_action == 5);
    CHECK(std::fabs(p.action[3].x_mm - 2250.0f) < 0.01f && std::fabs(p.action[3].y_mm - 2250.0f) < 0.01f);
    CHECK(p.action[4].type == CHASSIS_FB_TURN && std::fabs(p.action[4].heading_deg - 180.0f) < 0.01f);

    // 5) 轴对齐：相邻节点之间的每段必须 x 或 y 不变（第 0 段与末段支路不算——它们不在节点上）
    {
        seq_of(&rt, {0, 1, 2, 5, 8});
        Chassis_Fallback_Plan(350, 350, 180, 2050, 2250, 180, 500, &rt, &p);
        float px = 350.0f, py = 350.0f;
        for (uint8_t i = 0; i < p.n_action; ++i) {
            if (p.action[i].type != CHASSIS_FB_MOVE) continue;
            const bool axis = (std::fabs(p.action[i].x_mm - px) < 0.01f) ||
                              (std::fabs(p.action[i].y_mm - py) < 0.01f);
            CHECK(axis);
            px = p.action[i].x_mm;
            py = p.action[i].y_mm;
        }
    }

    // 6) 非法输入
    seq_of(&rt, {4});
    CHECK(!Chassis_Fallback_Plan(NAN, 1200, 90, 1200, 350, 90, 500, &rt, &p));
    rt.n = 0;
    CHECK(!Chassis_Fallback_Plan(350, 1200, 90, 1200, 350, 90, 500, &rt, &p));
    CHECK(!Chassis_Fallback_Plan(350, 1200, 90, 1200, 350, 90, 500, nullptr, &p));
    rt.n = 1; rt.reason = AVOID_ERR_NO_PATH;
    CHECK(!Chassis_Fallback_Plan(350, 1200, 90, 1200, 350, 90, 500, &rt, &p));

    // 7) 动作数上限
    seq_of(&rt, {8, 7, 6, 3, 0, 1});
    if (Chassis_Fallback_Plan(2250, 2250, 180, 1200, 350, 90, 500, &rt, &p)) {
        CHECK(p.n_action <= CHASSIS_FB_MAX_ACTION);
    }

    std::printf("[test_fallback] checks=%d fails=%d\n", g_checks, g_fails);
    return g_fails == 0 ? 0 : 1;
}

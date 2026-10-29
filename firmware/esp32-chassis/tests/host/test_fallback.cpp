// 保底模块主机测试：只验"吸附 + 一个 L + 到站转向"的动作表形状。
// 几何正确性来自结构（轴对齐 + 常量走廊线，余量是算术常量，见 Chassis_Fallback.h 注释），
// 不在测试里重复做逐点抽样检查。TurnTo/MoveTo 用桩。
#include <stdio.h>
#include <math.h>
#include <string.h>

#include "chassis/Chassis.h"
#include "chassis/Chassis_Fallback.h"

bool Chassis_TurnTo(float) { return true; }
bool Chassis_MoveTo(int32_t, int32_t, uint16_t) { return true; }
void Map_Pose(float *x_mm, float *y_mm, float *heading_deg) {
    if (x_mm) *x_mm = 0.0f;
    if (y_mm) *y_mm = 0.0f;
    if (heading_deg) *heading_deg = 0.0f;
}

static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); ++fails; } } while (0)

static void dump(const char *tag, const chassis_fb_plan_t *p) {
    printf("  %s: acts=%u", tag, (unsigned)p->n_action);
    for (uint8_t i = 0; i < p->n_action; ++i) {
        const chassis_fb_action_t *a = &p->action[i];
        if (a->type == CHASSIS_FB_MOVE) printf("  MOVE(%.0f,%.0f)", (double)a->x_mm, (double)a->y_mm);
        else printf("  TURN(%.0f)", (double)a->heading_deg);
    }
    printf("\n");
}

int main() {
    chassis_fb_plan_t p;

    // 1) 启停区2(2250,2250,180) → 二维码(2050,1200,90)：
    //    先一段直线到出站口 (2050,2050)（= 原桥发车那一步 MOVE）→ 再沿走廊线到站 → 转 90°。
    memset(&p, 0, sizeof(p));
    CHECK(Chassis_Fallback_Plan(2250, 2250, 180, 2050, 1200, 90, 500, &p));
    dump("dock2->qr", &p);
    CHECK(p.n_action == 3);
    CHECK(p.action[0].type == CHASSIS_FB_MOVE && p.action[0].x_mm == 2050.0f &&
          p.action[0].y_mm == 2050.0f);                    // 一段直线到出站口
    CHECK(p.action[1].type == CHASSIS_FB_MOVE && p.action[1].x_mm == 2050.0f &&
          p.action[1].y_mm == 1200.0f);                    // 沿走廊线到站
    CHECK(p.action[2].type == CHASSIS_FB_TURN && fabsf(p.action[2].heading_deg - 90.0f) < 0.01f);

    // 2) 停偏的起点（实机常见亚分米级）：先吸附到最近一个常量线，再走 L。
    memset(&p, 0, sizeof(p));
    CHECK(Chassis_Fallback_Plan(2037.6f, 2036.7f, 180, 2050, 1200, 90, 500, &p));
    dump("off-pose->qr", &p);
    CHECK(p.n_action >= 2);
    // 吸附后的第一段终点必须落在常量线上（x 轴先吸附）
    CHECK(p.action[0].type == CHASSIS_FB_MOVE && p.action[0].x_mm == 2050.0f);

    // 3) 到站航向一致时不发 TURN
    memset(&p, 0, sizeof(p));
    CHECK(Chassis_Fallback_Plan(350, 1200, 90, 1200, 350, 90, 500, &p));
    dump("sid5->sid3 no-turn", &p);
    for (uint8_t i = 0; i < p.n_action; ++i) CHECK(p.action[i].type == CHASSIS_FB_MOVE);

    // 4) 进出启停区一律走出站口：停靠线 x=2250 不得作为进场/出场段
    memset(&p, 0, sizeof(p));
    CHECK(Chassis_Fallback_Plan(2250, 2250, 180, 350, 1200, 90, 500, &p));
    dump("dock2->sid5", &p);
    CHECK(p.action[0].type == CHASSIS_FB_MOVE && p.action[0].x_mm == 2050.0f &&
          p.action[0].y_mm == 2050.0f);            // 先到出站口
    // 除"停靠位↔出站口"那一段直线（与原桥发车那一步完全相同、便于对齐既有行为）之外，
    // 每一段都必须轴对齐（x 或 y 之一不变）。
    {
        float px = 2250.0f, py = 2250.0f;
        bool first_move = true;
        for (uint8_t i = 0; i < p.n_action; ++i) {
            if (p.action[i].type != CHASSIS_FB_MOVE) continue;
            if (first_move) {                       // 出站段：斜行是既有行为，跳过轴对齐断言
                first_move = false;
                px = p.action[i].x_mm;
                py = p.action[i].y_mm;
                continue;
            }
            const bool axis = (fabsf(p.action[i].x_mm - px) < 0.5f) ||
                              (fabsf(p.action[i].y_mm - py) < 0.5f);
            CHECK(axis);
            px = p.action[i].x_mm;
            py = p.action[i].y_mm;
        }
    }
    memset(&p, 0, sizeof(p));
    CHECK(Chassis_Fallback_Plan(350, 1200, 90, 2250, 2250, 180, 500, &p));
    dump("sid5->dock2", &p);
    CHECK(p.n_action >= 3);
    // 倒数第二段落点必须是出站口 (2050,2250)，最后一段才是 200mm 进站支路
    {
        int last_move = -1, prev_move = -1;
        for (uint8_t i = 0; i < p.n_action; ++i) {
            if (p.action[i].type != CHASSIS_FB_MOVE) continue;
            prev_move = last_move;
            last_move = (int)i;
        }
        CHECK(last_move > 0 && prev_move > 0);
        CHECK(fabsf(p.action[last_move].x_mm - 2250.0f) < 0.01f &&
              fabsf(p.action[last_move].y_mm - 2250.0f) < 0.01f);
        CHECK(fabsf(p.action[prev_move].x_mm - 2050.0f) < 0.01f &&
              fabsf(p.action[prev_move].y_mm - 2050.0f) < 0.01f);   // 出站口
    }

    // 5) 入参非法（NaN）⇒ false
    memset(&p, 0, sizeof(p));
    CHECK(!Chassis_Fallback_Plan(NAN, 2250, 180, 2050, 1200, 90, 500, &p));

    printf(fails ? "FAIL test_fallback: %d\n" : "PASS test_fallback\n", fails);
    return fails ? 1 : 0;
}

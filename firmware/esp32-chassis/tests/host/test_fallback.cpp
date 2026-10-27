// 保底模块主机测试：只测 Plan（不执行动作）。
// Chassis_Fallback_Run 引用的 TurnTo/MoveTo 用桩替代；Plan 只用 Avoid 判据 + Path 静态口径。
#include <stdio.h>
#include <math.h>
#include <string.h>

#include "chassis/Chassis.h"
#include "chassis/Chassis_Fallback.h"

bool Chassis_TurnTo(float) { return true; }
bool Chassis_MoveTo(int32_t, int32_t, uint16_t) { return true; }

static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); ++fails; } } while (0)

static avoid_channel_t make_channel(const float pts[][2], int n) {
    avoid_channel_t ch;
    memset(&ch, 0, sizeof(ch));
    ch.n = (uint8_t)n;
    for (int i = 0; i < n; ++i) {
        ch.pt[i].x_mm = pts[i][0];
        ch.pt[i].y_mm = pts[i][1];
        ch.pt[i].half_w_mm = 200.0f;
    }
    ch.reason = AVOID_OK;
    return ch;
}

int main() {
    chassis_fb_plan_t p;

    // 1) 普通站：start2 -> QR，途经 (2250,1200)，到站转 90°。
    {
        const float pts[][2] = {{2250.0f, 2250.0f}, {2250.0f, 1200.0f}, {2200.0f, 1200.0f}};
        avoid_channel_t ch = make_channel(pts, 3);
        memset(&p, 0, sizeof(p));
        CHECK(Chassis_Fallback_Plan(2250, 2250, 180, 2200, 1200, 90,
                                    &ch, NULL, 0, 600, &p));
        CHECK(p.feasible);
        CHECK(p.n_action >= 2);
        CHECK(p.action[p.n_action - 1].type == CHASSIS_FB_TURN);
        CHECK(fabsf(p.action[p.n_action - 1].heading_deg - 90.0f) < 0.01f);
        for (uint8_t i = 0; i + 1 < p.n_action; ++i) CHECK(p.action[i].type == CHASSIS_FB_MOVE);
    }

    // 2) 十字区终点禁止转向
    {
        const float pts[][2] = {{1200.0f, 900.0f}, {1200.0f, 1200.0f}};
        avoid_channel_t ch = make_channel(pts, 2);
        memset(&p, 0, sizeof(p));
        CHECK(!Chassis_Fallback_Plan(1200, 900, 0, 1200, 1200, 90,
                                     &ch, NULL, 0, 600, &p));
        CHECK(p.reason == 3);
    }

    // 3) 通道为空/非法
    {
        avoid_channel_t ch;
        memset(&ch, 0, sizeof(ch));
        memset(&p, 0, sizeof(p));
        CHECK(!Chassis_Fallback_Plan(2250, 2250, 180, 2200, 1200, 90,
                                     &ch, NULL, 0, 600, &p));
    }

    printf(fails ? "FAIL test_fallback: %d\n" : "PASS test_fallback\n", fails);
    return fails ? 1 : 0;
}

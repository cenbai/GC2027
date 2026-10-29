// ══ 保底跑图：固定走廊路网 → 轴对齐动作（不做选路/通道/障碍判据）══
// 职责与契约见 Chassis_Fallback.h。实现只有三步：吸附到走廊线 → 一个 L → 到站转向。
// 为什么不需要更多：场地与站点是常量，沿常量线的轴对齐段横向余量是常量（50mm），
// 所以"走得过去"是算术结论，不是运行时判断（规范 §一.3：安全来自结构，不来自护栏）。
// 禁止：选路/候选/评分/可行性分级/逐段抽样/雷达点参与裁定/重试/安全网。

#include "Chassis_Fallback.h"

#include <Arduino.h>
#include <math.h>

#include "Chassis.h"
#include "Chassis_Config.h"
#include "Map.h"

static float fb_wrap180(float d) {
    while (d > 180.0f) d -= 360.0f;
    while (d <= -180.0f) d += 360.0f;
    return d;
}

// 最近走廊线：两轴共用同一组常量线（350/1200/2050）。停靠线 2250 不在其中——
// 它是沿墙车道，只允许出现在"停靠位 ↔ 出站口"那 200mm 支路上。
static float fb_snap(float v) {
    static const float s_line[3] = {CHASSIS_FB_LINE0_MM, CHASSIS_FB_LINE1_MM,
                                    CHASSIS_FB_LINE2_MM};
    float best = s_line[0];
    float best_d = fabsf(v - best);
    for (int i = 1; i < 3; ++i) {
        const float d = fabsf(v - s_line[i]);
        if (d < best_d) { best_d = d; best = s_line[i]; }
    }
    return best;
}

// 启停区停靠位 ↔ 出站口（常量表；出站口 = (2050, 停靠位 y)）。
static const chassis_fb_dock_t s_dock[CHASSIS_FB_DOCK_N] = {
    {2250.0f,  150.0f, CHASSIS_FB_LINE2_MM,  350.0f},   // 启停区1 → 出站口 (2050,350)
    {2250.0f, 2250.0f, CHASSIS_FB_LINE2_MM, 2050.0f},   // 启停区2 → 出站口 (2050,2050)
};

// 端点是否落在某个停靠位附近（±50mm 视为停靠位：车停得再歪也还是从那儿进出）
static int fb_dock_near(float x, float y) {
    for (int i = 0; i < CHASSIS_FB_DOCK_N; ++i) {
        if (fabsf(x - s_dock[i].dock_x_mm) <= 50.0f &&
            fabsf(y - s_dock[i].dock_y_mm) <= 50.0f) {
            return i;
        }
    }
    return -1;
}

// 追加一段轴对齐 MOVE（位移 < 0.5mm 直接跳过，避免空动作）
static void fb_push_move(chassis_fb_plan_t *p, float x, float y, uint16_t spd,
                         float *px, float *py) {
    if (p->n_action >= CHASSIS_FB_MAX_ACTION) return;
    if (hypotf(x - *px, y - *py) < 0.5f) return;
    p->action[p->n_action].type = CHASSIS_FB_MOVE;
    p->action[p->n_action].x_mm = x;
    p->action[p->n_action].y_mm = y;
    p->action[p->n_action].speed_mm_s = spd;
    p->action[p->n_action].heading_deg = 0.0f;
    ++p->n_action;
    *px = x;
    *py = y;
}

bool Chassis_Fallback_Plan(float sx_mm, float sy_mm, float sh_deg,
                           float gx_mm, float gy_mm, float gh_deg,
                           uint16_t speed_mm_s, chassis_fb_plan_t *out) {
    if (!out) return false;
    if (!isfinite(sx_mm) || !isfinite(sy_mm) || !isfinite(sh_deg) ||
        !isfinite(gx_mm) || !isfinite(gy_mm) || !isfinite(gh_deg)) return false;

    out->n_action = 0;
    const uint16_t spd = (speed_mm_s > 0) ? speed_mm_s : (uint16_t)PATH_SPEED_DEFAULT_MM_S;
    float px = sx_mm, py = sy_mm;

    // 0) 端点若在启停区停靠位：起/止都换成出站口，进出各走**一段直线**（与原桥那一步
    //    MOVE 出站口同一条）；停靠线 x=2250 贴墙，绝不做进场段（否则沿墙冲场角）。
    const int dock_s = fb_dock_near(sx_mm, sy_mm);
    if (dock_s >= 0) {
        fb_push_move(out, s_dock[dock_s].gate_x_mm, s_dock[dock_s].gate_y_mm, spd, &px, &py);
    }
    const int dock_g = fb_dock_near(gx_mm, gy_mm);
    const float tx_mm = (dock_g >= 0) ? s_dock[dock_g].gate_x_mm : gx_mm;
    const float ty_mm = (dock_g >= 0) ? s_dock[dock_g].gate_y_mm : gy_mm;

    // 1) 吸附到走廊线：先 x 后 y。
    //    第一段的 y 是"车当前所在走廊带内的实际值"——车既然到了那儿，这一段就还在同一条带里；
    //    之后每一步都严格沿常量线走，横向余量有常量保证。
    fb_push_move(out, fb_snap(px), py, spd, &px, &py);
    fb_push_move(out, px, fb_snap(py), spd, &px, &py);

    // 2) 一个 L 走到目标：先 x 后 y（两段的固定坐标都在常量线上）。
    fb_push_move(out, tx_mm, py, spd, &px, &py);
    fb_push_move(out, px, ty_mm, spd, &px, &py);

    // 3) 目标在停靠位：出站口 → 停靠位（一段直线，与发车那一步同一条）
    if (dock_g >= 0) fb_push_move(out, gx_mm, gy_mm, spd, &px, &py);

    // 4) 到站航向：站点全在中央十字通行区之外，原地转合法。
    if (fabsf(fb_wrap180(gh_deg - sh_deg)) > 0.5f && out->n_action < CHASSIS_FB_MAX_ACTION) {
        out->action[out->n_action].type = CHASSIS_FB_TURN;
        out->action[out->n_action].heading_deg = gh_deg;
        out->action[out->n_action].x_mm = px;
        out->action[out->n_action].y_mm = py;
        out->action[out->n_action].speed_mm_s = 0;
        ++out->n_action;
    }
    return true;
}

// 执行：按动作顺序调用 TurnTo/MoveTo。
// 返回 0=全部完成；1=被 STOP/传感器无数据中止；2=动作表非法（由调用方如实上报）。
int Chassis_Fallback_Run(const chassis_fb_plan_t *plan) {
    if (!plan) return 2;
    for (uint8_t i = 0; i < plan->n_action; ++i) {
        const chassis_fb_action_t *a = &plan->action[i];
        if (a->type == CHASSIS_FB_TURN) {
            if (!Chassis_TurnTo(a->heading_deg)) return 1;
        } else if (a->type == CHASSIS_FB_MOVE) {
            if (!Chassis_MoveTo((int32_t)lroundf(a->x_mm), (int32_t)lroundf(a->y_mm),
                                a->speed_mm_s)) {
                return 1;
            }
        } else {
            return 2;
        }
    }
    return 0;
}

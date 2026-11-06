// ══ 保底跑图：把 Avoid 的节点序列展开成最少的轴对齐动作（不做选路/障碍判据）══
// 职责与契约见 Chassis_Fallback.h。实现只有三步：
//   端点吸附支路 → 相邻节点间 MOVE_TO → 到站 TURN_TO。
// 为什么不需要更多：走廊与节点都是常量，节点连线全是 850mm 轴对齐段，横向余量是常量 50mm，
// 所以"走得过去"是算术结论；而"该走哪条路（含绕过障碍）"由 Avoid 的节点序列决定。
// 禁止：选路/候选/评分/可行性分级/逐段抽样/雷达点参与/重试/安全网。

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

// 追加一段 MOVE（位移 < 0.5mm 直接跳过，避免空动作）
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
                           uint16_t speed_mm_s, uint8_t goal_no_spin,
                           const avoid_route_t *seq, chassis_fb_plan_t *out) {
    if (!out) return false;
    if (!seq || seq->n == 0 || seq->reason != AVOID_OK) return false;
    if (!isfinite(sx_mm) || !isfinite(sy_mm) || !isfinite(sh_deg) ||
        !isfinite(gx_mm) || !isfinite(gy_mm) || !isfinite(gh_deg)) return false;

    out->n_action = 0;
    const uint16_t spd = (speed_mm_s > 0) ? speed_mm_s : (uint16_t)PATH_SPEED_DEFAULT_MM_S;
    float px = sx_mm, py = sy_mm;
    float nx = 0.0f, ny = 0.0f;

    // ① 出站/起点吸附支路：起点不在首节点上就补一段直线。
    //    停靠位 (2250,150)/(2250,2250) 不在节点上，最近节点正是各自的出站口 (2050,350)/(2050,2050)，
    //    于是"进出启停区一律走出站口"由这条规则自动满足（与桥原先发车那一步同一条直线）。
    if (!Chassis_Avoid_NodeXY(seq->node[0], &nx, &ny)) return false;
    if (hypotf(nx - px, ny - py) > CHASSIS_FB_NODE_SNAP_MM) {
        fb_push_move(out, nx, ny, spd, &px, &py);
    }

    // ② 逐节点：序列是相邻节点链（Avoid 保证）⇒ 每段都是轴对齐的走廊段。
    for (uint8_t i = 1; i < seq->n; ++i) {
        if (!Chassis_Avoid_NodeXY(seq->node[i], &nx, &ny)) return false;
        fb_push_move(out, nx, ny, spd, &px, &py);
    }

    // ③ 进站支路：目标不在末节点上就补一段直线（停靠位回站走的就是这条）。
    if (hypotf(gx_mm - px, gy_mm - py) > CHASSIS_FB_NODE_SNAP_MM) {
        fb_push_move(out, gx_mm, gy_mm, spd, &px, &py);
    }

    // ④ 到站航向：普通站 ⇒ 走完到站位姿后再原地转（站点全在中央十字通行区之外，原地转合法）；
    //    禁转站（原料/暂存）⇒ 在**最后一个节点**上提前转：转向插在最后一个 MOVE 之前，
    //    该 MOVE 的起点就是最后一个节点（走廊交点上旋转域足够），到站零转身。
    if (fabsf(fb_wrap180(gh_deg - sh_deg)) > 0.5f && out->n_action < CHASSIS_FB_MAX_ACTION) {
        uint8_t at = out->n_action;
        if (goal_no_spin && out->n_action > 0) at = (uint8_t)(out->n_action - 1u);
        for (int i = (int)out->n_action; i > (int)at; --i) out->action[i] = out->action[i - 1];
        out->action[at].type = CHASSIS_FB_TURN;
        out->action[at].heading_deg = gh_deg;
        out->action[at].x_mm = 0.0f;
        out->action[at].y_mm = 0.0f;
        out->action[at].speed_mm_s = 0;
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